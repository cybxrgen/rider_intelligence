extends RefCounted
## GIRC shared data contract: the motorcycle's estimated state at one instant. MotorcycleStateEstimator writes it,
## everything downstream reads it. No player command (throttle, brake, steering input) is part of it.
##
## Frames: "chassis" = chassis body axes (+X right, +Y up, -Z forward), origin at the chassis BODY centre of mass.
## "world" = +Y up. SI units. Signs: lean/roll + left; pitch + nose up; yaw + left; steering + left.
##
## Lifetime: the estimator owns ONE instance and overwrites it on every read(). A consumer that needs an earlier value
## must copy the value; keeping a reference to this object keeps only the present.
##
## Availability: confidence[field] == 0 means unavailable or invalid, and the value is then NAN (never a silent zero).

## field -> [frame, unit, sign, source]
const FIELDS: Dictionary = {
	"orientation": ["world", "quaternion", "chassis to world", "chassis body"],
	"roll": ["world", "rad", "+ left", "world up in chassis axes"],
	"pitch": ["world", "rad", "+ nose up", "chassis forward axis"],
	"yaw": ["world", "rad", "+ left, 0 = -Z", "chassis forward axis"],
	"angular_velocity": ["chassis", "rad/s", "right hand; x pitch, y yaw, z roll", "chassis body"],
	"angular_accel": ["chassis", "rad/s^2", "as angular_velocity", "backward difference between samples"],
	"linear_velocity": ["chassis", "m/s", "vector at chassis COM", "chassis body"],
	"linear_accel": ["chassis", "m/s^2", "kinematic (gravity not included)", "backward difference between samples"],
	"gravity": ["chassis", "m/s^2", "points down", "SimConfig.gravity"],
	"forward_speed": ["chassis", "m/s", "+ forwards (signed)", "chassis body"],
	"steering_angle": ["steering axis", "rad", "+ left", "steering hinge"],
	"steering_rate": ["steering axis", "rad/s", "+ left", "steering hinge"],
	"steering_accel": ["steering axis", "rad/s^2", "+ left", "backward difference between samples"],
	"rider_steering_torque": ["steering axis", "N m", "+ left, rider on bars", "hand grip impulses of the last step"],
	"controls_steering_torque": ["steering axis", "N m", "+ left", "MotorcycleControls direct torque (0 when the rider steers)"],
	"front_spin": ["wheel axle", "rad/s", "+ forward rolling", "wheel body"],
	"rear_spin": ["wheel axle", "rad/s", "+ forward rolling", "wheel body"],
	"front_contact": ["-", "bool", "touching", "tyre contact, last step"],
	"rear_contact": ["-", "bool", "touching", "tyre contact, last step"],
	"front_normal_load": ["ground normal", "N", ">= 0", "tyre contact, last step"],
	"rear_normal_load": ["ground normal", "N", ">= 0", "tyre contact, last step"],
	"front_long_force": ["tyre", "N", "on the wheel along longitudinal_axis()", "tyre, last step"],
	"rear_long_force": ["tyre", "N", "on the wheel along longitudinal_axis()", "tyre, last step"],
	"front_lat_force": ["tyre", "N", "on the wheel along lateral_axis()", "tyre, last step"],
	"rear_lat_force": ["tyre", "N", "on the wheel along lateral_axis()", "tyre, last step"],
	"front_slip_x": ["tyre", "-", "TireModel.slip", "current pose and velocity"],
	"rear_slip_x": ["tyre", "-", "TireModel.slip", "current pose and velocity"],
	"front_slip_y": ["tyre", "-", "TireModel.slip", "current pose and velocity"],
	"rear_slip_y": ["tyre", "-", "TireModel.slip", "current pose and velocity"],
	"front_susp_disp": ["fork axis", "m", "+ extension", "front suspension"],
	"front_susp_vel": ["fork axis", "m/s", "+ extending", "front suspension"],
	"rear_susp_length": ["shock line", "m", "attachment distance", "rear suspension"],
	"rear_susp_vel": ["shock line", "m/s", "+ extending", "rear suspension"],
	"seat_load": ["contact normal", "N", "sum of magnitudes", "pelvis-chassis contacts, last step"],
	"peg_load_right": ["-", "N", "force magnitude", "right foot grip or peg contact, last step"],
	"peg_load_left": ["-", "N", "force magnitude", "left foot grip or peg contact, last step"],
	"grip_load_right": ["-", "N", "force magnitude", "right hand grip, last step"],
	"grip_load_left": ["-", "N", "force magnitude", "left hand grip, last step"],
	"grip_held_right": ["-", "bool", "not released", "right hand grip"],
	"grip_held_left": ["-", "bool", "not released", "left hand grip"],
	"peg_held_right": ["-", "bool", "not released", "right foot grip"],
	"peg_held_left": ["-", "bool", "not released", "left foot grip"],
}

## Simulation time of the sample (s); NAN before the first one.
var time: float = NAN
## Age (s) of the information in linear_accel / angular_accel / steering_accel: half the difference interval plus filter lag.
var accel_delay: float = NAN
## field -> 0..1
var confidence: Dictionary = {}

var orientation: Quaternion = Quaternion.IDENTITY
var roll: float
var pitch: float
var yaw: float
var angular_velocity: Vector3
var angular_accel: Vector3
var linear_velocity: Vector3
var linear_accel: Vector3
## Unfiltered differences, for noise measurement and transient detection.
var linear_accel_raw: Vector3
var angular_accel_raw: Vector3
var gravity: Vector3
var forward_speed: float
var steering_angle: float
var steering_rate: float
var steering_accel: float
var rider_steering_torque: float
var controls_steering_torque: float
var front_spin: float
var rear_spin: float
var front_contact: bool
var rear_contact: bool
var front_normal_load: float
var rear_normal_load: float
var front_long_force: float
var rear_long_force: float
var front_lat_force: float
var rear_lat_force: float
var front_slip_x: float
var rear_slip_x: float
var front_slip_y: float
var rear_slip_y: float
var front_susp_disp: float
var front_susp_vel: float
var rear_susp_length: float
var rear_susp_vel: float
var seat_load: float
var peg_load_right: float
var peg_load_left: float
var grip_load_right: float
var grip_load_left: float
var grip_held_right: bool
var grip_held_left: bool
var peg_held_right: bool
var peg_held_left: bool


func _init() -> void:
	for field in FIELDS:
		put_invalid(field)


func put(field: String, value, p_confidence: float = 1.0) -> void:
	var finite: bool = true
	if value is float:
		finite = is_finite(value)
	elif value is Vector3 or value is Quaternion:
		finite = value.is_finite()
	if not finite or p_confidence <= 0.0:
		put_invalid(field)
		return
	set(field, value)
	confidence[field] = minf(p_confidence, 1.0)


func put_invalid(field: String) -> void:
	confidence[field] = 0.0
	match typeof(get(field)):
		TYPE_FLOAT: set(field, NAN)
		TYPE_VECTOR3: set(field, Vector3(NAN, NAN, NAN))
		TYPE_BOOL: set(field, false)
		TYPE_QUATERNION: set(field, Quaternion(NAN, NAN, NAN, NAN))


func is_valid(field: String) -> bool:
	return confidence.get(field, 0.0) > 0.0


func sample_age(now: float) -> float:
	return now - time
