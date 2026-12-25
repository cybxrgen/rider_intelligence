extends RefCounted
## Fills a RiderStateSnapshot from the simulation. Reads only; its own state is the acceleration filter.
## `tune` is the RiderSteeringPose that owns the parameters. Allocation-free.

const Snapshot = preload("res://Simulation/Rider/rider_state_snapshot.gd")

var snapshot: Snapshot = Snapshot.new()

var _last_velocity: Vector3 = Vector3.ZERO
var _has_velocity: bool = false


func observe(controller, tune, dt: float) -> Snapshot:
	var s: Snapshot = snapshot
	var bike = controller.motorcycle
	var chassis = bike.chassis
	var controls = bike.controls
	s.valid = chassis.position.is_finite() and chassis.orientation.is_finite() \
		and chassis.linear_velocity.is_finite() and chassis.angular_velocity.is_finite()
	if not s.valid:
		return s
	var inv: Quaternion = chassis.orientation.inverse()
	var up: Vector3 = inv * Vector3.UP
	s.world_to_chassis = inv
	s.chassis_position = chassis.position
	s.forward = chassis.orientation * Vector3.FORWARD
	s.lean = atan2(up.x, up.y)
	s.lean_rate = chassis.angular_velocity.dot(chassis.orientation * Vector3.BACK)
	s.speed = absf(chassis.linear_velocity.dot(chassis.orientation * Vector3.FORWARD))
	s.steering_angle = bike.steering_joint.angle()
	s.steering_rate = bike.steering_joint.angle_rate()
	s.airborne = controls.airborne
	s.pelvis_position = inv * (controller.assembly.bodies["pelvis"].position - chassis.position)
	s.torso_orientation = inv * controller.actuators["neck"].joint.body_a.orientation
	s.feet_attached = controller.assembly.feet_attached()
	s.throttle = controls.throttle
	s.brake = maxf(controls.brake, maxf(controls.front_brake, controls.rear_brake))
	s.steering = controls.steering
	_estimate_acceleration(chassis.linear_velocity, inv, tune, dt)
	return s


## Velocity difference per step through an exponential filter. The first step only records the velocity.
func _estimate_acceleration(velocity: Vector3, inv: Quaternion, tune, dt: float) -> void:
	var s: Snapshot = snapshot
	var previous_z: float = s.inertial_accel.z
	if _has_velocity and dt > 0.0:
		var sample: Vector3 = (inv * (_last_velocity - velocity) / dt).limit_length(tune.max_measured_accel)
		var alpha: float = 1.0 - exp(-dt / tune.accel_filter_tau) if tune.accel_filter_tau > 0.0 else 1.0
		s.inertial_accel = s.inertial_accel.lerp(sample, alpha)
	_last_velocity = velocity
	_has_velocity = true
	if dt > 0.0:
		var blend: float = 1.0 - exp(-dt / tune.jerk_filter_tau) if tune.jerk_filter_tau > 0.0 else 1.0
		s.accel_rate = lerpf(s.accel_rate, (s.inertial_accel.z - previous_z) / dt, blend)
