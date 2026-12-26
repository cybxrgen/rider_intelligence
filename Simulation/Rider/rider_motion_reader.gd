extends RefCounted
## Fills a RiderMotionState from a motorcycle assembly. Reads only; its own state is the causal filters. Call once per
## completed step (or with the time since the last call). Needs no rider, and reads no control input.

const State = preload("res://Simulation/Rider/rider_motion_state.gd")
const WheelContact = preload("res://Simulation/Motorcycle/wheel_ground_contact.gd")

## Low-pass time constant of yaw_rate (s); 0 = unfiltered. Chosen on the tuning manoeuvres (Tools/rider_prediction_eval.gd).
var yaw_filter_tau: float = 0.1
## Low-pass time constant of long_accel (s).
var accel_filter_tau: float = 0.2
## Low-pass time constant of yaw_accel (s).
var filter_tau: float = 0.1
## Averaging time of the two noise measures (s).
var noise_tau: float = 0.25
## long_accel is offered as reliable only after this much uninterrupted history (s), below this magnitude and
## with raw samples scattered less than max_accel_noise (m/s^2).
var accel_warmup: float = 0.4
var max_accel: float = 15.0
var max_accel_noise: float = 6.0
## A tyre this far above the ground counts as airborne (m).
var airborne_gap: float = 0.03

var state: State = State.new()

var _has_last: bool = false
var _yaw_noise_sq: float = 0.0
var _accel_noise_sq: float = 0.0
var _last_yaw_rate: float = 0.0
var _last_velocity: Vector3 = Vector3.ZERO


func reset() -> void:
	_has_last = false
	state = State.new()


func read(assembly, dt: float) -> State:
	var s: State = state
	s.valid = false
	if assembly == null:
		_has_last = false
		return s
	var chassis = assembly.chassis
	var forward: Vector3 = chassis.orientation * Vector3.FORWARD
	var flat: float = forward.x * forward.x + forward.z * forward.z
	var rear: Dictionary = _wheel_point(assembly, assembly.rear_wheel, assembly.config.rear_wheel_radius)
	var front: Dictionary = _wheel_point(assembly, assembly.front_wheel, assembly.config.front_wheel_radius)
	if not (chassis.position.is_finite() and chassis.linear_velocity.is_finite() and chassis.angular_velocity.is_finite()
			and forward.is_finite() and flat > 1.0e-4 and rear.valid and front.valid):
		_has_last = false
		return s
	s.rear_contact = rear.wheel_point
	s.front_contact = front.wheel_point
	s.airborne = rear.gap > airborne_gap and front.gap > airborne_gap
	s.wheel_lifted = rear.gap > airborne_gap or front.gap > airborne_gap
	s.heading = Vector3(forward.x, 0.0, forward.z) / sqrt(flat)
	var velocity: Vector3 = chassis.velocity_at_point(s.rear_contact)
	s.velocity = Vector3(velocity.x, 0.0, velocity.z)
	var turning: Vector3 = chassis.angular_velocity.cross(forward)
	var yaw_raw: float = (forward.z * turning.x - forward.x * turning.z) / flat
	var up: Vector3 = chassis.orientation.inverse() * Vector3.UP
	s.lean = atan2(up.x, up.y)
	s.lean_rate = chassis.angular_velocity.dot(chassis.orientation * Vector3.BACK)
	s.yaw_rate_raw = yaw_raw
	if not _has_last:
		# Start from the first measurement, so the filters carry no bias towards zero.
		s.yaw_rate = yaw_raw
		s.yaw_accel = 0.0
		s.long_accel = 0.0
		s.history = 0.0
		_yaw_noise_sq = 0.0
		_accel_noise_sq = 0.0
	elif dt > 0.0 and is_finite(dt):
		var direction: Vector3 = s.velocity.normalized() if s.velocity.length_squared() > 0.01 else s.heading
		var accel_raw: float = (s.velocity - _last_velocity).dot(direction) / dt
		s.yaw_rate = lerpf(s.yaw_rate, yaw_raw, _alpha(dt, yaw_filter_tau))
		s.yaw_accel = lerpf(s.yaw_accel, (yaw_raw - _last_yaw_rate) / dt, _alpha(dt, filter_tau))
		s.long_accel = lerpf(s.long_accel, accel_raw, _alpha(dt, accel_filter_tau))
		var blend: float = _alpha(dt, noise_tau)
		_yaw_noise_sq = lerpf(_yaw_noise_sq, pow(yaw_raw - s.yaw_rate, 2), blend)
		_accel_noise_sq = lerpf(_accel_noise_sq, pow(accel_raw - s.long_accel, 2), blend)
		s.history += dt
	s.yaw_noise = sqrt(_yaw_noise_sq)
	s.accel_noise = sqrt(_accel_noise_sq)
	s.long_accel_reliable = s.history >= accel_warmup and is_finite(s.long_accel) and absf(s.long_accel) <= max_accel \
		and s.accel_noise <= max_accel_noise
	_last_yaw_rate = yaw_raw
	_last_velocity = s.velocity
	_has_last = true
	s.valid = true
	return s


func _alpha(dt: float, tau: float) -> float:
	return 1.0 - exp(-dt / tau) if tau > 0.0 else 1.0


func _wheel_point(assembly, wheel, radius: float) -> Dictionary:
	var ground = assembly.config.ground
	var point: Vector3 = ground.point if ground != null else Vector3.ZERO
	var normal: Vector3 = ground.normal.normalized() if ground != null else Vector3.UP
	return WheelContact.compute_geometry(wheel.position, wheel.orientation, radius, point, normal)
