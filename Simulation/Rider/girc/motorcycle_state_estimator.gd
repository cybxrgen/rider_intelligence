extends RefCounted
## Fills a RiderDynamicState from a motorcycle (and optionally rider) assembly. Reads only; its state is the previous
## sample used for the accelerations and an optional low-pass.
##
## Call read() at most once per completed fixed step (after step(), or from a force provider before the next one). It keeps
## its own previous sample: body.previous_state equals the current state inside a force provider, so it cannot be used.
## A repeated call at the same simulation time changes nothing. A gap longer than max_gap restarts the differences.

const State = preload("res://Simulation/Rider/girc/rider_dynamic_state.gd")

## Low-pass time constant of the accelerations (s); 0 = none. See Documentation for the measured jitter.
var accel_filter_tau: float = 0.0
## Longest interval between samples still differenced (s).
var max_gap: float = 0.05

var state: State = State.new()

var _has_last: bool = false
var _has_filtered: bool = false
var _time: float = 0.0
var _velocity: Vector3
var _omega: Vector3
var _steering_rate: float


func reset() -> void:
	state = State.new()
	_has_last = false
	_has_filtered = false


## Kinematic core: world-frame chassis motion at `time`. read() calls it; tests feed it analytic trajectories.
func sample_motion(time: float, orientation: Quaternion, velocity: Vector3, omega: Vector3, gravity: Vector3,
		steering_angle: float = NAN, steering_rate: float = NAN) -> State:
	var s: State = state
	if not (is_finite(time) and orientation.is_finite() and velocity.is_finite() and omega.is_finite()):
		reset()
		return state
	var dt: float = time - _time if _has_last else 0.0
	if _has_last and dt == 0.0:
		return s
	var inv: Quaternion = orientation.inverse()
	var up: Vector3 = inv * Vector3.UP
	var forward: Vector3 = orientation * Vector3.FORWARD
	s.time = time
	s.put("orientation", orientation)
	s.put("roll", atan2(up.x, up.y))
	s.put("pitch", asin(clampf(forward.y, -1.0, 1.0)))
	s.put("yaw", atan2(-forward.x, -forward.z) if absf(forward.y) < 0.999 else NAN)
	s.put("angular_velocity", inv * omega)
	s.put("linear_velocity", inv * velocity)
	s.put("gravity", inv * gravity)
	s.put("forward_speed", velocity.dot(forward))
	s.put("steering_angle", steering_angle)
	s.put("steering_rate", steering_rate)

	if _has_last and dt > 0.0 and dt <= max_gap:
		# Differences are taken in the WORLD frame, then expressed in the present chassis axes.
		var accel: Vector3 = inv * ((velocity - _velocity) / dt)
		var alpha: Vector3 = inv * ((omega - _omega) / dt)
		var blend: float = 1.0
		if _has_filtered and accel_filter_tau > 0.0:
			blend = 1.0 - exp(-dt / accel_filter_tau)
		s.linear_accel_raw = accel
		s.angular_accel_raw = alpha
		s.put("linear_accel", s.linear_accel.lerp(accel, blend) if blend < 1.0 else accel)
		s.put("angular_accel", s.angular_accel.lerp(alpha, blend) if blend < 1.0 else alpha)
		s.put("steering_accel", (steering_rate - _steering_rate) / dt)
		s.accel_delay = 0.5 * dt + accel_filter_tau
		_has_filtered = true
	else:
		for field in ["linear_accel", "angular_accel", "steering_accel"]:
			s.put_invalid(field)
		s.linear_accel_raw = Vector3(NAN, NAN, NAN)
		s.angular_accel_raw = Vector3(NAN, NAN, NAN)
		s.accel_delay = NAN
		_has_filtered = false
	_has_last = true
	_time = time
	_velocity = velocity
	_omega = omega
	_steering_rate = steering_rate
	return s


## `rider` may be null. Contact and tyre values are the impulses of the last completed step.
func read(bike, rider = null) -> State:
	var world = bike.world
	if _has_last and world.simulation_time == _time:
		return state
	var chassis = bike.chassis
	var joint = bike.steering_joint
	var s: State = sample_motion(world.simulation_time, chassis.orientation, chassis.linear_velocity,
		chassis.angular_velocity, world.config.gravity, joint.angle(), joint.angle_rate())
	if is_nan(s.time):
		return s
	var solved: bool = world.step_count > 0
	s.put("front_spin", bike.front_wheel.angular_velocity.dot(bike.front_wheel.orientation * Vector3.LEFT))
	s.put("rear_spin", bike.rear_wheel.angular_velocity.dot(bike.rear_wheel.orientation * Vector3.LEFT))
	_read_wheel(s, "front", bike.front_wheel_contact, bike.front_tire, solved)
	_read_wheel(s, "rear", bike.rear_wheel_contact, bike.rear_tire, solved)
	s.put("front_susp_disp", bike.front_suspension.displacement())
	s.put("front_susp_vel", bike.front_suspension.relative_velocity())
	s.put("rear_susp_length", bike.rear_suspension.length())
	s.put("rear_susp_vel", bike.rear_suspension.relative_extension_rate())
	if bike.controls != null:
		s.put("controls_steering_torque", bike.controls.last_steering_torque)
	else:
		s.put_invalid("controls_steering_torque")
	_read_rider(s, bike, rider, world.config.fixed_timestep, solved)
	return s


## Torque (N m) about `axis` through `pivot` that a hand grip applied to the bar (body_a) in the last step.
static func grip_torque_on_bar(grip, dt: float, pivot: Vector3, axis: Vector3) -> float:
	if not grip.gripped:
		return 0.0
	var force: Vector3 = -grip.accumulated_impulse_on_b() / dt
	var torque: Vector3 = (grip.body_a.position + grip.body_a.orientation * grip.local_anchor_a - pivot).cross(force)
	if grip.max_torque > 0.0:
		torque -= Vector3(grip.rows[3].accumulated_impulse, grip.rows[4].accumulated_impulse, grip.rows[5].accumulated_impulse) / dt
	return torque.dot(axis)


func _read_wheel(s: State, side: String, contact, tire, solved: bool) -> void:
	var names: Array = ["_contact", "_normal_load", "_long_force", "_lat_force", "_slip_x", "_slip_y"]
	for suffix in names:
		s.put_invalid(side + suffix)
	if not solved or contact == null or not contact.enabled:
		return
	s.put(side + "_contact", contact.contact_active if tire == null else tire.is_touching())
	if tire == null:
		return
	s.put(side + "_normal_load", tire.normal_load())
	s.put(side + "_long_force", tire.longitudinal_force())
	s.put(side + "_lat_force", tire.lateral_force())
	var slip: Dictionary = tire.current_slip()
	if slip.get("valid", false):
		s.put(side + "_slip_x", float(slip.get("slip_x", NAN)))
		s.put(side + "_slip_y", float(slip.get("slip_y", NAN)))


func _read_rider(s: State, bike, rider, dt: float, solved: bool) -> void:
	for field in ["rider_steering_torque", "seat_load", "peg_load_right", "peg_load_left", "grip_load_right", "grip_load_left",
			"grip_held_right", "grip_held_left", "peg_held_right", "peg_held_left"]:
		s.put_invalid(field)
	if rider == null or rider.bodies.is_empty():
		return
	for side in ["right", "left"]:
		s.put("grip_held_" + side, rider.grips[side].gripped)
		s.put("peg_held_" + side, rider.foot_grips[side].gripped)
	if not solved:
		return
	var pivot: Vector3 = bike.steering_joint.world_anchor_a()
	var axis: Vector3 = bike.steering_joint.world_axis_a()
	var torque: float = 0.0
	for side in ["right", "left"]:
		var grip = rider.grips[side]
		torque += grip_torque_on_bar(grip, dt, pivot, axis)
		s.put("grip_load_" + side, grip.last_force if grip.gripped else 0.0)
	s.put("rider_steering_torque", torque)
	var seat: float = 0.0
	var pegs: Dictionary = {"_r": 0.0, "_l": 0.0}
	for contact in rider.contacts:
		if not contact.contact_active or contact.suppressed:
			continue
		var load_n: float = contact.normal_impulse() / dt
		if contact.segment_name == "pelvis" and not contact.collider_name.begins_with("ground"):
			seat += load_n
		elif contact.collider_name.begins_with("peg"):
			pegs["_l" if contact.segment_name.ends_with("_l") else "_r"] += load_n
	s.put("seat_load", seat)
	for side in ["right", "left"]:
		var foot = rider.foot_grips[side]
		s.put("peg_load_" + side, (foot.last_force if foot.gripped else 0.0) + pegs["_r" if side == "right" else "_l"])
