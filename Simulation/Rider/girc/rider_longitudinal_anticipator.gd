extends RefCounted
## Anticipated longitudinal loading from control intent: what the rider expects in LEAD seconds, as posture demands 0..1.
## A forecast, never a measurement. It commands nothing on the motorcycle (no ABS, no traction control) and reads no
## wheel slip. It fades once the controls have settled, leaving the planner's measured (reactive) response.
##
## Brakes: the lever predicted through its own ramp time, then
##   a_front = lever_f T_f / r_f / m,   a_rear = min(lever_r T_r / r_r / m, REAR_LIMIT - REAR_TRANSFER a_front)
##   a_brake = min(a_front + a_rear, TOTAL_LIMIT)
## Measured on the prototype on flat default ground (Tests/girc_longitudinal/brake_char.gd); not valid for other surfaces
## or slopes. Throttle: the drivetrain's own torque curve at the present engine speed and gear, with transmission efficiency and
## reflected crank inertia (Tests/girc_longitudinal/drive_char.gd). Aerodynamic and rolling losses are not modelled.

const LEAD: float = 0.3
const REAR_LIMIT: float = 4.1
const REAR_TRANSFER: float = 0.3
const TOTAL_LIMIT: float = 8.4
const DRIVE_LIMIT: float = 8.0
## Same demand scale as the task planner's measured braking / driving.
const DEAD: float = 1.0
const FULL: float = 8.0
## Trust in the forecast: full until the controls have been steady HOLD_0 s, gone at HOLD_1.
const HOLD_0: float = 0.25
const HOLD_1: float = 0.75
const RISE_RATE: float = 6.0
const FALL_RATE: float = 3.0

var braking: float = 0.0
var driving: float = 0.0
var expected_brake_accel: float = 0.0
var expected_drive_accel: float = 0.0
var trust: float = 0.0
var status: String = "idle"
var _settled: float = 0.0
var _last_requests: Vector3 = Vector3.ZERO


func reset() -> void:
	braking = 0.0
	driving = 0.0
	expected_brake_accel = 0.0
	expected_drive_accel = 0.0
	trust = 0.0
	status = "idle"
	_settled = 0.0
	_last_requests = Vector3.ZERO


static func predicted_lever(lever: float, target: float, rate_up: float, rate_down: float) -> float:
	return move_toward(lever, target, (rate_up if target > lever else rate_down) * LEAD)


static func brake_accel(lever_f: float, lever_r: float, torque_f: float, torque_r: float, radius_f: float, radius_r: float, mass: float) -> float:
	var front: float = lever_f * torque_f / radius_f / mass
	var rear: float = minf(lever_r * torque_r / radius_r / mass, maxf(REAR_LIMIT - REAR_TRANSFER * front, 0.0))
	return minf(front + rear, TOTAL_LIMIT)


static func demand(accel: float) -> float:
	return clampf((accel - DEAD) / (FULL - DEAD), 0.0, 1.0)


## `mass` = motorcycle plus rider (kg).
func compute(intent, state, bike, mass: float, dt: float) -> void:
	var goal_b: float = 0.0
	var goal_d: float = 0.0
	trust = 0.0
	expected_brake_accel = 0.0
	expected_drive_accel = 0.0
	if intent == null or not intent.valid:
		status = "intent unavailable"
	elif state == null or not state.is_valid("forward_speed") or intent.time != state.time:
		status = "state unavailable or from another step"
	else:
		status = "tracking"
		var front: float = predicted_lever(intent.front_lever, intent.front_target,
			_rate(intent.front_ramp_time), _rate(intent.front_ramp_time))
		var rear: float = predicted_lever(intent.rear_lever, intent.rear_target,
			_rate(intent.rear_ramp_time), _rate(intent.rear_ramp_time))
		expected_brake_accel = brake_accel(front, rear, intent.front_torque_max, intent.rear_torque_max,
			bike.config.front_wheel_radius, bike.config.rear_wheel_radius, mass)
		expected_drive_accel = _drive_accel(intent, bike, mass)
		var requests := Vector3(0.0 if is_nan(intent.throttle_request) else intent.throttle_request,
			intent.front_target, intent.rear_target)
		var moving: bool = absf(intent.front_target - intent.front_lever) > 0.02 \
			or absf(intent.rear_target - intent.rear_lever) > 0.02 \
			or (not is_nan(intent.throttle_request) and absf(intent.throttle_request - intent.throttle_delivered) > 0.02)
		_settled = 0.0 if moving or (requests - _last_requests).length() > 0.02 else _settled + dt
		_last_requests = requests
		trust = 1.0 - smoothstep(HOLD_0, HOLD_1, _settled)
		# At rest no posture may claim a deceleration.
		var rolling: float = smoothstep(0.5, 2.0, state.forward_speed)
		goal_b = demand(expected_brake_accel - expected_drive_accel) * trust * rolling
		goal_d = demand(expected_drive_accel - expected_brake_accel) * trust * rolling
	# A slew of the posture demand only; the control levers have their own single ramp.
	braking += clampf(goal_b - braking, -FALL_RATE * dt, RISE_RATE * dt)
	driving += clampf(goal_d - driving, -FALL_RATE * dt, RISE_RATE * dt)


static func _rate(ramp_time: float) -> float:
	return 1.0e6 if ramp_time <= 0.0 else 1.0 / ramp_time


func _drive_accel(intent, bike, mass: float) -> float:
	var d = bike.controls.drivetrain
	if d == null or d.stalled or d.effective_ratio() <= 0.0:
		return 0.0
	var throttle: float = intent.throttle_delivered
	if not is_nan(intent.throttle_request):
		throttle = predicted_lever(throttle, intent.throttle_request, intent.throttle_rate_up, intent.throttle_rate_down)
	var torque: float = minf(d.engine_torque(d.engine_speed(), throttle, false), d.clutch_capacity())
	var ratio: float = d.effective_ratio()
	var radius: float = bike.config.rear_wheel_radius
	# The crank spins up with the machine: its inertia reflected to the road adds to the mass.
	var reflected: float = d.spec.engine_inertia * ratio * ratio / (radius * radius)
	return clampf(torque * ratio * d.spec.efficiency / radius / (mass + reflected), 0.0, DRIVE_LIMIT)
