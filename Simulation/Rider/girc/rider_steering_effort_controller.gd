extends RefCounted
## Desired steering-axis effort (N m, + left) from driver intent and measured state. Computes only; writes nothing.
## Signs: roll phi, steering delta and effort are all + left.
##
##   phi_d   = intent * max_lean, slewed by lean_rate (desired response)
##   delta_d = atan(L g tan(phi_d) / v^2)  -  k(v) (lean_kp (phi_d - phi) - lean_kd phi_rate)
##             (steady-turn bar angle, plus counter-steer: to lean left the bar first goes right; plus a bounded integral trim)
##   tau     = bar_stiffness (delta_d - delta) - bar_damping delta_rate
## k(v) = (reference_speed / v)^2, clamped: roll response to a bar angle grows with v^2.
## Authority ramps in between min_speed_0 and min_speed_1; no balance is claimed below.

var max_lean: float = 0.35
var lean_rate: float = 0.6
var wheelbase: float = 1.4
var lean_kp: float = 0.9
var lean_kd: float = 0.15
## Slow trim of the bar objective: removes the steady lean offset left by moments the other terms do not model.
var lean_ki: float = 0.3
var max_trim: float = 0.02
var trim: float = 0.0
var bar_stiffness: float = 400.0
var bar_damping: float = 10.0
var reference_speed: float = 14.0
var min_gain_scale: float = 0.4
var max_gain_scale: float = 2.0
var min_speed_0: float = 2.5
var min_speed_1: float = 3.5
var max_effort: float = 60.0

## Diagnostics of the last step.
var status: String = "idle"
var valid: bool = false
var lean_target: float = 0.0
var bar_objective: float = 0.0
var authority: float = 0.0
var term_steady: float = 0.0
var term_roll: float = 0.0
var term_roll_rate: float = 0.0
var effort: float = 0.0


func reset(initial_lean: float = 0.0) -> void:
	lean_target = initial_lean
	trim = 0.0
	effort = 0.0
	valid = false
	status = "idle"


func compute(state, now: float, intent: float, dt: float) -> float:
	valid = false
	effort = 0.0
	authority = 0.0
	if state == null or not is_finite(intent):
		status = "no snapshot"
		return 0.0
	for field in ["forward_speed", "roll", "angular_velocity", "steering_angle", "steering_rate", "front_contact", "rear_contact"]:
		if not state.is_valid(field):
			status = "invalid " + field
			return 0.0
	if not is_finite(state.time) or now - state.time > 2.5 * dt:
		status = "stale snapshot"
		return 0.0
	if not (state.front_contact and state.rear_contact):
		status = "wheel contact lost"
		return 0.0
	var speed: float = state.forward_speed
	authority = smoothstep(min_speed_0, min_speed_1, speed)
	if authority <= 0.0:
		status = "below supported speed"
		trim = 0.0
		return 0.0
	lean_target = move_toward(lean_target, clampf(intent, -1.0, 1.0) * max_lean, lean_rate * dt)
	var k: float = clampf(pow(reference_speed / speed, 2.0), min_gain_scale, max_gain_scale)
	term_steady = atan(wheelbase * 9.81 * tan(lean_target) / (speed * speed))
	term_roll = -k * lean_kp * (lean_target - state.roll)
	term_roll_rate = k * lean_kd * state.angular_velocity.z
	trim = clampf(trim - k * lean_ki * (lean_target - state.roll) * dt, -max_trim, max_trim)
	bar_objective = term_steady + term_roll + term_roll_rate + trim
	var raw: float = bar_stiffness * (bar_objective - state.steering_angle) - bar_damping * state.steering_rate
	effort = authority * clampf(raw, -max_effort, max_effort)
	valid = true
	status = "tracking"
	return effort
