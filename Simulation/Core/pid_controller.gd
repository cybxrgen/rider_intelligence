extends RefCounted
## Generic scalar PID controller (M2.6). No vehicle, rider or physics knowledge: it maps an error signal to a bounded output.
##
##   out = slew( clamp( kp e + I + kd f(de/dt) , -limit, +limit ) ),     I += ki e dt
##
## The integral state I is stored already multiplied by ki (units of the output), so changing ki (e.g. by a gain schedule, every step)
## never makes the output jump.
## Derivative: pass the analytic error rate when it is known (cleaner than differencing, and no derivative kick when the setpoint
## changes). For derivative-on-measurement pass the NEGATED measurement rate (error = target - y  ->  d(error)/dt = -dy/dt for a
## constant target, e.g. -roll_rate). Otherwise the rate is the finite difference of consecutive errors and is 0 on the first sample
## after reset().
## Derivative filter: f() is an exponential moving average, f += d_filter_alpha (rate - f). alpha = 1 is unfiltered, smaller = smoother
## (more lag). The filter is seeded with the first rate after reset(), so it does not start from a spurious 0.
## Output slew limit: after the clamp the output may move at most max_output_rate * dt away from the previous output (INF = off).
## Anti-windup (conditional integration): the integral is frozen while the CLAMPED output is saturated AND the error would push it
## further into the saturation; it is also clamped to +-limit. (The slew limit does not count as saturation.)
## update() is called once per FIXED step by the owner; the controller never reads time itself.

var kp: float = 0.0
var ki: float = 0.0
var kd: float = 0.0
## Symmetric output bound (>= 0). INF = unbounded.
var output_limit: float = INF
## Derivative low-pass coefficient in [0, 1]: 1 = unfiltered, 0 = the filtered rate never moves from its seed.
var d_filter_alpha: float = 1.0
## Output slew-rate limit in output units per second (>= 0). INF = no limit; 0 would freeze the output.
var max_output_rate: float = INF

var integral: float = 0.0
var last_output: float = 0.0

## Telemetry of the last update() (diagnostics only; nothing reads them back into the control law).
## last_p = kp e, last_i = integral term used for the output, last_d = kd * filtered rate (all before clamp and slew).
var last_p: float = 0.0
var last_i: float = 0.0
var last_d: float = 0.0
var last_filtered_rate: float = 0.0
## True when the clamp (output_limit) was active in the last step.
var last_saturated: bool = false

var _has_previous: bool = false
var _previous_error: float = 0.0
var _has_filtered: bool = false


func _init(p_kp: float = 0.0, p_ki: float = 0.0, p_kd: float = 0.0, p_limit: float = INF) -> void:
	kp = p_kp
	ki = p_ki
	kd = p_kd
	output_limit = p_limit


func validate() -> PackedStringArray:
	var errors: PackedStringArray = PackedStringArray()
	for pair in [["kp", kp], ["ki", ki], ["kd", kd]]:
		if not (is_finite(pair[1]) and pair[1] >= 0.0):
			errors.append("pid: %s must be finite and >= 0 (got %s)" % [pair[0], pair[1]])
	if not (output_limit >= 0.0):
		errors.append("pid: output_limit must be >= 0 (got %s)" % output_limit)
	if not (d_filter_alpha >= 0.0 and d_filter_alpha <= 1.0):
		errors.append("pid: d_filter_alpha must be in [0, 1] (got %s)" % d_filter_alpha)
	if not (max_output_rate >= 0.0):
		errors.append("pid: max_output_rate must be >= 0 (got %s)" % max_output_rate)
	return errors


## Clears the integral, the derivative memory and the derivative filter (call whenever the controller stops acting).
func reset() -> void:
	integral = 0.0
	last_output = 0.0
	_has_previous = false
	_previous_error = 0.0
	_has_filtered = false
	last_p = 0.0
	last_i = 0.0
	last_d = 0.0
	last_filtered_rate = 0.0
	last_saturated = false


## One fixed step. error_rate = d(error)/dt when known (pass -measurement_rate for derivative on measurement), NAN to difference the
## error. Returns the bounded, slew-limited output.
func update(error: float, dt: float, error_rate: float = NAN) -> float:
	var rate: float = error_rate
	if is_nan(rate):
		rate = (error - _previous_error) / dt if (_has_previous and dt > 0.0) else 0.0
	_previous_error = error
	_has_previous = true
	if _has_filtered:
		last_filtered_rate += d_filter_alpha * (rate - last_filtered_rate)
	else:
		last_filtered_rate = rate
		_has_filtered = true
	last_p = kp * error
	last_i = integral
	last_d = kd * last_filtered_rate
	var unsaturated: float = last_p + last_i + last_d
	var out: float = clampf(unsaturated, -output_limit, output_limit)
	last_saturated = out != unsaturated
	var pushes_deeper: bool = last_saturated and signf(error) == signf(unsaturated)
	if not pushes_deeper and dt > 0.0:
		integral = clampf(integral + ki * error * dt, -output_limit, output_limit)
	if is_finite(max_output_rate) and dt > 0.0:
		out = move_toward(last_output, out, max_output_rate * dt)
	last_output = out
	return out
