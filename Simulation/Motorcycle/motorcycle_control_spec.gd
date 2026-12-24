extends RefCounted
## Limits of the basic direct controls (M2.5.2): plain data plus validate(). NOT a powertrain, brake system or rider: only the
## maxima that scale the normalized inputs of MotorcycleControls (illustrative values, not measured).
##
##   drivetrain             MotorcycleDrivetrainSpec  engine, clutch, gearbox (M2.6); null = no drive: the throttle then has no effect
##   max_front_brake_torque N m  brake torque on the front wheel at brake 1
##   max_rear_brake_torque  N m  brake torque on the rear wheel at brake 1
##   front_brake_ramp_time  s    lever travel time 0 -> full for the front brake (0 = instant); the applied lever moves toward the input at 1 / time per second
##   rear_brake_ramp_time   s    same for the rear brake
##   max_steering_torque    N m  bound of the steering torque (PID output limit)
##   steering_limit         rad  symmetric steering-hinge angle limit (|angle| <= limit); 0 = no limit configured
##   max_lean_angle         rad  target lean (roll) at full steering input: target = steering * max_lean_angle
##   steering_kp            N m/rad      proportional gain of the lean PID (STATIC fallback, used only while gain_schedule == null)
##   steering_ki            N m/(rad s)  integral gain
##   steering_kd            N m s/rad    derivative gain (on the lean rate)
##   lean_rate_limit        rad/s        slew-rate limit of the TARGET lean (how fast the setpoint may move); 0 = no limit (target jumps)
##   gain_schedule          SteeringGainSchedule  speed-dependent kp / ki / kd of the lean PID; null = the static steering_kp / ki / kd
##   d_filter_alpha         -            derivative low-pass coefficient in [0, 1] (1 = unfiltered)
##   max_output_rate        N m/s        slew-rate limit of the PID output (steering torque); INF = no limit
##   airborne_steering_kp   N m/rad      AIRBORNE handlebar-angle PID (both wheels off the ground): steering input = target hinge angle
##   airborne_steering_kd   N m s/rad    (steering * steering_limit); torque on the steering hinge only, no chassis-lean feedback (mid-air whip)

var drivetrain = null
var max_front_brake_torque: float = 0.0
var max_rear_brake_torque: float = 0.0
var max_steering_torque: float = 0.0
var steering_limit: float = 0.0
var max_lean_angle: float = 0.0
var steering_kp: float = 0.0
var steering_ki: float = 0.0
var steering_kd: float = 0.0
var lean_rate_limit: float = 0.0
var gain_schedule = null
var d_filter_alpha: float = 1.0
var max_output_rate: float = INF
var airborne_steering_kp: float = 60.0
var front_brake_ramp_time: float = 0.15
var rear_brake_ramp_time: float = 0.15
var airborne_steering_kd: float = 15.0


func _init(p_front_brake: float = 0.0, p_rear_brake: float = 0.0, p_steer_torque: float = 0.0, p_limit: float = 0.0, p_lean: float = 0.0, p_kp: float = 0.0, p_ki: float = 0.0, p_kd: float = 0.0, p_lean_rate: float = 0.0) -> void:
	max_front_brake_torque = p_front_brake
	max_rear_brake_torque = p_rear_brake
	max_steering_torque = p_steer_torque
	steering_limit = p_limit
	max_lean_angle = p_lean
	steering_kp = p_kp
	steering_ki = p_ki
	steering_kd = p_kd
	lean_rate_limit = p_lean_rate


func validate() -> PackedStringArray:
	var errors: PackedStringArray = PackedStringArray()
	for pair in [["max_front_brake_torque", max_front_brake_torque], ["max_rear_brake_torque", max_rear_brake_torque],
			["max_steering_torque", max_steering_torque], ["steering_limit", steering_limit],
			["max_lean_angle", max_lean_angle], ["steering_kp", steering_kp], ["steering_ki", steering_ki], ["steering_kd", steering_kd], ["lean_rate_limit", lean_rate_limit]]:
		if not (is_finite(pair[1]) and pair[1] >= 0.0):
			errors.append("controls: %s must be finite and >= 0 (got %s)" % [pair[0], pair[1]])
	if not (d_filter_alpha >= 0.0 and d_filter_alpha <= 1.0):
		errors.append("controls: d_filter_alpha must be in [0, 1] (got %s)" % d_filter_alpha)
	if not (max_output_rate >= 0.0):
		errors.append("controls: max_output_rate must be >= 0 (got %s)" % max_output_rate)
	for pair in [["front_brake_ramp_time", front_brake_ramp_time], ["rear_brake_ramp_time", rear_brake_ramp_time], ["airborne_steering_kp", airborne_steering_kp], ["airborne_steering_kd", airborne_steering_kd]]:
		if not (is_finite(pair[1]) and pair[1] >= 0.0):
			errors.append("controls: %s must be finite and >= 0 (got %s)" % [pair[0], pair[1]])
	if gain_schedule != null:
		errors.append_array(gain_schedule.validate())
	if drivetrain != null:
		errors.append_array(drivetrain.validate())
	if is_finite(max_lean_angle) and max_lean_angle >= PI / 2.0:
		errors.append("controls: max_lean_angle must be < pi/2 rad (got %s)" % max_lean_angle)
	if is_finite(steering_limit) and steering_limit >= PI:
		errors.append("controls: steering_limit must be < pi rad (got %s)" % steering_limit)
	return errors


func duplicate_spec():
	var copy = (load("res://Simulation/Motorcycle/motorcycle_control_spec.gd")).new(max_front_brake_torque, max_rear_brake_torque, max_steering_torque, steering_limit, max_lean_angle, steering_kp, steering_ki, steering_kd, lean_rate_limit)
	copy.gain_schedule = gain_schedule.duplicate_schedule() if gain_schedule != null else null
	copy.d_filter_alpha = d_filter_alpha
	copy.max_output_rate = max_output_rate
	copy.front_brake_ramp_time = front_brake_ramp_time
	copy.rear_brake_ramp_time = rear_brake_ramp_time
	copy.airborne_steering_kp = airborne_steering_kp
	copy.airborne_steering_kd = airborne_steering_kd
	copy.drivetrain = drivetrain.duplicate_spec() if drivetrain != null else null
	return copy
