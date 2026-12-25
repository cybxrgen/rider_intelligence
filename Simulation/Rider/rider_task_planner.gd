extends RefCounted
## Decides what the rider is trying to do this step, from a RiderStateSnapshot and the player commands. No geometry, no writes to
## the simulation. `tune` is the RiderSteeringPose that owns the parameters. The control law is documented there.
## Order within a step: plan_motion(), then (once the manifold has placed the pelvis) plan_support().

# ---- Steering task ----
var lean_target: float = 0.0
var wanted_bar_angle: float = 0.0
var bar_target: float = 0.0

# ---- Posture tasks ----
var lean_demand: float = 0.0
## Predicted, filtered acceleration the posture braces against (x lateral demand, y measured, z longitudinal).
var effective_accel: Vector3 = Vector3.ZERO
## 0..1 speed gate: nothing moves at rest.
var rolling: float = 0.0
var braking: float = 0.0
var driving: float = 0.0
var bracing: float = 0.0
var arm_reach: float = 0.0
var tuck: float = 0.0
var trunk_pitch: float = 0.0
## 0 counter-balance .. 1 hang-off.
var style: float = 0.0
var hang: float = 0.0
var counter: float = 0.0
var hang_latched: bool = false

# ---- Gaze task ----
var gaze_yaw: float = 0.0

# ---- Support task (lift, shift, sit) ----
var lift: float = 0.0

var _trim: float = 0.0
var _reversing: bool = false
var _intent_seen: float = 0.0
var _brace_accel: float = 0.0
var _style_phase: float = -1.0
var _command_ref: float = 0.0
var _last_target_x: float = NAN
var _lifting: bool = false
var _lift_phase: float = 0.0
var _near_time: float = 0.0


## `s` is a RiderStateSnapshot, `geometry` the captured RiderPoseManifold, `spec` the motorcycle controls spec.
func plan_motion(s, tune, geometry, spec, dt: float) -> void:
	var lean: float = s.lean
	var speed: float = s.speed
	var delta: float = s.steering_angle
	var wheelbase: float = geometry.wheelbase
	var cos_rake: float = geometry.cos_rake
	var fast: float = smoothstep(tune.counter_lean_max_speed, tune.hang_off_full_speed, speed)
	var slow_share: float = (1.0 - fast) * smoothstep(3.5, 5.0, speed)
	var limit: float = maxf(spec.max_lean_angle, 0.05)
	# The extra lean stays in proportion to a lowered limit.
	var max_lean: float = limit + tune.low_speed_extra_lean * minf(limit / tune.posture_full_lean, 1.0) * slow_share
	var full_lean: float = tune.posture_full_lean + tune.low_speed_extra_lean * slow_share
	var goal: float = s.steering * max_lean
	if goal * lean_target < 0.0 and absf(lean_target) > 0.02:
		_reversing = true
	elif is_equal_approx(lean_target, goal) or goal == 0.0:
		_reversing = false
	var slew: float = spec.lean_rate_limit * (tune.reversal_rate_scale if _reversing else 1.0)
	lean_target = move_toward(lean_target, goal, slew * dt) if spec.lean_rate_limit > 0.0 else goal

	if s.airborne:
		_trim = 0.0
		wanted_bar_angle = s.steering * spec.steering_limit
	else:
		var error: float = lean_target - lean
		var k: float = clampf(pow(tune.reference_speed / maxf(speed, 1.0), 2.0), tune.min_gain_scale, tune.max_gain_scale)
		_trim = clampf(_trim - tune.lean_ki * k * error * dt, -tune.max_trim, tune.max_trim) if speed > 3.0 else 0.0
		var turn: float = atan(wheelbase * 9.81 * tan(lean_target) / maxf(speed * speed, 16.0)) / cos_rake
		wanted_bar_angle = turn - k * (tune.lean_kp * error - tune.lean_kd * s.lean_rate) + _trim
	if spec.steering_limit > 0.0:
		wanted_bar_angle = clampf(wanted_bar_angle, -spec.steering_limit, spec.steering_limit)
	bar_target = delta + clampf(tune.drive_gain * (wanted_bar_angle - delta) - tune.hand_damping * s.steering_rate, -tune.max_bar_offset, tune.max_bar_offset)

	# ---- Body posture ----
	var intent: float = s.throttle * tune.throttle_feedforward - s.brake * tune.brake_feedforward
	_intent_seen = lerpf(_intent_seen, intent, _blend(dt, tune.intent_washout_tau))
	var predicted_z: float = s.inertial_accel.z + clampf(tune.accel_lead * s.accel_rate, -tune.max_accel_lead, tune.max_accel_lead) + intent - _intent_seen
	# Faded out at rest: a parked machine settling on its springs is not load transfer.
	rolling = smoothstep(0.5, 2.0, speed)
	predicted_z *= rolling
	var tau: float = tune.brace_attack_tau if absf(predicted_z) > absf(_brace_accel) else tune.brace_release_tau
	_brace_accel = lerpf(_brace_accel, predicted_z, _blend(dt, tau))

	var command: float = clampf(lean_target / max_lean, -1.0, 1.0)
	var leading_lean: float = lean + tune.lean_lead * s.lean_rate
	# The command's share grows with its size and with how far the bike still has to lean, so it does not vanish as a reversal
	# passes through centre (where the bike, counter-steering, still leans the old way).
	var share: float = clampf(tune.turn_feedforward * absf(command) + absf(lean_target - leading_lean) / max_lean, 0.0, 1.0)
	lean_demand = 0.0 if s.airborne else clampf(lerpf(leading_lean, lean_target, share), -maxf(full_lean, max_lean), maxf(full_lean, max_lean))
	effective_accel = Vector3(9.81 * tan(lean_demand), s.inertial_accel.y, _brace_accel)

	var square: float = _brace_accel * _brace_accel
	var soft: float = square / (square + tune.accel_deadband * tune.accel_deadband) if square > 0.0 else 0.0
	var longitudinal: float = clampf(_brace_accel * soft / (tune.brake_full_scale if _brace_accel < 0.0 else tune.accel_full_scale), -1.0, 1.0)
	braking = maxf(-longitudinal, 0.0)
	driving = maxf(longitudinal, 0.0)
	var pace: float = smoothstep(tune.brake_slow_speed, tune.brake_fast_speed, speed)
	bracing = braking * lerpf(tune.brake_scale_slow, tune.brake_scale_fast, pace)
	arm_reach = tune.brake_arm_reach * braking * braking * pace
	# turn > 0: left.
	var turn_amount: float = clampf(lean_demand / full_lean, -1.0, 1.0)
	var crouch: float = smoothstep(tune.tuck_start_speed, tune.tuck_full_speed, speed)
	# Braking takes the trunk from the cruising posture to the braced one (built pose plus the braking terms), the more the faster.
	var sit: float = braking * pace
	tuck = crouch * (1.0 - sit)
	trunk_pitch = lerpf(lerpf(tune.upright_torso_extension * rolling, -tune.tuck_torso_flexion, crouch), 0.0, sit)
	if speed > tune.style_up_speed:
		hang_latched = true
	elif speed < tune.style_down_speed:
		hang_latched = false
	var wanted_style: float = 1.0 if hang_latched else 0.0
	_style_phase = wanted_style if _style_phase < 0.0 or dt <= 0.0 else move_toward(_style_phase, wanted_style, dt / tune.style_time)
	style = smoothstep(0.0, 1.0, _style_phase)
	hang = turn_amount * style * rolling
	# Low speed: the trunk goes to the high side of any lean, commanded or not.
	counter = turn_amount * (1.0 - style) * rolling

	# Path curvature (> 0 left): from the bar angle when slow, from the demanded lean at speed (the bars counter-steer there).
	var curvature: float = 0.0
	if not s.airborne:
		curvature = lerpf(tan(delta * cos_rake) / wheelbase, 9.81 * tan(lean_demand) / maxf(speed * speed, 16.0), fast)
	# The chord to a point d along an arc is off the heading by curvature * d / 2.
	var look: float = curvature * maxf(speed * tune.gaze_preview_time, tune.gaze_min_distance) * 0.5
	gaze_yaw = lerpf(gaze_yaw, clampf(look, -tune.gaze_max_yaw, tune.gaze_max_yaw), _blend(dt, tune.gaze_tau))


## `target_x` is where the posture wants the pelvis sideways, `miss` how far the real one is from it.
## Lifts as soon as the pelvis is more than lift_start off and stays up until it has been close for lift_sit_dwell; no timeout or pause.
## The phase ramps at a limited rate and is eased, so the lift starts and ends without a velocity step.
func plan_support(s, tune, target_x: float, miss: float, dt: float) -> void:
	var target_speed: float = 0.0 if is_nan(_last_target_x) or dt <= 0.0 else absf(target_x - _last_target_x) / dt
	_last_target_x = target_x
	# The reference trails the command, so both a key press and a ramped stick count as a change.
	var turning_in: bool = absf(s.steering - _command_ref) > tune.lift_command_step and absf(s.steering) > 0.1
	_command_ref = move_toward(_command_ref, s.steering, 2.0 * dt)
	var moving: bool = turning_in or target_speed > tune.lift_move_speed
	var allowed: bool = not s.airborne and rolling >= 1.0 and bracing < 0.3 and s.feet_attached == 2 and tune.lift_enabled
	var distance: float = absf(miss)
	_near_time = _near_time + dt if distance < tune.lift_stop and not moving else 0.0
	if not allowed or _near_time >= tune.lift_sit_dwell:
		_lifting = false
	elif distance > tune.lift_start or moving:
		_lifting = true
	_lift_phase = move_toward(_lift_phase, 1.0 if _lifting else 0.0, dt / (tune.lift_rise_time if _lifting else tune.lift_settle_time))
	lift = smoothstep(0.0, 1.0, _lift_phase)


## Exponential filter weight for one step.
static func _blend(dt: float, tau: float) -> float:
	return 1.0 - exp(-dt / tau) if tau > 0.0 else 1.0
