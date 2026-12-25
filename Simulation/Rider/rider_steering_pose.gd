extends RefCounted
## Adaptive riding pose: the rider steers by moving. It only CHOOSES JOINT TARGETS (RiderController.target_generator); the only physical effect is
## the joint actuators' equal and opposite torques, carried to the handlebar by the hand grips. No force, motor, pose or velocity write.
##
## ---- Why the targets follow the bar ----
## A fixed arm posture is a spring on the steering: every bar rotation (trail, gyroscopics) is pushed back to centre. Here the arm targets are
## rebuilt each step by two-bone IK to the grips where they ARE, rotated about the steering axis by a chosen offset:
##     bar_target = delta + drive_gain * (delta_wanted - delta) - hand_damping * delta_rate
## offset 0 = the arms let the bar move freely about its own position; otherwise they push it towards delta_wanted.
## The trunk used by the IK is the INTENDED one (neutral plus body lean), not the measured one, so the arms still carry a sagging trunk.
##
## ---- Wanted bar angle (counter-steering) ----
## lean_target = steering input * max_lean_angle, slewed by lean_rate_limit (controls spec). With phi = lean (+ left) and delta (+ left):
##     delta_wanted = turn angle of lean_target  -  k (lean_kp (lean_target - phi)  -  lean_kd phi_rate)  +  trim
## To lean left from upright the bars first go RIGHT. k = (reference_speed / v)^2 within [min_gain_scale, max_gain_scale], because the roll
## response to a bar angle grows with v^2. trim is a slow integral of the lean error. Airborne: delta_wanted = steering * steering_limit.
## Zero input means "ride upright". Below the speed where steering has authority the machine can still fall.
##
## ---- Body posture ----
## Always active: the posture is a continuous function of the machine's motion, with or without input.
## "Inertial" acceleration = MINUS the chassis acceleration, chassis frame (+Z: speeding up, -Z: slowing down). It is the velocity difference per
## step through an exponential filter (accel_filter_tau). The longitudinal value used is
##     measured + accel_lead * measured_rate + (intent - intent_seen)
## intent = what throttle / brake are about to do; intent_seen follows it with intent_washout_tau, so a control counts only while it is ahead of
## the chassis and a HELD control adds nothing: engine braking, drag or a slope shape the posture through the measurement alone. The result
## builds with brace_attack_tau and relaxes with brace_release_tau, and the response is smooth from zero (no threshold).
## Lateral: lean_demand = lean + lean_lead * lean_rate, pulled towards the commanded lean in proportion to the steering command.
## Braking: pelvis and torso pitch back; under hard braking the pelvis also slides back. Acceleration: the torso folds forward. Turning: below counter_lean_max_speed
## a lean (commanded or not) moves the trunk to the OUTSIDE, above hang_off_full_speed to the inside (pelvis shift / roll / yaw, inside knee out), smoothstep between.
## The pelvis has no actuator (it rests on the seat): it is moved by the leg targets, two-bone IK from the intended pelvis to the feet on the
## pegs, as the arms follow the bars. The head stays level with the horizon at every speed and yaws towards the predicted path.
## Lumbar, hip and knee kp / kd scale with the effective gravity |g - a| between gain_scale_min and gain_scale_max.
## Target velocities are not supplied: RiderPoseController takes the finite difference of successive continuous targets.
##
## ---- Defaults ----
## ESTIMATES, checked only on the prototype motorcycle. Gravity 9.81 is used for the turn angle only.

const RiderActuatorConfig = preload("res://Simulation/Rider/rider_actuator_config.gd")

var lean_kp: float = 0.90
var lean_kd: float = 0.14
var lean_ki: float = 0.15
var max_trim: float = 0.08
var reference_speed: float = 14.0
var min_gain_scale: float = 0.4
var max_gain_scale: float = 2.0
var drive_gain: float = 4.0
var hand_damping: float = 0.04
var max_bar_offset: float = 0.25
## Trunk roll into the turn per radian of lean target; the neck counter-rolls by the same angle.
var body_lean_gain: float = 0.3

## Acceleration estimate. Feedforward in m/s^2 at full command; the deadband keeps a steady cruising throttle from moving the rider.
var accel_filter_tau: float = 0.08
var throttle_feedforward: float = 3.0
var brake_feedforward: float = 6.0
## Half-response point of the soft threshold (m/s^2): suppresses ripple without a hard edge.
var accel_deadband: float = 0.35
var accel_full_scale: float = 4.0
## Deceleration for the full braking posture (m/s^2).
var brake_full_scale: float = 6.0
## Prediction horizon (s) and the filter of the measured acceleration's rate of change; the lead is limited to max_accel_lead (m/s^2).
var accel_lead: float = 0.10
var jerk_filter_tau: float = 0.08
var max_accel_lead: float = 1.5
var intent_washout_tau: float = 0.35
var brace_attack_tau: float = 0.10
var brace_release_tau: float = 0.30
var lean_lead: float = 0.20
var max_measured_accel: float = 30.0
var turn_feedforward: float = 0.6
## Posture amplitudes at full effect (rad, m).
var brake_pelvis_pitch: float = 0.10
## Small on this rider: the tuck has the arms almost straight, so raising the shoulders makes the hands pull (0.22 raised the grip peak).
var brake_torso_extension: float = 0.06
var brake_pelvis_back: float = 0.03
var accel_torso_flexion: float = 0.14
var turn_pelvis_roll: float = 0.08
var turn_pelvis_yaw: float = 0.08
var turn_pelvis_shift: float = 0.05
var counter_pelvis_shift: float = 0.09
var turn_torso_roll: float = 0.06
var counter_torso_roll: float = 0.35
var knee_open: float = 0.12
## Knees press into the tank under braking (same unit as knee_open).
var brake_knee_squeeze: float = 0.04
var elbow_flare: float = 0.04
## Braking posture against speed: its amplitude goes from brake_scale_slow to brake_scale_fast between the two speeds (smoothstep), and at
## speed a hard stop also raises the trunk away from the bar (brake_arm_reach, rad, with the square of the braking level), extending the elbows.
var brake_slow_speed: float = 5.0
var brake_fast_speed: float = 28.0
var brake_scale_slow: float = 0.4
var brake_scale_fast: float = 1.4
var brake_arm_reach: float = 0.12
## Tuck: upright when slow (once rolling; the built pose at rest), smoothly into an aerodynamic crouch between the two speeds (m/s). Torso pitch (rad, + back), pelvis slide back (m),
## knees towards the tank. Braking sits the rider up out of the crouch in proportion to the braking level.
var tuck_start_speed: float = 8.0
var tuck_full_speed: float = 32.0
var upright_torso_extension: float = 0.20
var tuck_torso_flexion: float = 0.05
var tuck_pelvis_back: float = 0.04
var tuck_knee_squeeze: float = 0.04
## Extra lean the steering command may ask for when slow (rad), made balanceable by the counter-lean; gone at hang_off_full_speed.
var low_speed_extra_lean: float = 0.15
## Lean (rad) that produces the full turning posture at speed. A property of the rider, NOT the command limit (spec.max_lean_angle): a small
## limit must not turn a small lean into a full-amplitude movement.
var posture_full_lean: float = 0.35
## Speed regimes (m/s).
var counter_lean_max_speed: float = 7.0
var hang_off_full_speed: float = 12.0
## Gain modulation: factor on the built lumbar / hip / knee kp at 1 g and at (1 g + gain_full_load).
var gain_scale_min: float = 0.9
var gain_scale_max: float = 1.3
var gain_full_load: float = 3.0

## Diagnostics of the last step.
var lean_target: float = 0.0
var wanted_bar_angle: float = 0.0
var bar_target: float = 0.0
var inertial_accel: Vector3 = Vector3.ZERO
var effective_accel: Vector3 = Vector3.ZERO
var lean_demand: float = 0.0
var gain_scale: float = 1.0
## Intended pelvis (chassis frame) of the last step, for the debug view; valid once has_target_pelvis.
var target_pelvis: Transform3D
var has_target_pelvis: bool = false

var _trim: float = 0.0
var _wheelbase: float = 1.4
var _cos_rake: float = 0.9
var _arms: Array = []
var _legs: Array = []
var _torso: Transform3D
var _pelvis: Transform3D
var _head_q: Quaternion
## Posture style: 0 counter-balance .. 1 hang-off. It latches to hang-off above style_up_speed and back below style_down_speed, and moves
## there over style_time, so the two sideways movements (which oppose each other) do not sit cancelled at a steady speed.
var style_up_speed: float = 10.5
var style_down_speed: float = 9.0
var style_time: float = 0.8
var _hang_latched: bool = false
var _style_phase: float = -1.0
## Lift, shift, sit: when the pelvis is more than lift_start off sideways, the legs raise it off the seat, it moves over, and settles again.
var lift_height: float = 0.035
var lift_start: float = 0.035
var lift_stop: float = 0.02
var lift_rise_time: float = 0.3
var lift_settle_time: float = 0.45
## The rider sits only once the pelvis has stayed within lift_stop of the target this long (s).
var lift_sit_dwell: float = 0.25
## Master switch of the lift.
var lift_enabled: bool = true
## The lift also starts at once when the steering command changes by more than lift_command_step, or the sideways target moves faster than
## lift_move_speed (m/s), so the rider is already light when the pose sets off; it does not sit while the target is still moving.
var lift_command_step: float = 0.4
var lift_move_speed: float = 0.08
var _command_ref: float = 0.0
## A steering reversal slews lean_target this many times faster than lean_rate_limit, all the way to the new side (no change of speed at
## neutral), so the posture and the bars set off without first spending the whole unwind at the normal rate.
var reversal_rate_scale: float = 2.0
var _reversing: bool = false
var _last_target_x: float = NAN
## While light, the legs aim past the sideways target by this share of the remaining error, at most lift_max_push (m).
var lift_push: float = 0.5
var lift_max_push: float = 0.04
## Extra hip and knee gain while lifting: the factor on kp is 1 + lift_stiffness * lift.
var lift_stiffness: float = 2.0
## 0 seated .. 1 fully lifted, of the last step.
var lift: float = 0.0
var _lift_phase: float = 0.0
var _lifting: bool = false
var _near_time: float = 0.0
## Gaze: the rider looks at the point `gaze_preview_time` ahead (at least `gaze_min_distance` m) on the predicted arc.
var gaze_preview_time: float = 1.5
var gaze_min_distance: float = 5.0
var gaze_max_yaw: float = 0.6
var gaze_tau: float = 0.2
## Head yaw from the bike's heading (rad, > 0 left) of the last step.
var gaze_yaw: float = 0.0
var _last_velocity: Vector3 = Vector3.ZERO
var _has_velocity: bool = false
var _accel_rate: float = 0.0
var _intent_seen: float = 0.0
var _brace_accel: float = 0.0
## [actuator, built kp, built kd]
var _modulated: Array = []
## Results of _solve_two_bone (members, so a step creates no container).
var _upper_q: Quaternion
var _lower_q: Quaternion
var _bend_angle: float = 0.0


## Captures the neutral pose. Call right after the rider was built. Returns null without motorcycle controls.
static func create(assembly):
	var bike = assembly.motorcycle
	if bike == null or bike.controls == null:
		return null
	var pose = (load("res://Simulation/Rider/rider_steering_pose.gd")).new()
	var inv: Quaternion = bike.chassis.orientation.inverse()
	var torso = assembly.bodies["torso"]
	pose._torso = Transform3D(Basis(inv * torso.orientation), inv * (torso.position - bike.chassis.position))
	var pelvis = assembly.bodies["pelvis"]
	pose._pelvis = Transform3D(Basis(inv * pelvis.orientation), inv * (pelvis.position - bike.chassis.position))
	pose._head_q = inv * assembly.bodies["head"].orientation
	var separation: Vector3 = inv * (bike.front_wheel.position - bike.rear_wheel.position)
	pose._wheelbase = absf(separation.z)
	pose._cos_rake = absf((inv * bike.steering_joint.world_axis_a()).y)
	for side in ["_r", "_l"]:
		pose._arms.append(pose._capture_arm(assembly, side))
		pose._legs.append(pose._capture_leg(assembly, side))
	for joint_name in ["lumbar", "hip_r", "hip_l", "knee_r", "knee_l"]:
		var actuator = assembly.controller.actuators[joint_name]
		pose._modulated.append([actuator, actuator.kp, actuator.kd])
	return pose


func _capture_arm(assembly, side: String) -> Dictionary:
	var bike = assembly.motorcycle
	var inv: Quaternion = bike.chassis.orientation.inverse()
	var limb: Dictionary = _capture_limb(assembly, side, "shoulder", "elbow", "wrist", "upper_arm", "forearm")
	limb.grip = assembly.grips["right" if side == "_r" else "left"]
	limb.hand_on_bar = (inv * bike.steering.orientation).inverse() * (inv * assembly.bodies["hand" + side].orientation)
	return limb


func _capture_leg(assembly, side: String) -> Dictionary:
	var inv: Quaternion = assembly.motorcycle.chassis.orientation.inverse()
	var limb: Dictionary = _capture_limb(assembly, side, "hip", "knee", "ankle", "thigh", "shank")
	limb.grip = assembly.foot_grips["right" if side == "_r" else "left"]
	limb.foot_q = inv * assembly.bodies["foot" + side].orientation
	limb.ankle = inv * (limb.end.world_anchor_a() - assembly.motorcycle.chassis.position)
	return limb


func _capture_limb(assembly, side: String, root_name: String, mid_name: String, end_name: String, upper_body: String, lower_body: String) -> Dictionary:
	var bike = assembly.motorcycle
	var inv: Quaternion = bike.chassis.orientation.inverse()
	var root = assembly.joints[root_name + side]
	var mid = assembly.joints[mid_name + side]
	var end = assembly.joints[end_name + side]
	var s: Vector3 = inv * (root.world_anchor_a() - bike.chassis.position)
	var e: Vector3 = inv * (mid.world_anchor_a() - bike.chassis.position)
	var w: Vector3 = inv * (end.world_anchor_a() - bike.chassis.position)
	var upper: Vector3 = (e - s).normalized()
	var lower: Vector3 = (w - e).normalized()
	var normal: Vector3 = upper.cross(lower).normalized()
	return {"sign": 1.0 if side == "_r" else -1.0, "root": root, "end": end,
		"root_name": root_name + side, "mid_name": mid_name + side, "end_name": end_name + side,
		"l1": e.distance_to(s), "l2": w.distance_to(e), "pole": e - (s + w) * 0.5,
		"flexion": upper.angle_to(lower),
		"upper_frame": _frame(upper, normal).inverse() * Basis(inv * assembly.bodies[upper_body + side].orientation),
		"lower_frame": _frame(lower, normal).inverse() * Basis(inv * assembly.bodies[lower_body + side].orientation)}


static func _frame(y: Vector3, z: Vector3) -> Basis:
	return Basis(y.cross(z), y, z)


## The target generator.
func update(controller, dt: float) -> void:
	var bike = controller.motorcycle
	var controls = bike.controls
	var chassis = bike.chassis
	var inv: Quaternion = chassis.orientation.inverse()
	var up: Vector3 = inv * Vector3.UP
	var lean: float = atan2(up.x, up.y)
	var lean_rate: float = chassis.angular_velocity.dot(chassis.orientation * Vector3.BACK)
	var speed: float = absf(chassis.linear_velocity.dot(chassis.orientation * Vector3.FORWARD))
	var spec = controls.spec
	var fast: float = smoothstep(counter_lean_max_speed, hang_off_full_speed, speed)
	var slow_share: float = (1.0 - fast) * smoothstep(3.5, 5.0, speed)
	var limit: float = maxf(spec.max_lean_angle, 0.05)
	# The extra lean stays in proportion to a lowered limit.
	var max_lean: float = limit + low_speed_extra_lean * minf(limit / posture_full_lean, 1.0) * slow_share
	var full_lean: float = posture_full_lean + low_speed_extra_lean * slow_share
	var goal: float = controls.steering * max_lean
	if goal * lean_target < 0.0 and absf(lean_target) > 0.02:
		_reversing = true
	elif is_equal_approx(lean_target, goal) or goal == 0.0:
		_reversing = false
	var slew: float = spec.lean_rate_limit * (reversal_rate_scale if _reversing else 1.0)
	lean_target = move_toward(lean_target, goal, slew * dt) if spec.lean_rate_limit > 0.0 else goal

	var joint = bike.steering_joint
	var delta: float = joint.angle()
	if controls.airborne:
		_trim = 0.0
		wanted_bar_angle = controls.steering * spec.steering_limit
	else:
		var error: float = lean_target - lean
		var k: float = clampf(pow(reference_speed / maxf(speed, 1.0), 2.0), min_gain_scale, max_gain_scale)
		_trim = clampf(_trim - lean_ki * k * error * dt, -max_trim, max_trim) if speed > 3.0 else 0.0
		var turn: float = atan(_wheelbase * 9.81 * tan(lean_target) / maxf(speed * speed, 16.0)) / _cos_rake
		wanted_bar_angle = turn - k * (lean_kp * error - lean_kd * lean_rate) + _trim
	if spec.steering_limit > 0.0:
		wanted_bar_angle = clampf(wanted_bar_angle, -spec.steering_limit, spec.steering_limit)
	bar_target = delta + clampf(drive_gain * (wanted_bar_angle - delta) - hand_damping * joint.angle_rate(), -max_bar_offset, max_bar_offset)

	# ---- Body posture ----
	var previous_z: float = inertial_accel.z
	_estimate_acceleration(chassis, inv, dt)
	if dt > 0.0:
		_accel_rate = lerpf(_accel_rate, (inertial_accel.z - previous_z) / dt, _blend(dt, jerk_filter_tau))
	var intent: float = controls.throttle * throttle_feedforward \
		- maxf(controls.brake, maxf(controls.front_brake, controls.rear_brake)) * brake_feedforward
	_intent_seen = lerpf(_intent_seen, intent, _blend(dt, intent_washout_tau))
	var predicted_z: float = inertial_accel.z + clampf(accel_lead * _accel_rate, -max_accel_lead, max_accel_lead) + intent - _intent_seen
	# Faded out at rest: a parked machine settling on its springs is not load transfer.
	var rolling: float = smoothstep(0.5, 2.0, speed)
	predicted_z *= rolling
	var tau: float = brace_attack_tau if absf(predicted_z) > absf(_brace_accel) else brace_release_tau
	_brace_accel = lerpf(_brace_accel, predicted_z, _blend(dt, tau))

	var command: float = clampf(lean_target / max_lean, -1.0, 1.0)
	var leading_lean: float = lean + lean_lead * lean_rate
	# The command's share grows with its size and with how far the bike still has to lean, so it does not vanish as a reversal
	# passes through centre (where the bike, counter-steering, still leans the old way).
	var share: float = clampf(turn_feedforward * absf(command) + absf(lean_target - leading_lean) / max_lean, 0.0, 1.0)
	lean_demand = 0.0 if controls.airborne else clampf(lerpf(leading_lean, lean_target, share), -maxf(full_lean, max_lean), maxf(full_lean, max_lean))
	effective_accel = Vector3(9.81 * tan(lean_demand), inertial_accel.y, _brace_accel)

	var square: float = _brace_accel * _brace_accel
	var soft: float = square / (square + accel_deadband * accel_deadband) if square > 0.0 else 0.0
	var longitudinal: float = clampf(_brace_accel * soft / (brake_full_scale if _brace_accel < 0.0 else accel_full_scale), -1.0, 1.0)
	var braking: float = maxf(-longitudinal, 0.0)
	var driving: float = maxf(longitudinal, 0.0)
	var pace: float = smoothstep(brake_slow_speed, brake_fast_speed, speed)
	var bracing: float = braking * lerpf(brake_scale_slow, brake_scale_fast, pace)
	var arm_reach: float = brake_arm_reach * braking * braking * pace
	# turn > 0: left.
	var turn_amount: float = clampf(lean_demand / full_lean, -1.0, 1.0)
	var crouch: float = smoothstep(tuck_start_speed, tuck_full_speed, speed)
	# Braking takes the trunk from the cruising posture to the braced one (built pose plus the braking terms), the more the faster.
	var sit: float = braking * pace
	var tuck: float = crouch * (1.0 - sit)
	var trunk_pitch: float = lerpf(lerpf(upright_torso_extension * rolling, -tuck_torso_flexion, crouch), 0.0, sit)
	if speed > style_up_speed:
		_hang_latched = true
	elif speed < style_down_speed:
		_hang_latched = false
	var wanted_style: float = 1.0 if _hang_latched else 0.0
	_style_phase = wanted_style if _style_phase < 0.0 or dt <= 0.0 else move_toward(_style_phase, wanted_style, dt / style_time)
	var style: float = smoothstep(0.0, 1.0, _style_phase)
	var hang: float = turn_amount * style * rolling
	# Low speed: the trunk goes to the high side of any lean, commanded or not.
	var counter: float = turn_amount * (1.0 - style) * rolling
	_modulate_gains()

	var pelvis_q: Quaternion = Quaternion(Vector3.BACK, turn_pelvis_roll * (hang - counter)) * Quaternion(Vector3.UP, turn_pelvis_yaw * hang) \
		* Quaternion(Vector3.RIGHT, brake_pelvis_pitch * bracing) * _pelvis.basis.get_rotation_quaternion()
	var pelvis: Transform3D = Transform3D(Basis(pelvis_q),
		_pelvis.origin + Vector3(counter_pelvis_shift * counter - turn_pelvis_shift * hang, 0.0, brake_pelvis_back * braking * bracing + tuck_pelvis_back * tuck))

	var actual: Vector3 = inv * (controller.assembly.bodies["pelvis"].position - chassis.position)
	var miss: float = pelvis.origin.x - actual.x
	var target_speed: float = 0.0 if is_nan(_last_target_x) or dt <= 0.0 else absf(pelvis.origin.x - _last_target_x) / dt
	_last_target_x = pelvis.origin.x
	# The reference trails the command, so both a key press and a ramped stick count as a change.
	var turning_in: bool = absf(controls.steering - _command_ref) > lift_command_step and absf(controls.steering) > 0.1
	_command_ref = move_toward(_command_ref, controls.steering, 2.0 * dt)
	_update_lift(dt, absf(miss), turning_in or target_speed > lift_move_speed, not controls.airborne and rolling >= 1.0 and bracing < 0.3 and controller.assembly.feet_attached() == 2)
	pelvis.origin.y += lift_height * lift
	# The sideways overshoot is an effort for the legs, not part of the pose: the target shown (and tracked) leaves it out.
	target_pelvis = pelvis
	pelvis.origin.x += clampf(lift_push * miss, -lift_max_push, lift_max_push) * lift
	has_target_pelvis = true
	var joints: Dictionary = controller.assembly.joints
	var lumbar: Vector3 = pelvis * joints["lumbar"].local_anchor_a
	var roll: float = body_lean_gain * lean_demand * (2.0 * style - 1.0) * rolling + turn_torso_roll * hang - counter_torso_roll * counter
	var torso_q: Quaternion = Quaternion(Vector3.BACK, roll) \
		* Quaternion(Vector3.RIGHT, trunk_pitch + brake_torso_extension * bracing + arm_reach - accel_torso_flexion * driving) * _torso.basis.get_rotation_quaternion()
	var torso: Transform3D = Transform3D(Basis(torso_q), lumbar - torso_q * joints["lumbar"].local_anchor_b)
	_orient(controller, "lumbar", pelvis_q, torso_q)
	# Path curvature (> 0 left): from the bar angle when slow, from the demanded lean at speed (the bars counter-steer there).
	var curvature: float = 0.0
	if not controls.airborne:
		curvature = lerpf(tan(delta * _cos_rake) / _wheelbase, 9.81 * tan(lean_demand) / maxf(speed * speed, 16.0), fast)
	# The chord to a point d along an arc is off the heading by curvature * d / 2.
	var look: float = curvature * maxf(speed * gaze_preview_time, gaze_min_distance) * 0.5
	gaze_yaw = lerpf(gaze_yaw, clampf(look, -gaze_max_yaw, gaze_max_yaw), _blend(dt, gaze_tau))
	var forward: Vector3 = chassis.orientation * Vector3.FORWARD
	var gaze: Quaternion = Quaternion(Vector3.UP, atan2(-forward.x, -forward.z) + gaze_yaw)
	# Relative to the torso where it actually is, so trunk tracking error does not tip the head.
	var actual_torso: Quaternion = inv * controller.actuators["neck"].joint.body_a.orientation
	_orient(controller, "neck", actual_torso, inv * gaze * _head_q)

	for leg in _legs:
		_update_leg(controller, leg, pelvis, hang, brake_knee_squeeze * bracing + tuck_knee_squeeze * tuck)

	var axis: Vector3 = inv * joint.world_axis_a()
	var pivot: Vector3 = inv * (joint.world_anchor_a() - chassis.position)
	var turn_bar: Quaternion = Quaternion(axis.normalized(), bar_target - delta)
	for arm in _arms:
		# Elbows move out when the trunk rises under braking or moves to their side, clear of the tank and the ribs.
		var flare: float = elbow_flare * (bracing + maxf(-hang * arm.sign, 0.0) + maxf(counter * arm.sign, 0.0))
		_update_arm(controller, arm, torso, turn_bar, pivot, Vector3(arm.sign * flare, 0.0, 0.0))


## Inertial (minus chassis) acceleration in the chassis frame, exponentially filtered. The first step only records the velocity.
func _estimate_acceleration(chassis, inv: Quaternion, dt: float) -> void:
	var velocity: Vector3 = chassis.linear_velocity
	if _has_velocity and dt > 0.0:
		var sample: Vector3 = (inv * (_last_velocity - velocity) / dt).limit_length(max_measured_accel)
		var alpha: float = 1.0 - exp(-dt / accel_filter_tau) if accel_filter_tau > 0.0 else 1.0
		inertial_accel = inertial_accel.lerp(sample, alpha)
	_last_velocity = velocity
	_has_velocity = true


## Exponential filter weight for one step.
static func _blend(dt: float, tau: float) -> float:
	return 1.0 - exp(-dt / tau) if tau > 0.0 else 1.0


## Scales the built lumbar / hip / knee gains with the effective gravity. A value the rule set refuses is not written.
func _modulate_gains() -> void:
	var load_excess: float = Vector3(effective_accel.x, -9.81, effective_accel.z).length() - 9.81
	gain_scale = lerpf(gain_scale_min, gain_scale_max, smoothstep(0.0, gain_full_load, load_excess))
	for entry in _modulated:
		var scale: float = gain_scale * (1.0 if entry[0] == _modulated[0][0] else 1.0 + lift_stiffness * lift)
		var kp: float = entry[1] * scale
		var kd: float = entry[2] * sqrt(maxf(scale, 0.0))
		if RiderActuatorConfig.value_ok("kp", kp) and RiderActuatorConfig.value_ok("kd", kd):
			entry[0].kp = kp
			entry[0].kd = kd


func _release_limb(controller, limb: Dictionary) -> void:
	if controller.pose.is_continuous(limb.root_name):
		controller.pose.transition_joint(limb.root_name, Quaternion.IDENTITY)
	if controller.pose.is_continuous(limb.mid_name):
		controller.pose.transition_joint(limb.mid_name, 0.0)
	if controller.pose.is_continuous(limb.end_name):
		controller.pose.transition_joint(limb.end_name, Quaternion.IDENTITY)


func _update_leg(controller, leg: Dictionary, pelvis: Transform3D, hang: float, squeeze: float) -> void:
	if not leg.grip.gripped:
		_release_limb(controller, leg)
		return
	var hip: Vector3 = pelvis * leg.root.local_anchor_a
	# Inside knee (the side turned towards) goes out towards the apex; the outside one presses towards the tank.
	var inside: float = maxf(-hang * leg.sign, 0.0)
	var outside: float = maxf(hang * leg.sign, 0.0)
	_solve_two_bone(leg, hip, leg.ankle, leg.pole + Vector3(leg.sign * knee_open * (inside - 0.5 * outside) - leg.sign * squeeze, 0.0, 0.0))
	_orient(controller, leg.root_name, pelvis.basis.get_rotation_quaternion(), _upper_q)
	controller.pose.set_continuous_target(leg.mid_name, _bend_angle)
	_orient(controller, leg.end_name, _lower_q, leg.foot_q)


func _update_arm(controller, arm: Dictionary, torso: Transform3D, turn_bar: Quaternion, pivot: Vector3, flare: Vector3) -> void:
	var grip = arm.grip
	if not grip.gripped:
		_release_limb(controller, arm)
		return
	var chassis = controller.motorcycle.chassis
	var inv: Quaternion = chassis.orientation.inverse()
	var grip_point: Vector3 = pivot + turn_bar * (inv * (grip.world_anchor_a() - chassis.position) - pivot)
	var hand_q: Quaternion = turn_bar * (inv * controller.motorcycle.steering.orientation) * arm.hand_on_bar
	var wrist_point: Vector3 = grip_point - hand_q * (grip.local_anchor_b - arm.end.local_anchor_b)
	_solve_two_bone(arm, torso * arm.root.local_anchor_a, wrist_point, arm.pole + flare)
	_orient(controller, arm.root_name, torso.basis.get_rotation_quaternion(), _upper_q)
	controller.pose.set_continuous_target(arm.mid_name, _bend_angle)
	_orient(controller, arm.end_name, _lower_q, hand_q)


## Two-bone IK from `root` to `target`, bending towards `pole`; writes _upper_q, _lower_q (chassis frame) and _bend_angle (joint angle).
func _solve_two_bone(limb: Dictionary, root: Vector3, target: Vector3, pole: Vector3) -> void:
	var l1: float = limb.l1
	var l2: float = limb.l2
	var reach: Vector3 = target - root
	var dist: float = clampf(reach.length(), absf(l1 - l2) + 0.01, l1 + l2 - 0.005)
	var dir: Vector3 = reach.normalized()
	var along: float = (l1 * l1 - l2 * l2 + dist * dist) / (2.0 * dist)
	var bend: Vector3 = (pole - dir * dir.dot(pole)).normalized()
	var middle: Vector3 = root + dir * along + bend * sqrt(maxf(l1 * l1 - along * along, 0.0))
	var upper: Vector3 = (middle - root).normalized()
	var lower: Vector3 = (root + dir * dist - middle).normalized()
	var normal: Vector3 = upper.cross(lower).normalized()
	_upper_q = (_frame(upper, normal) * limb.upper_frame).get_rotation_quaternion()
	_lower_q = (_frame(lower, normal) * limb.lower_frame).get_rotation_quaternion()
	_bend_angle = upper.angle_to(lower) - limb.flexion


## Ball joint target that puts the child at `child_q` under a parent at `parent_q` (both chassis frame).
## Lifts as soon as the pelvis is more than lift_start off and stays up until it has been close for lift_sit_dwell; no timeout or pause.
## The phase ramps at a limited rate and is eased, so the lift starts and ends without a velocity step.
func _update_lift(dt: float, miss: float, moving: bool, allowed: bool) -> void:
	_near_time = _near_time + dt if miss < lift_stop and not moving else 0.0
	allowed = allowed and lift_enabled
	if not allowed or _near_time >= lift_sit_dwell:
		_lifting = false
	elif miss > lift_start or moving:
		_lifting = true
	_lift_phase = move_toward(_lift_phase, 1.0 if _lifting else 0.0, dt / (lift_rise_time if _lifting else lift_settle_time))
	lift = smoothstep(0.0, 1.0, _lift_phase)


func _orient(controller, joint_name: String, parent_q: Quaternion, child_q: Quaternion) -> void:
	var rest: Quaternion = controller.actuators[joint_name].rest_rotation()
	controller.pose.set_continuous_target(joint_name, (parent_q.inverse() * child_q * rest.inverse()).normalized())
