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

const Observer = preload("res://Simulation/Rider/rider_state_observer.gd")
const Planner = preload("res://Simulation/Rider/rider_task_planner.gd")
const Manifold = preload("res://Simulation/Rider/rider_pose_manifold.gd")
const Scheduler = preload("res://Simulation/Rider/rider_actuator_scheduler.gd")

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

## Posture style: 0 counter-balance .. 1 hang-off. It latches to hang-off above style_up_speed and back below style_down_speed, and moves
## there over style_time, so the two sideways movements (which oppose each other) do not sit cancelled at a steady speed.
var style_up_speed: float = 10.5
var style_down_speed: float = 9.0
var style_time: float = 0.8
var _hang_latched: bool = false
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
## A steering reversal slews lean_target this many times faster than lean_rate_limit, all the way to the new side (no change of speed at
## neutral), so the posture and the bars set off without first spending the whole unwind at the normal rate.
var reversal_rate_scale: float = 2.0
## While light, the legs aim past the sideways target by this share of the remaining error, at most lift_max_push (m).
var lift_push: float = 0.5
var lift_max_push: float = 0.04
## Extra hip and knee gain while lifting: the factor on kp is 1 + lift_stiffness * lift.
var lift_stiffness: float = 2.0
## 0 seated .. 1 fully lifted, of the last step.
var lift: float = 0.0
## Gaze: the rider looks at the point `gaze_preview_time` ahead (at least `gaze_min_distance` m) on the predicted arc.
var gaze_preview_time: float = 1.5
var gaze_min_distance: float = 5.0
var gaze_max_yaw: float = 0.6
var gaze_tau: float = 0.2
## Head yaw from the bike's heading (rad, > 0 left) of the last step.
var gaze_yaw: float = 0.0

var observer = Observer.new()
var planner = Planner.new()
var manifold = Manifold.new()
var scheduler = Scheduler.new()
## Injection point for environment perception (RiderEnvironmentProvider or null). Nothing in update() reads it yet.
var environment_provider = null


## Captures the neutral pose. Call right after the rider was built. Returns null without motorcycle controls.
static func create(assembly):
	var bike = assembly.motorcycle
	if bike == null or bike.controls == null:
		return null
	var pose = (load("res://Simulation/Rider/rider_steering_pose.gd")).new()
	pose.manifold.capture(assembly)
	pose.scheduler.setup(assembly.controller)
	return pose


## The target generator.
func update(controller, dt: float) -> void:
	var state = observer.observe(controller, self, dt)
	# A non-finite measurement: keep the previous references.
	if not state.valid:
		return
	planner.plan_motion(state, self, manifold, controller.motorcycle.controls.spec, dt)
	# Gains use the lift of the previous step: this step's lift needs the pelvis reference first.
	scheduler.schedule(controller, self, planner.effective_accel, planner.lift)
	var pelvis: Transform3D = manifold.pelvis_reference(planner, self)
	var miss: float = pelvis.origin.x - state.pelvis_position.x
	planner.plan_support(state, self, pelvis.origin.x, miss, dt)
	manifold.solve(controller, state, planner, self, pelvis, miss)
	manifold.publish(controller.pose)
	_publish_diagnostics(state)


func _publish_diagnostics(state) -> void:
	lean_target = planner.lean_target
	wanted_bar_angle = planner.wanted_bar_angle
	bar_target = planner.bar_target
	inertial_accel = state.inertial_accel
	effective_accel = planner.effective_accel
	lean_demand = planner.lean_demand
	gain_scale = scheduler.gain_scale
	target_pelvis = manifold.target.pelvis
	has_target_pelvis = true
	gaze_yaw = planner.gaze_yaw
	lift = planner.lift
	_hang_latched = planner.hang_latched
