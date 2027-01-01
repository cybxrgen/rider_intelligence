extends "res://Simulation/Rider/rider_pose_manifold.gd"
## GIRC pose generator: RiderDynamicState + RiderTaskSet + driver intent -> joint targets.
## Reads no simulation object after capture(), writes none, and publishes nothing (RiderPoseSource does that).
## Extends the legacy manifold ONLY to reuse its anatomical two-bone IK; the legacy control law is not used.
##
## Anatomy of the mapping (chassis frame: +X right, +Y up, +Z rearwards):
##   lateral COM x  -> pelvis shift + torso roll about the lumbar, scaled by gains CALIBRATED from the segment masses
##   fore/aft COM z -> pelvis shift + torso pitch, calibrated the same way
##   brace          -> small trunk extension, knees towards the tank, elbows out
##   tuck / crouch  -> trunk flexion, pelvis back, knees in
##   stand          -> diagnostic only, never executed
##   intent.steering-> a small bounded torso yaw cue
## Arms reach the grips where the measured steering angle puts them. There is NO drive, damping or lean term on the
## bar, so this generator has no steering authority and does not balance the motorcycle.
## All amplitudes and gates are DESIGN VALUES, not validated quantities.

const G: float = 9.81
## Parameter vector: lateral x, rearward z (m), brace, leg brace, tuck, crouch, intent cue (-1..1), lateral authority.
enum P { X, Z, BRACE, LEG, TUCK, CROUCH, CUE }
const COUNT: int = 7

## Snapshot older than this (s) is stale.
const MAX_AGE: float = 0.05
## Lateral authority: zero below LAT_SPEED_0, full above LAT_SPEED_1 (m/s). Below it the current "inside" target is
## not justified (no low-speed counterbalance exists), so the lateral pose is neutral. No sign reversal anywhere.
const LAT_SPEED_0: float = 10.0
const LAT_SPEED_1: float = 12.0
const LAT_MAX: float = 0.06
const Z_MAX: float = 0.08
## Torso angle that accompanies a COM target (rad per metre). The torso COM of the tucked build pose is only about
## 5 cm above the lumbar, so torso angle barely moves the rider COM (~0.03 m/rad): it is posture, and the pelvis
## supplies the rest of the target through its calibrated gain.
const ROLL_PER_M: float = 1.5
const PITCH_PER_M: float = 1.5
const MAX_PELVIS_X: float = 0.08
const MAX_PELVIS_Z: float = 0.06
const MAX_ROLL: float = 0.18
const MAX_PITCH: float = 0.14
const BRACE_EXTENSION: float = 0.03
const TUCK_FLEXION: float = 0.22
const TUCK_PELVIS_BACK: float = 0.03
const CROUCH_FLEXION: float = 0.07
const KNEE_SQUEEZE: float = 0.04
const ELBOW_FLARE: float = 0.03
const CUE_YAW: float = 0.04
const HEAD_MAX: float = 0.6
## Critically damped second order limiter: natural frequency (rad/s), then max rate and acceleration per parameter.
const OMEGA: float = 9.0
const RATE: Array = [0.25, 0.25, 3.0, 3.0, 1.0, 1.5, 2.0]
const ACCEL: Array = [1.5, 1.5, 20.0, 20.0, 5.0, 8.0, 10.0]
## A released / regained limb blends between neutral and IK over this long (s).
## Trajectory of the longitudinal parameters (Z, BRACE, LEG) while `longitudinal_response` is set (longitudinal modes).
## With OMEGA 9 the target took 0.43 s to reach 90 %, three times a default brake application.
const LONG_OMEGA: float = 18.0
const LONG_RATE: Array = [0.4, 6.0, 6.0]
const LONG_ACCEL: Array = [5.0, 60.0, 60.0]
var longitudinal_response: bool = false
var long_omega: float = LONG_OMEGA
var long_rate: Array = LONG_RATE.duplicate()
var long_accel: Array = LONG_ACCEL.duplicate()
const LIMB_BLEND_TIME: float = 0.5

const ARM_JOINTS: Array = ["shoulder_r", "elbow_r", "wrist_r", "shoulder_l", "elbow_l", "wrist_l"]
var _last_pose: Array = []
var goal: PackedFloat64Array = PackedFloat64Array()
var value: PackedFloat64Array = PackedFloat64Array()
var rate: PackedFloat64Array = PackedFloat64Array()
## Diagnostics of the last compute().
var status: String = "not computed"
var lateral_authority: float = 0.0
## Shift of the mass-weighted COM of the TARGET pose from the neutral one (chassis frame).
var planned_com_shift: Vector3 = Vector3.ZERO
var standing_readiness: float = NAN

var _axis: Vector3
var _pivot: Vector3
var _steering: float = 0.0
var _built_steering: float = 0.0
var _masses: Dictionary = {}
var _neutral_com: Vector3
## COM metres per metre of pelvis shift (x, z) and per radian of torso roll / pitch.
var _k_px: float = 1.0
var _k_pz: float = 1.0
var _k_roll: float = 1.0
var _k_pitch: float = 1.0
var _blend: Array = [1.0, 1.0, 1.0, 1.0]
var _joint_refs: Dictionary = {}
var _rest: Dictionary = {}
var _grip_local: Array = []
var _bar_q0: Quaternion


func _init() -> void:
	goal.resize(COUNT)
	value.resize(COUNT)
	rate.resize(COUNT)


## Call right after the rider is built (the neutral reference is the built pose).
func setup(assembly) -> void:
	capture(assembly)
	var bike = assembly.motorcycle
	var inv: Quaternion = bike.chassis.orientation.inverse()
	_axis = (inv * bike.steering_joint.world_axis_a()).normalized()
	_pivot = inv * (bike.steering_joint.world_anchor_a() - bike.chassis.position)
	_built_steering = bike.steering_joint.angle()
	_steering = _built_steering
	_bar_q0 = inv * bike.steering.orientation
	for i in [0, 1]:
		_grip_local.append(inv * (limbs[i].grip.world_anchor_a() - bike.chassis.position))
	_joint_refs = assembly.joints
	for name in assembly.controller.actuators:
		var actuator = assembly.controller.actuators[name]
		if not actuator.is_hinge():
			_rest[name] = actuator.rest_rotation()
	for name in assembly.bodies:
		_masses[name] = assembly.bodies[name].mass
	# Calibrate the COM gains on this rider by evaluating small target poses.
	var zero := [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
	_neutral_com = _pose(0.0, 0.0, 0.0, 0.0, zero)
	_k_px = (_pose(0.03, 0.0, 0.0, 0.0, zero).x - _neutral_com.x) / 0.03
	_k_pz = (_pose(0.0, 0.03, 0.0, 0.0, zero).z - _neutral_com.z) / 0.03
	_k_roll = (_pose(0.0, 0.0, 0.08, 0.0, zero).x - _neutral_com.x) / 0.08
	_k_pitch = (_pose(0.0, 0.0, 0.0, 0.08, zero).z - _neutral_com.z) / 0.08
	reset()


## Forgets the trajectory history: parameters at neutral.
func reset() -> void:
	value.fill(0.0)
	rate.fill(0.0)
	goal.fill(0.0)
	_blend = [1.0, 1.0, 1.0, 1.0]
	_steering = _built_steering
	_pose(0.0, 0.0, 0.0, 0.0, value)
	status = "reset"


func com_gains() -> Dictionary:
	return {"pelvis_x": _k_px, "pelvis_z": _k_pz, "roll": _k_roll, "pitch": _k_pitch}


## `state` / `tasks` must be one snapshot; `now` the current simulation time; `intent` {"steering": -1..1} or {}.
## Fills target.joints. Deterministic in (state, tasks, now, intent, dt) and the trajectory history.
func compute(state, tasks, now: float, intent: Dictionary, dt: float) -> void:
	_set_goals(state, tasks, now, intent)
	for k in COUNT:
		var fast: int = k - P.Z if longitudinal_response and k >= P.Z and k <= P.LEG else -1
		var omega: float = long_omega if fast >= 0 else OMEGA
		var accel_limit: float = long_accel[fast] if fast >= 0 else ACCEL[k]
		var rate_limit: float = long_rate[fast] if fast >= 0 else RATE[k]
		var accel: float = clampf(omega * omega * (goal[k] - value[k]) - 2.0 * omega * rate[k], -accel_limit, accel_limit)
		rate[k] = clampf(rate[k] + accel * dt, -rate_limit, rate_limit)
		value[k] += rate[k] * dt
	if state != null:
		if state.is_valid("steering_angle"):
			_steering = state.steering_angle
		var held := ["grip_held_right", "grip_held_left", "peg_held_right", "peg_held_left"]
		for i in 4:
			# Unknown support is not available support.
			var attached: bool = state.is_valid(held[i]) and bool(state.get(held[i]))
			_blend[i] = move_toward(_blend[i], 1.0 if attached else 0.0, dt / LIMB_BLEND_TIME)
	var x: float = value[P.X]
	var z: float = value[P.Z]
	var roll: float = clampf(ROLL_PER_M * x, -MAX_ROLL, MAX_ROLL)
	var pitch: float = clampf(PITCH_PER_M * z, -MAX_PITCH, MAX_PITCH)
	var pelvis_dx: float = clampf((x - _k_roll * roll) / _k_px, -MAX_PELVIS_X, MAX_PELVIS_X)
	var pelvis_dz: float = clampf((z - _k_pitch * pitch) / _k_pz, -MAX_PELVIS_Z, MAX_PELVIS_Z)
	var head_level: Quaternion = Quaternion.IDENTITY
	if state != null and state.is_valid("orientation"):
		var forward: Vector3 = state.orientation * Vector3.FORWARD
		var level: Quaternion = Quaternion(Vector3.UP, atan2(-forward.x, -forward.z))
		head_level = state.orientation.inverse() * level
		var angle: float = head_level.get_angle()
		if angle > PI:
			angle = TAU - angle
		if angle > HEAD_MAX:
			head_level = Quaternion.IDENTITY.slerp(head_level, HEAD_MAX / angle)
	_last_pose = [pelvis_dx, pelvis_dz, roll, pitch, value, head_level]
	planned_com_shift = _pose(pelvis_dx, pelvis_dz, roll, pitch, value, head_level) - _neutral_com


## Geometry query for the steering-effort arm mapping: the arm joint targets of the LAST composed posture with the
## grips rotated by `bar_offset` (rad, + left) about the steering axis from where they are. Changes nothing here.
func arm_solution(bar_offset: float) -> Dictionary:
	if _last_pose.is_empty():
		return {}
	var keep = target
	var steering: float = _steering
	target = keep.get_script().new()
	_steering = steering + bar_offset
	_pose(_last_pose[0], _last_pose[1], _last_pose[2], _last_pose[3], _last_pose[4], _last_pose[5])
	var out: Dictionary = {}
	for name in ARM_JOINTS:
		out[name] = target.joints[name]
	target = keep
	_steering = steering
	return out


func _set_goals(state, tasks, now: float, intent: Dictionary) -> void:
	goal.fill(0.0)
	lateral_authority = 0.0
	standing_readiness = NAN
	if state == null or tasks == null:
		status = "fallback: no snapshot"
		return
	if tasks.timestamp != state.time:
		status = "fallback: state and tasks from different samples"
		return
	if not is_finite(state.time) or now - state.time > MAX_AGE or state.time - now > 1.0e-9:
		status = "fallback: stale snapshot"
		return
	if not tasks.state_validity:
		status = "fallback: task state invalid"
		return
	status = "tracking"
	standing_readiness = tasks.event_readiness.get("standing_readiness", NAN)
	var speed: float = state.forward_speed if state.is_valid("forward_speed") else 0.0
	var rolling: float = smoothstep(0.5, 2.0, speed)
	var com: Vector3 = tasks.balance.get("desired_com_displacement", Vector3(NAN, NAN, NAN))
	if is_finite(com.x) and tasks.balance.get("valid", false) and state.is_valid("roll"):
		var supported: bool = state.peg_held_left and state.peg_held_right \
			and state.front_contact and state.rear_contact
		if supported:
			lateral_authority = smoothstep(LAT_SPEED_0, LAT_SPEED_1, speed) \
				* smoothstep(0.5, 0.9, float(tasks.balance.confidence)) * (1.0 - smoothstep(0.6, 0.8, absf(state.roll)))
		goal[P.X] = clampf(com.x, -LAT_MAX, LAT_MAX) * lateral_authority
	# The longitudinal composition gates its own contributions (braking by speed, drive by drivetrain capability).
	var gate: float = 1.0 if tasks.balance.get("longitudinal_gated", false) else rolling
	if is_finite(com.z):
		goal[P.Z] = clampf(com.z, -Z_MAX, Z_MAX) * gate
	goal[P.BRACE] = _unit(tasks.bracing.get("trunk_demand", NAN)) * gate
	goal[P.LEG] = _unit(tasks.bracing.get("leg_support_demand", NAN)) * gate
	goal[P.TUCK] = _unit(tasks.posture.get("tuck", NAN))
	goal[P.CROUCH] = _unit(tasks.posture.get("crouch", NAN)) * rolling
	var steer = intent.get("steering", null)
	if steer != null and is_finite(steer):
		goal[P.CUE] = clampf(steer, -1.0, 1.0) * smoothstep(LAT_SPEED_0, LAT_SPEED_1, speed)


static func _unit(v) -> float:
	return clampf(v, 0.0, 1.0) if v != null and is_finite(v) else 0.0


## Builds target.joints for the given offsets and returns the mass-weighted COM of the target pose (chassis frame).
func _pose(pelvis_dx: float, pelvis_dz: float, roll: float, pitch: float, p, head_level: Quaternion = Quaternion.IDENTITY) -> Vector3:
	var pelvis_q: Quaternion = _pelvis.basis.get_rotation_quaternion()
	var pelvis := Transform3D(Basis(pelvis_q), _pelvis.origin + Vector3(pelvis_dx, 0.0, pelvis_dz + TUCK_PELVIS_BACK * p[4]))
	target.pelvis = pelvis
	var lumbar: Vector3 = pelvis * _joint_refs["lumbar"].local_anchor_a
	var flex: float = pitch + BRACE_EXTENSION * p[2] - TUCK_FLEXION * p[4] - CROUCH_FLEXION * p[5]
	var torso_q: Quaternion = Quaternion(Vector3.UP, CUE_YAW * p[6]) * Quaternion(Vector3.BACK, -roll) \
		* Quaternion(Vector3.RIGHT, flex) * _torso.basis.get_rotation_quaternion()
	var torso := Transform3D(Basis(torso_q), lumbar - torso_q * _joint_refs["lumbar"].local_anchor_b)
	_set_ball("lumbar", pelvis_q, torso_q)
	var head_q: Quaternion = head_level * _head_q
	_set_ball("neck", torso_q, head_q)
	var moment: Vector3 = _masses["pelvis"] * pelvis.origin + _masses["torso"] * torso.origin
	var neck = _joint_refs["neck"]
	moment += _masses["head"] * (torso * neck.local_anchor_a - head_q * neck.local_anchor_b)

	var squeeze: float = KNEE_SQUEEZE * maxf(p[3], p[4])
	var turn: Quaternion = Quaternion(_axis, _steering - _built_steering)
	target.max_reach_error = 0.0
	for i in 4:
		var limb: Dictionary = limbs[i]
		var arm: bool = i < 2
		var parent: Transform3D = torso if arm else pelvis
		var root: Vector3 = parent * limb.root.local_anchor_a
		var end_q: Quaternion
		var goal_point: Vector3
		var pole: Vector3 = limb.pole
		if arm:
			var grip_point: Vector3 = _pivot + turn * (_grip_local[i] - _pivot)
			end_q = turn * _bar_q0 * limb.hand_on_bar
			goal_point = grip_point - end_q * (limb.grip.local_anchor_b - limb.end.local_anchor_b)
			pole += Vector3(limb.sign * ELBOW_FLARE * p[2], 0.0, 0.0)
		else:
			end_q = limb.foot_q
			goal_point = limb.ankle
			pole += Vector3(-limb.sign * squeeze, 0.0, 0.0)
		_solve_two_bone(limb, root, goal_point, pole)
		var parent_q: Quaternion = parent.basis.get_rotation_quaternion()
		_set_ball(limb.root_name, parent_q, _upper_q)
		target.joints[limb.mid_name] = _bend_angle * _blend[i]
		_set_ball(limb.end_name, _lower_q, end_q)
		if _blend[i] < 1.0:
			var w: float = smoothstep(0.0, 1.0, _blend[i])
			for name in [limb.root_name, limb.end_name]:
				target.joints[name] = Quaternion.IDENTITY.slerp(target.joints[name], w)
		target.reach_error[i] = _reach_error
		target.released[i] = _blend[i] <= 0.0
		if _blend[i] >= 1.0:
			target.max_reach_error = maxf(target.max_reach_error, _reach_error)
		# Segment COMs taken at mid-segment.
		var side: String = "_r" if limb.sign > 0.0 else "_l"
		var names: Array = ["upper_arm", "forearm", "hand"] if arm else ["thigh", "shank", "foot"]
		var mid_point: Vector3 = root + _upper_q_direction(root, goal_point, pole, limb) * limb.l1
		var end_point: Vector3 = root + (goal_point - root).limit_length(limb.l1 + limb.l2)
		moment += _masses[names[0] + side] * (root + mid_point) * 0.5
		moment += _masses[names[1] + side] * (mid_point + end_point) * 0.5
		moment += _masses[names[2] + side] * end_point
	var total: float = 0.0
	for name in _masses:
		total += _masses[name]
	return moment / total


## Direction from the limb root to its middle joint (same construction as _solve_two_bone).
func _upper_q_direction(root: Vector3, goal_point: Vector3, pole: Vector3, limb: Dictionary) -> Vector3:
	var l1: float = limb.l1
	var l2: float = limb.l2
	var reach: Vector3 = goal_point - root
	var dist: float = clampf(reach.length(), absf(l1 - l2) + 0.01, l1 + l2 - 0.005)
	var dir: Vector3 = reach.normalized()
	var along: float = (l1 * l1 - l2 * l2 + dist * dist) / (2.0 * dist)
	var bend: Vector3 = (pole - dir * dir.dot(pole)).normalized()
	return (dir * along + bend * sqrt(maxf(l1 * l1 - along * along, 0.0))).normalized()


func _set_ball(name: String, parent_q: Quaternion, child_q: Quaternion) -> void:
	target.joints[name] = (parent_q.inverse() * child_q * _rest[name].inverse()).normalized()
