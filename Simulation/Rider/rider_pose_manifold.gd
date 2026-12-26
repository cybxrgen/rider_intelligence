extends RefCounted
## Turns the planner's tasks into whole-body joint references (a RiderPoseTarget): pelvis, trunk, head, and two-bone IK for the
## legs (to the pegs) and arms (to the bars). Holds the anatomy captured at build. Reads the simulation, never writes to it.
## `tune` is the RiderSteeringPose that owns the parameters.
## Order within a step: pelvis_reference(), then solve().

const PoseTarget = preload("res://Simulation/Rider/rider_pose_target.gd")

var target: PoseTarget = PoseTarget.new()
var wheelbase: float = 1.4
var cos_rake: float = 0.9
## Right arm, left arm, right leg, left leg. Target keys 0..3 follow this order.
var limbs: Array = []

var _torso: Transform3D
var _pelvis: Transform3D
var _head_q: Quaternion
## Pelvis orientation of the last pelvis_reference().
var _pelvis_q: Quaternion
## Results of _solve_two_bone (members, so a step creates no container).
var _upper_q: Quaternion
var _lower_q: Quaternion
var _bend_angle: float = 0.0
var _reach_error: float = 0.0


## Captures the neutral pose. Call right after the rider was built.
func capture(assembly) -> void:
	var bike = assembly.motorcycle
	var inv: Quaternion = bike.chassis.orientation.inverse()
	var torso = assembly.bodies["torso"]
	_torso = Transform3D(Basis(inv * torso.orientation), inv * (torso.position - bike.chassis.position))
	var pelvis = assembly.bodies["pelvis"]
	_pelvis = Transform3D(Basis(inv * pelvis.orientation), inv * (pelvis.position - bike.chassis.position))
	_head_q = inv * assembly.bodies["head"].orientation
	var separation: Vector3 = inv * (bike.front_wheel.position - bike.rear_wheel.position)
	wheelbase = absf(separation.z)
	cos_rake = absf((inv * bike.steering_joint.world_axis_a()).y)
	for side in ["_r", "_l"]:
		limbs.append(_capture_arm(assembly, side))
	for side in ["_r", "_l"]:
		limbs.append(_capture_leg(assembly, side))
	target.joints["lumbar"] = Quaternion.IDENTITY
	target.joints["neck"] = Quaternion.IDENTITY
	for i in limbs.size():
		target.released[i] = false
		target.reach_error[i] = 0.0
		target.joints[limbs[i].root_name] = Quaternion.IDENTITY
		target.joints[limbs[i].mid_name] = 0.0
		target.joints[limbs[i].end_name] = Quaternion.IDENTITY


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


## Intended pelvis for the planner's posture tasks, before any lift.
func pelvis_reference(plan, tune) -> Transform3D:
	var pelvis_q: Quaternion = Quaternion(Vector3.BACK, tune.turn_pelvis_roll * (plan.hang - plan.counter)) * Quaternion(Vector3.UP, tune.turn_pelvis_yaw * plan.hang) \
		* Quaternion(Vector3.RIGHT, tune.brake_pelvis_pitch * plan.bracing) * _pelvis.basis.get_rotation_quaternion()
	_pelvis_q = pelvis_q
	return Transform3D(Basis(pelvis_q),
		_pelvis.origin + Vector3(tune.counter_pelvis_shift * plan.counter - tune.turn_pelvis_shift * plan.hang, 0.0,
			tune.brake_pelvis_back * plan.braking * plan.bracing + tune.tuck_pelvis_back * plan.tuck))


## Fills `target` from the pelvis of pelvis_reference(); `miss` is its sideways distance from the real pelvis.
func solve(controller, s, plan, tune, pelvis: Transform3D, miss: float) -> void:
	var inv: Quaternion = s.world_to_chassis
	var pelvis_q: Quaternion = _pelvis_q
	pelvis.origin.y += tune.lift_height * plan.lift
	# The sideways overshoot is an effort for the legs, not part of the pose: the target shown (and tracked) leaves it out.
	target.pelvis = pelvis
	pelvis.origin.x += clampf(tune.lift_push * miss, -tune.lift_max_push, tune.lift_max_push) * plan.lift

	var joints: Dictionary = controller.assembly.joints
	var lumbar: Vector3 = pelvis * joints["lumbar"].local_anchor_a
	var roll: float = tune.body_lean_gain * plan.lean_demand * (2.0 * plan.style - 1.0) * plan.rolling + tune.turn_torso_roll * plan.hang - tune.counter_torso_roll * plan.counter
	var torso_q: Quaternion = Quaternion(Vector3.BACK, roll) \
		* Quaternion(Vector3.RIGHT, plan.trunk_pitch + tune.brake_torso_extension * plan.bracing + plan.arm_reach - tune.accel_torso_flexion * plan.driving) * _torso.basis.get_rotation_quaternion()
	var torso: Transform3D = Transform3D(Basis(torso_q), lumbar - torso_q * joints["lumbar"].local_anchor_b)
	_orient(controller, "lumbar", pelvis_q, torso_q)
	var gaze: Quaternion = Quaternion(Vector3.UP, atan2(-s.forward.x, -s.forward.z) + plan.gaze_yaw)
	# Relative to the torso where it actually is, so trunk tracking error does not tip the head.
	_orient(controller, "neck", s.torso_orientation, inv * gaze * _head_q)

	target.max_reach_error = 0.0
	var squeeze: float = tune.brake_knee_squeeze * plan.bracing + tune.tuck_knee_squeeze * plan.tuck
	for i in [2, 3]:
		_solve_leg(controller, i, pelvis, plan.hang, squeeze, tune)

	var axis: Vector3 = inv * controller.motorcycle.steering_joint.world_axis_a()
	var pivot: Vector3 = inv * (controller.motorcycle.steering_joint.world_anchor_a() - s.chassis_position)
	var turn_bar: Quaternion = Quaternion(axis.normalized(), plan.bar_target - s.steering_angle)
	for i in [0, 1]:
		var arm: Dictionary = limbs[i]
		# Elbows move out when the trunk rises under braking or moves to their side, clear of the tank and the ribs.
		var flare: float = tune.elbow_flare * (plan.bracing + maxf(-plan.hang * arm.sign, 0.0) + maxf(plan.counter * arm.sign, 0.0))
		_solve_arm(controller, s, i, torso, turn_bar, pivot, Vector3(arm.sign * flare, 0.0, 0.0))


## Sends `target` to the pose controller. A released limb returns to neutral once, by transition.
func publish(pose) -> void:
	_publish_joint(pose, "lumbar")
	_publish_joint(pose, "neck")
	for i in limbs.size():
		var limb: Dictionary = limbs[i]
		if not target.released[i]:
			_publish_joint(pose, limb.root_name)
			_publish_joint(pose, limb.mid_name)
			_publish_joint(pose, limb.end_name)
			continue
		if pose.is_continuous(limb.root_name):
			pose.transition_joint(limb.root_name, Quaternion.IDENTITY)
		if pose.is_continuous(limb.mid_name):
			pose.transition_joint(limb.mid_name, 0.0)
		if pose.is_continuous(limb.end_name):
			pose.transition_joint(limb.end_name, Quaternion.IDENTITY)


func _publish_joint(pose, joint_name: String) -> void:
	pose.set_continuous_target(joint_name, target.joints[joint_name])


func _set_released(i: int) -> void:
	target.released[i] = true
	target.reach_error[i] = 0.0


func _record_reach(i: int) -> void:
	target.released[i] = false
	target.reach_error[i] = _reach_error
	target.max_reach_error = maxf(target.max_reach_error, _reach_error)


func _solve_leg(controller, i: int, pelvis: Transform3D, hang: float, squeeze: float, tune) -> void:
	var leg: Dictionary = limbs[i]
	if not leg.grip.gripped:
		_set_released(i)
		return
	var hip: Vector3 = pelvis * leg.root.local_anchor_a
	# Inside knee (the side turned towards) goes out towards the apex; the outside one presses towards the tank.
	var inside: float = maxf(-hang * leg.sign, 0.0)
	var outside: float = maxf(hang * leg.sign, 0.0)
	_solve_two_bone(leg, hip, leg.ankle, leg.pole + Vector3(leg.sign * tune.knee_open * (inside - 0.5 * outside) - leg.sign * squeeze, 0.0, 0.0))
	_record_reach(i)
	_orient(controller, leg.root_name, pelvis.basis.get_rotation_quaternion(), _upper_q)
	target.joints[leg.mid_name] = _bend_angle
	_orient(controller, leg.end_name, _lower_q, leg.foot_q)


func _solve_arm(controller, s, i: int, torso: Transform3D, turn_bar: Quaternion, pivot: Vector3, flare: Vector3) -> void:
	var arm: Dictionary = limbs[i]
	var grip = arm.grip
	if not grip.gripped:
		_set_released(i)
		return
	var inv: Quaternion = s.world_to_chassis
	var grip_point: Vector3 = pivot + turn_bar * (inv * (grip.world_anchor_a() - s.chassis_position) - pivot)
	var hand_q: Quaternion = turn_bar * (inv * controller.motorcycle.steering.orientation) * arm.hand_on_bar
	var wrist_point: Vector3 = grip_point - hand_q * (grip.local_anchor_b - arm.end.local_anchor_b)
	_solve_two_bone(arm, torso * arm.root.local_anchor_a, wrist_point, arm.pole + flare)
	_record_reach(i)
	_orient(controller, arm.root_name, torso.basis.get_rotation_quaternion(), _upper_q)
	target.joints[arm.mid_name] = _bend_angle
	_orient(controller, arm.end_name, _lower_q, hand_q)


## Two-bone IK from `root` to `goal`, bending towards `pole`; writes _upper_q, _lower_q (chassis frame), _bend_angle (joint angle)
## and _reach_error.
func _solve_two_bone(limb: Dictionary, root: Vector3, goal: Vector3, pole: Vector3) -> void:
	var l1: float = limb.l1
	var l2: float = limb.l2
	var reach: Vector3 = goal - root
	var length: float = reach.length()
	_reach_error = maxf(maxf(length - (l1 + l2), absf(l1 - l2) - length), 0.0)
	var dist: float = clampf(length, absf(l1 - l2) + 0.01, l1 + l2 - 0.005)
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
func _orient(controller, joint_name: String, parent_q: Quaternion, child_q: Quaternion) -> void:
	var rest: Quaternion = controller.actuators[joint_name].rest_rotation()
	target.joints[joint_name] = (parent_q.inverse() * child_q * rest.inverse()).normalized()
