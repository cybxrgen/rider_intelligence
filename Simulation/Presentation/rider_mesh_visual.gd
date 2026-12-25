extends Node3D
## Skinned rider model posed from the physical rider. Visual only: reads interpolated published states and joint anchors, writes no physics.
## No IK solver: the physics already places the hands, feet, elbows and knees (hinge limits included); each bone follows it.
## The skeleton is flattened (every bone a root) so a bone can be stretched along its own axis to the physical segment length.

const SimBodyState = preload("res://Simulation/Core/sim_body_state.gd")
const MODEL_PATH: String = "res://Assets/Models/Rider/rider.glb"
const SIDES: Array = [["r", "Right", 1.0], ["l", "Left", -1.0]]
const FINGER_CURL: float = 0.75  # rad per finger joint around the grip (thumb: half)

var rider = null
var skeleton: Skeleton3D = null
var offset: Vector3 = Vector3.ZERO  # presentation offset (side-by-side comparison)
var _relative: Transform3D  # skeleton space -> this node's space
var _hand_up: Dictionary = {}  # side -> back-of-hand direction in the hand body's frame, taken at setup
var _rest: Dictionary = {}  # bone name -> rest Transform3D in rider space
var _pose: Dictionary = {}  # bone name -> Transform3D set this frame (unstretched)
var _tf: Dictionary = {}    # body name -> interpolated Transform3D


## false when the model or its expected bones are missing (the caller keeps the primitive rider).
func setup(p_rider) -> bool:
	rider = p_rider
	for side in SIDES:
		_hand_up[side[0]] = rider.bodies["hand_" + side[0]].orientation.inverse() * Vector3.UP
	var scene: PackedScene = load(MODEL_PATH) if ResourceLoader.exists(MODEL_PATH) else null
	if scene == null:
		return false
	var model: Node3D = scene.instantiate()
	add_child(model)
	var found: Array = model.find_children("*", "Skeleton3D", true, false)
	if found.is_empty():
		return false
	skeleton = found[0]
	var relative: Transform3D = Transform3D.IDENTITY
	var node: Node3D = skeleton
	while node != self:
		relative = node.transform * relative
		node = node.get_parent()
	var turn: Transform3D = Transform3D(Basis(Vector3.UP, PI), Vector3.ZERO)  # glTF front is +Z, the rider's is -Z
	_relative = relative
	for i in skeleton.get_bone_count():
		_rest[skeleton.get_bone_name(i)] = turn * relative * skeleton.get_bone_global_rest(i)  # rest pose faces the rider's -Z
	for bone in ["Hips", "Spine", "Neck", "Head", "RightArm", "LeftForeArm", "RightHand", "LeftUpLeg", "RightFoot"]:
		if not _rest.has(bone):
			push_error("rider_mesh_visual: the model has no bone '%s'" % bone)
			skeleton = null
			return false
	for i in skeleton.get_bone_count():
		skeleton.set_bone_parent(i, -1)
	return true


func update_view(alpha: float) -> void:
	if skeleton == null or not visible or rider == null or rider.bodies.is_empty():
		return
	position = offset
	for body_name in rider.bodies:
		var body = rider.bodies[body_name]
		_tf[body_name] = SimBodyState.interpolate_transform(body.previous_state, body.published_state, alpha)
	_pose.clear()
	var pelvis: Basis = _tf["pelvis"].basis
	var torso: Basis = _tf["torso"].basis
	var head: Basis = _tf["head"].basis
	var hip_mid: Vector3 = (_joint("hip_r") + _joint("hip_l")) * 0.5
	var rest_hip_mid: Vector3 = (_o("RightUpLeg") + _o("LeftUpLeg")) * 0.5
	_put("Hips", hip_mid + pelvis * (_o("Hips") - rest_hip_mid), pelvis)
	var lumbar: Vector3 = _joint("lumbar")
	var neck: Vector3 = _joint("neck")
	var rest_length: float = _o("Spine").distance_to(_o("Neck"))
	var stretch: float = lumbar.distance_to(neck) / rest_length
	var spine: Array = ["Spine", "Spine1", "Spine2"]
	for i in spine.size():
		var f: float = _o("Spine").distance_to(_o(spine[i])) / rest_length
		var q: Quaternion = pelvis.get_rotation_quaternion().slerp(torso.get_rotation_quaternion(), (i + 1) / 3.0)
		_put(spine[i], lumbar.lerp(neck, f), Basis(q), stretch)
	var neck_basis: Basis = Basis(torso.get_rotation_quaternion().slerp(head.get_rotation_quaternion(), 0.5))
	_put("Neck", neck, neck_basis)
	_put("Head", neck + neck_basis * (_o("Head") - _o("Neck")), head)
	for side in SIDES:
		_arm(side[0], side[1], side[2], torso)
		_leg(side[0], side[1], pelvis)
	for i in skeleton.get_bone_count():  # eyes, end bones: follow the nearest posed ancestor
		var bone: String = skeleton.get_bone_name(i)
		if not _pose.has(bone):
			_follow(bone, _ancestor(bone))


func _arm(s: String, prefix: String, sign_x: float, torso: Basis) -> void:
	var shoulder: Vector3 = _joint("shoulder_" + s)
	var elbow: Vector3 = _joint("elbow_" + s)
	var wrist: Vector3 = _joint("wrist_" + s)
	var clavicle: Vector3 = _pose["Spine2"] * (_rest["Spine2"].affine_inverse() * _o(prefix + "Shoulder"))
	_aim(prefix + "Shoulder", prefix + "Arm", clavicle, shoulder, Vector3.BACK, torso * Vector3.BACK)
	var pole: Vector3 = elbow - (shoulder + wrist) * 0.5 + torso * Vector3.BACK * 0.02
	_aim(prefix + "Arm", prefix + "ForeArm", shoulder, elbow, Vector3.BACK, pole)
	_aim(prefix + "ForeArm", prefix + "Hand", elbow, wrist, Vector3.BACK, pole)
	# Hand: fingers along the hand body's -Y (distal), back of the hand upwards.
	var hand: String = prefix + "Hand"
	var rest_fingers: Vector3 = (_o(hand + "Middle1") - _o(hand)).normalized()
	var rest_back: Vector3 = (_o(hand + "Index1") - _o(hand)).cross(_o(hand + "Pinky1") - _o(hand)).normalized()
	if rest_back.x * sign_x < 0.0:  # in the rest pose the back of the hand faces outwards
		rest_back = -rest_back
	var fingers: Vector3 = -(_tf["hand_" + s].basis.y)
	var turn: Basis = _frame(fingers, _tf["hand_" + s].basis * _hand_up[s]) * _frame(rest_fingers, rest_back).transposed()
	_put(hand, wrist, turn)
	var curl_axis: Vector3 = (turn * rest_fingers).cross(turn * -rest_back).normalized()
	for finger in ["Thumb", "Index", "Middle", "Ring", "Pinky"]:
		var parent: String = hand
		for k in range(1, 5):
			var bone: String = "%sHand%s%d" % [prefix, finger, k]
			if not _rest.has(bone):
				break
			_follow(bone, parent)
			var angle: float = FINGER_CURL * (0.5 if finger == "Thumb" else 1.0)
			if k < 4:
				_pose[bone] = Transform3D(Basis(curl_axis, angle) * _pose[bone].basis, _pose[bone].origin)
				_write(bone, _pose[bone])
			parent = bone


func _leg(s: String, prefix: String, pelvis: Basis) -> void:
	var hip: Vector3 = _joint("hip_" + s)
	var knee: Vector3 = _joint("knee_" + s)
	var foot: Basis = _tf["foot_" + s].basis
	# The boot's ankle is higher above its sole than the physical ankle above the peg: lift it so the sole rests on the peg.
	var lift: float = maxf(0.0, _o(prefix + "Foot").y - 0.07)
	var ankle: Vector3 = _joint("ankle_" + s) + foot.y * lift
	var pole: Vector3 = knee - (hip + ankle) * 0.5 + pelvis * Vector3.FORWARD * 0.02
	_aim(prefix + "UpLeg", prefix + "Leg", hip, knee, Vector3.FORWARD, pole)
	_aim(prefix + "Leg", prefix + "Foot", knee, ankle, Vector3.FORWARD, pole)
	_put(prefix + "Foot", ankle, foot)
	_follow(prefix + "ToeBase", prefix + "Foot")


## Puts `bone` at `from`, pointing at `to`, its bend plane following `pole`, stretched to the distance.
func _aim(bone: String, child: String, from: Vector3, to: Vector3, rest_pole: Vector3, pole: Vector3) -> void:
	var rest_dir: Vector3 = _o(child) - _o(bone)
	var dir: Vector3 = to - from
	var turn: Basis = _frame(dir, pole) * _frame(rest_dir, rest_pole).transposed()
	_put(bone, from, turn, dir.length() / rest_dir.length())


static func _frame(dir: Vector3, pole: Vector3) -> Basis:
	var y: Vector3 = dir.normalized()
	var z: Vector3 = pole - y * pole.dot(y)
	if z.length_squared() < 1.0e-8:
		z = y.cross(Vector3.RIGHT)
	z = z.normalized()
	return Basis(y.cross(z), y, z)


## `turn` rotates the rest pose into the world; `stretch` scales the bone's own +Y (its axis).
func _put(bone: String, origin: Vector3, turn: Basis, stretch: float = 1.0) -> void:
	_pose[bone] = Transform3D(turn * _rest[bone].basis, origin)
	_write(bone, Transform3D(_pose[bone].basis * Basis.from_scale(Vector3(1.0, stretch, 1.0)), origin))


func _follow(bone: String, parent: String) -> void:
	if parent == "" or not _pose.has(parent):
		return
	_pose[bone] = _pose[parent] * (_rest[parent].affine_inverse() * _rest[bone])
	_write(bone, _pose[bone])


func _ancestor(bone: String) -> String:
	for side in ["Left", "Right"]:
		if bone == side + "Eye":
			return "Head"
		if bone == side + "Toe_End":
			return side + "ToeBase"
	return "Head" if bone == "HeadTop_End" else ""


func _write(bone: String, world_pose: Transform3D) -> void:
	skeleton.set_bone_pose(skeleton.find_bone(bone), _relative.affine_inverse() * world_pose)


func _o(bone: String) -> Vector3:
	return _rest[bone].origin


func _joint(joint_name: String) -> Vector3:
	var joint = rider.joints[joint_name]
	var body_name: String = ""
	for key in rider.bodies:
		if rider.bodies[key] == joint.body_b:
			body_name = key
	return _tf[body_name] * joint.local_anchor_b
