extends Node3D
## Toggleable debug view of the rider's TARGET pose next to the physical one. PRESENTATION ONLY: reads bodies and actuator targets, writes nothing.
##
## Target (yellow): forward kinematics of the joint targets the actuators hold now (slew and joint limits included). The pelvis has no actuator, so
## the chain is rooted at the steering pose generator's intended pelvis, or at the measured pelvis when there is no generator. Hands and feet are
## therefore where the targets put them: a gap to the bar or peg is a real property of the targets (e.g. during a slew).
## Physical (white): the same segments taken from the rider's bodies. Both are built in the chassis frame and placed on the published chassis pose.

const SimBodyState = preload("res://Simulation/Core/sim_body_state.gd")

const TARGET_COLOR: Color = Color(1.0, 0.85, 0.1)
const PHYSICAL_COLOR: Color = Color(1.0, 1.0, 1.0, 0.6)
## Parent-before-child. "_r" / "_l" are appended to the sided ones.
const CENTRE: Array = [["lumbar", "pelvis", "torso"], ["neck", "torso", "head"]]
const SIDED: Array = [["shoulder", "torso", "upper_arm"], ["elbow", "upper_arm", "forearm"], ["wrist", "forearm", "hand"],
	["hip", "pelvis", "thigh"], ["knee", "thigh", "shank"], ["ankle", "shank", "foot"]]

var enabled: bool = false

var _rider = null
## [joint name, parent body name, child body name]
var _chain: Array = []
## joint name -> rotation of the child in the parent frame at construction (hinge zero angle).
var _hinge_rest: Dictionary = {}
var _target_mesh: ImmediateMesh = ImmediateMesh.new()
var _physical_mesh: ImmediateMesh = ImmediateMesh.new()


func _init() -> void:
	visible = false
	for pair in [[_physical_mesh, PHYSICAL_COLOR], [_target_mesh, TARGET_COLOR]]:
		var material: StandardMaterial3D = StandardMaterial3D.new()
		material.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
		material.albedo_color = pair[1]
		material.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
		material.no_depth_test = true
		var instance: MeshInstance3D = MeshInstance3D.new()
		instance.mesh = pair[0]
		instance.material_override = material
		instance.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
		add_child(instance)


func toggle() -> bool:
	set_enabled(not enabled)
	return enabled


func set_enabled(value: bool) -> void:
	enabled = value
	visible = value


## Call right after the rider was built (the hinge zero angles are read from the construction pose). Null clears the view.
func setup(rider) -> void:
	_rider = rider if rider != null and rider.controller != null else null
	_chain.clear()
	_hinge_rest.clear()
	_target_mesh.clear_surfaces()
	_physical_mesh.clear_surfaces()
	if _rider == null:
		return
	_chain.append_array(CENTRE)
	for side in ["_r", "_l"]:
		for entry in SIDED:
			var parent: String = entry[1] if entry[1] in ["torso", "pelvis"] else entry[1] + side
			_chain.append([entry[0] + side, parent, entry[2] + side])
	for entry in _chain:
		if _rider.controller.actuators[entry[0]].is_hinge():
			_hinge_rest[entry[0]] = _rider.bodies[entry[1]].orientation.inverse() * _rider.bodies[entry[2]].orientation


## Chassis-frame transform of every segment in the target pose: body name -> Transform3D. Empty without a rider.
func target_transforms() -> Dictionary:
	var result: Dictionary = {}
	if _rider == null or _rider.controller == null:
		return result
	var chassis = _rider.motorcycle.chassis
	var pose = _rider.steering_pose
	if pose != null and pose.has_target_pelvis:
		result["pelvis"] = pose.target_pelvis
	else:
		var inv: Quaternion = chassis.orientation.inverse()
		var pelvis = _rider.bodies["pelvis"]
		result["pelvis"] = Transform3D(Basis(inv * pelvis.orientation), inv * (pelvis.position - chassis.position))
	for entry in _chain:
		var actuator = _rider.controller.actuators[entry[0]]
		var joint = _rider.joints[entry[0]]
		var parent: Transform3D = result[entry[1]]
		var parent_q: Quaternion = parent.basis.get_rotation_quaternion()
		var child_q: Quaternion
		if actuator.is_hinge():
			child_q = parent_q * Quaternion(joint.local_axis_a, actuator.target_angle) * _hinge_rest[entry[0]]
		else:
			child_q = parent_q * actuator.target_orientation * actuator.rest_rotation()
		child_q = child_q.normalized()
		result[entry[2]] = Transform3D(Basis(child_q), parent * joint.local_anchor_a - child_q * joint.local_anchor_b)
	return result


func update_view(alpha: float) -> void:
	if not enabled or _rider == null or _rider.controller == null:
		_target_mesh.clear_surfaces()
		_physical_mesh.clear_surfaces()
		return
	var chassis = _rider.motorcycle.chassis
	var chassis_t: Transform3D = SimBodyState.interpolate_transform(chassis.previous_state, chassis.published_state, alpha)
	transform = chassis_t
	var physical: Dictionary = {}
	var to_chassis: Transform3D = chassis_t.affine_inverse()
	for body_name in _rider.bodies:
		var body = _rider.bodies[body_name]
		physical[body_name] = to_chassis * SimBodyState.interpolate_transform(body.previous_state, body.published_state, alpha)
	_draw(_physical_mesh, physical)
	_draw(_target_mesh, target_transforms())


## One line from each segment's parent-side joint to each of its child joints; end segments continue through the body centre.
func _draw(mesh: ImmediateMesh, pose: Dictionary) -> void:
	mesh.clear_surfaces()
	mesh.surface_begin(Mesh.PRIMITIVE_LINES)
	var joints: Dictionary = _rider.joints
	for entry in _chain:
		var joint = joints[entry[0]]
		var here: Vector3 = pose[entry[1]] * joint.local_anchor_a
		var has_children: bool = false
		for next in _chain:
			if next[1] == entry[2]:
				has_children = true
				mesh.surface_add_vertex(here)
				mesh.surface_add_vertex(pose[entry[2]] * joints[next[0]].local_anchor_a)
		if not has_children:
			mesh.surface_add_vertex(here)
			mesh.surface_add_vertex(pose[entry[2]].origin * 2.0 - pose[entry[2]] * joint.local_anchor_b)
	# Pelvis: from the lumbar joint to both hips.
	for side in ["_r", "_l"]:
		mesh.surface_add_vertex(pose["pelvis"] * joints["lumbar"].local_anchor_a)
		mesh.surface_add_vertex(pose["pelvis"] * joints["hip" + side].local_anchor_a)
	mesh.surface_end()
