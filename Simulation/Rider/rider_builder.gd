extends RefCounted
## Builds the simplified ragdoll rider ON a MotorcycleAssembly (M3 Stage 1): 15 dynamic bodies (pelvis, torso, head, 2 x upper arm, forearm, hand,
## 2 x thigh, shank, foot), 14 joints (ball joints with a cone limit; hinges with limits for the elbows and knees), a force-limited grip of each
## hand on the handlebar, and the rider's sphere contacts. Static functions only; scene-tree independent; Core, Solver and Motorcycle unchanged.
##
## ---- Pose ----
## Everything is placed in the CHASSIS frame (origin = chassis COM, forward -Z, up +Y, right +X) and then moved to the world with the chassis
## pose at build time. The rider sits with the pelvis on the chassis box (the seat height is found so that the lowest pelvis sphere rests
## 1 mm above it), the trunk leaned forward, the feet on the footpegs and the hands on the grips: arms and legs use closed-form two-bone IK so
## the hands start exactly on the grips and the feet exactly on the pegs. Every joint is created from WORLD points (like the motorcycle's
## hinges), so all joints start with zero anchor error and zero swing / flexion.
##
## ---- Collision (simplified, cheap) ----
## Each segment carries 1-2 spheres (RiderSpec.SEGMENTS); a pair sphere-collider is one RiderSphereContact. The collider set is deliberately
## small: the ground plane (every sphere), the chassis box (pelvis, torso, head, thighs, shanks), the steering box (head, torso, arms, hands),
## and one footpeg box per side (that foot only). Not modelled: rider self-collision, wheels, fork slider, swingarm. Inactive pairs cost one
## sphere transform per step (RiderSphereContact). While a hand grips the bar its pairs with the steering box are suppressed.
##
## ---- Failure policy ----
## build() returns null with push_error, validating the spec and the motorcycle first; after the first registration any failure removes
## exactly what this call added (bodies, constraints). A world passed through the motorcycle keeps its earlier content.

const SimRigidBody = preload("res://Simulation/Core/sim_rigid_body.gd")
const SimMassProperties = preload("res://Simulation/Core/sim_mass_properties.gd")
const HingeJoint = preload("res://Simulation/Solver/hinge_joint_constraint.gd")
const RiderSpec = preload("res://Simulation/Rider/rider_spec.gd")
const RiderAssembly = preload("res://Simulation/Rider/rider_assembly.gd")
const RiderBallJoint = preload("res://Simulation/Rider/rider_ball_joint.gd")
const RiderGripConstraint = preload("res://Simulation/Rider/rider_grip_constraint.gd")
const RiderSphereContact = preload("res://Simulation/Rider/rider_sphere_contact.gd")
const RiderController = preload("res://Simulation/Rider/rider_controller.gd")
const RiderSteeringPose = preload("res://Simulation/Rider/rider_steering_pose.gd")

const SEAT_CLEARANCE: float = 0.001
const SEAT_FIT_ITERATIONS: int = 6
const MIN_INITIAL_FLEXION: float = 0.05

## Which segments touch which collider (besides the ground, which every sphere uses).
## Thighs and shanks are NOT listed: the legs straddle the bike and the knees grip the tank / fairing beside the hull box, which models only the
## saddle-height hull (the R1 tank is not a collider), so a leg contact with it would be spurious; the pelvis carries the seat load.
const CHASSIS_SEGMENTS: Array = ["pelvis", "torso", "head"]
const STEERING_SEGMENTS: Array = ["head", "torso", "upper_arm", "forearm", "hand"]


## Builds the rider on `motorcycle` (a MotorcycleAssembly, built with the chassis and steering collision boxes). `spec` null = RiderSpec defaults.
static func build(motorcycle, spec: RiderSpec = null) -> RiderAssembly:
	if spec == null:
		spec = RiderSpec.new()
	var errors: PackedStringArray = spec.validate()
	if not errors.is_empty():
		push_error("RiderBuilder.build: invalid rider specification: %s" % "; ".join(errors))
		return null
	if motorcycle == null or motorcycle.world == null or motorcycle.chassis == null or motorcycle.steering == null:
		push_error("RiderBuilder.build: a built MotorcycleAssembly is required.")
		return null
	var chassis_box = motorcycle.collision_boxes.get("chassis", null)
	var steering_box = motorcycle.collision_boxes.get("steering", null)
	if chassis_box == null or steering_box == null:
		push_error("RiderBuilder.build: the motorcycle needs the chassis and steering collision boxes (the rider rests on them).")
		return null
	var world = motorcycle.world

	var pose: Dictionary = _fit_pose(motorcycle, spec, chassis_box, steering_box)
	if not pose.valid:
		push_error("RiderBuilder.build: %s" % pose.reason)
		return null

	var assembly: RiderAssembly = RiderAssembly.new()
	assembly.world = world
	assembly.motorcycle = motorcycle
	assembly.spec = spec
	var added_bodies: Array = []
	var added_constraints: Array = []

	# 1. Bodies.
	var chassis = motorcycle.chassis
	for body_name in RiderSpec.BODY_NAMES:
		var segment: Dictionary = RiderSpec.SEGMENTS[RiderSpec.segment_of(body_name)]
		var mass: float = spec.segment_mass(RiderSpec.segment_of(body_name))
		var properties: SimMassProperties = SimMassProperties.new(mass, SimMassProperties.box_inertia(mass, segment.size))
		if not properties.valid:
			return _fail(assembly, added_bodies, added_constraints, "segment '%s' has invalid mass properties: %s" % [body_name, properties.error_message])
		var frame: Dictionary = pose.bodies[body_name]
		var body: SimRigidBody = SimRigidBody.new(properties, frame.position, frame.rotation)
		body.body_name = "rider_" + body_name
		body.linear_velocity = chassis.velocity_at_point(body.position)
		body.angular_velocity = chassis.angular_velocity
		body.reset_published_state()
		if world.add_body(body) == null:
			return _fail(assembly, added_bodies, added_constraints, "SimWorld refused body '%s'" % body_name)
		added_bodies.append(body)
		assembly.bodies[body_name] = body

	# 2. Joints.
	for joint_spec in pose.joints:
		var parent = assembly.bodies[joint_spec.parent]
		var child = assembly.bodies[joint_spec.child]
		var joint = null
		if joint_spec.kind == "ball":
			joint = RiderBallJoint.from_world(parent, child, joint_spec.anchor, joint_spec.axis, joint_spec.limit, joint_spec.twist)
		else:
			joint = HingeJoint.from_world(parent, child, joint_spec.anchor, joint_spec.axis, joint_spec.reference)
			if joint != null:
				joint.limit_enabled = true
				joint.lower_limit = joint_spec.lower
				joint.upper_limit = joint_spec.upper
				if not joint.is_valid():
					joint = null
		if joint == null:
			return _fail(assembly, added_bodies, added_constraints, "joint '%s' could not be created" % joint_spec.name)
		if world.add_constraint(joint) == null:
			return _fail(assembly, added_bodies, added_constraints, "SimWorld refused joint '%s'" % joint_spec.name)
		added_constraints.append(joint)
		assembly.joints[joint_spec.name] = joint

	# 3. Sphere contacts: ground, chassis box, steering box, footpegs.
	var plane_point: Vector3 = Vector3.ZERO
	var plane_normal: Vector3 = Vector3.UP
	if motorcycle.has_ground():
		plane_point = motorcycle.config.ground.point
		plane_normal = motorcycle.config.ground.normal.normalized()
	for body_name in RiderSpec.BODY_NAMES:
		var segment_name: String = RiderSpec.segment_of(body_name)
		var body = assembly.bodies[body_name]
		for sphere in RiderSpec.SEGMENTS[segment_name].spheres:
			var contact_list: Array = []
			if motorcycle.has_ground():
				contact_list.append(["ground", RiderSphereContact.create_plane(motorcycle.ground, body, sphere[0], sphere[1], plane_point, plane_normal,
					spec.ground_friction, spec.activation_distance)])
			if segment_name in CHASSIS_SEGMENTS:
				contact_list.append(["chassis", RiderSphereContact.create_box(chassis, body, sphere[0], sphere[1], chassis_box.center, chassis_box.orientation,
					chassis_box.size, spec.bike_friction, spec.activation_distance)])
			if segment_name in STEERING_SEGMENTS:
				contact_list.append(["steering", RiderSphereContact.create_box(motorcycle.steering, body, sphere[0], sphere[1], steering_box.center,
					steering_box.orientation, steering_box.size, spec.bike_friction, spec.activation_distance)])
			if segment_name == "foot":
				var peg: Dictionary = pose.pegs[0 if body_name.ends_with("_r") else 1]
				contact_list.append([peg.name, RiderSphereContact.create_box(chassis, body, sphere[0], sphere[1], peg.center, Quaternion.IDENTITY, peg.size,
					spec.peg_friction, spec.activation_distance)])
			for entry in contact_list:
				var contact = entry[1]
				if contact == null:
					return _fail(assembly, added_bodies, added_constraints, "contact of '%s' against '%s' could not be created" % [body_name, entry[0]])
				contact.segment_name = body_name
				contact.collider_name = entry[0]
				if world.add_constraint(contact) == null:
					return _fail(assembly, added_bodies, added_constraints, "SimWorld refused the contact of '%s' against '%s'" % [body_name, entry[0]])
				added_constraints.append(contact)
				assembly.contacts.append(contact)
	assembly.peg_boxes = pose.pegs

	# 4. Grips (hand <-> handlebar); the hand's contacts with the steering box are suppressed while gripping.
	for side_name in ["right", "left"]:
		var hand_name: String = "hand_r" if side_name == "right" else "hand_l"
		var grip_point: Vector3 = pose.grips[side_name]
		var grip = RiderGripConstraint.from_world(motorcycle.steering, assembly.bodies[hand_name], grip_point, grip_point, spec.grip_max_force,
			spec.grip_release_time, spec.grip_release_distance, spec.grip_max_torque)
		if grip == null:
			return _fail(assembly, added_bodies, added_constraints, "grip '%s' could not be created" % side_name)
		for contact in assembly.contacts:
			if contact.segment_name == hand_name and contact.collider_name == "steering":
				grip.suppressed_contacts.append(contact)
				contact.suppressed = true
		if world.add_constraint(grip) == null:
			return _fail(assembly, added_bodies, added_constraints, "SimWorld refused grip '%s'" % side_name)
		added_constraints.append(grip)
		assembly.grips[side_name] = grip

	# 4b. Feet on the pegs: the same force-limited constraint as the hands (steering -> chassis, hand -> foot); the ball-of-foot / peg contact is
	# suppressed while attached (the heel sphere keeps resting on the peg box).
	for side_name in ["right", "left"]:
		var foot_name: String = "foot_r" if side_name == "right" else "foot_l"
		var attach_point: Vector3 = pose.foot_attach[side_name]
		var foot_grip = RiderGripConstraint.from_world(chassis, assembly.bodies[foot_name], attach_point, attach_point, spec.foot_grip_max_force,
			spec.foot_grip_release_time, spec.foot_grip_release_distance)
		if foot_grip == null:
			return _fail(assembly, added_bodies, added_constraints, "foot grip '%s' could not be created" % side_name)
		for contact in assembly.contacts:
			if contact.segment_name == foot_name and contact.collider_name.begins_with("peg") and contact.sphere_local == RiderSpec.FOOT_BALL_OFFSET:
				foot_grip.suppressed_contacts.append(contact)
				contact.suppressed = true
		if world.add_constraint(foot_grip) == null:
			return _fail(assembly, added_bodies, added_constraints, "SimWorld refused foot grip '%s'" % side_name)
		added_constraints.append(foot_grip)
		assembly.foot_grips[side_name] = foot_grip

	# 5. Contract: the pose must not start deep inside anything.
	var worst: float = 0.0
	var worst_pair: String = ""
	for contact in assembly.contacts:
		if contact.suppressed:
			continue
		var gap: float = contact.signed_gap()
		if is_nan(gap):
			return _fail(assembly, added_bodies, added_constraints, "non-finite contact geometry for '%s' against '%s'" % [contact.segment_name, contact.collider_name])
		if -gap > worst:
			worst = -gap
			worst_pair = "%s vs %s" % [contact.segment_name, contact.collider_name]
	assembly.initial_penetration = worst
	if worst > spec.max_initial_penetration:
		return _fail(assembly, added_bodies, added_constraints, "the rider starts %.1f mm inside the motorcycle or ground (%s)" % [worst * 1000.0, worst_pair])

	# 6. Active control (M3 Stage 2): ONE RiderController (actuators + pose controller, neutral target = the pose just generated) registered once as a
	# force provider. After this step a failure removes the bodies, which also drops the provider (SimWorld.remove_body); _fail unregisters it explicitly.
	if spec.active_control:
		var controller = RiderController.create(assembly, spec.actuator_config)
		if controller == null:
			return _fail(assembly, added_bodies, added_constraints, "the active rider controller could not be created")
		if not controller.attach():
			return _fail(assembly, added_bodies, added_constraints, "SimWorld refused the active rider controller")
		assembly.controller = controller
		if spec.steering_pose:
			assembly.steering_pose = RiderSteeringPose.create(assembly)
			if assembly.steering_pose != null:
				controller.target_generator = assembly.steering_pose.update
	return assembly


static func _fail(assembly: RiderAssembly, added_bodies: Array, added_constraints: Array, reason: String):
	push_error("RiderBuilder.build: %s" % reason)
	if assembly.controller != null:
		assembly.controller.release()
		assembly.controller = null
	for c in added_constraints:
		assembly.world.remove_constraint(c)
	for b in added_bodies:
		assembly.world.remove_body(b)
	return null


# ---------------------------------------------------------------------------------------------------------------------------------------
# Pose
# ---------------------------------------------------------------------------------------------------------------------------------------

## Finds the seat height (pelvis resting on the chassis box) and returns the finished pose in WORLD coordinates:
## {valid, reason, bodies: {name: {position, rotation}}, joints: [...], grips: {right, left}, pegs: [{name, center, size}, ...]}.
static func _fit_pose(motorcycle, spec: RiderSpec, chassis_box, steering_box) -> Dictionary:
	var chassis_t: Transform3D = motorcycle.chassis.get_transform()
	var steering_t: Transform3D = motorcycle.steering.get_transform()
	var to_chassis: Transform3D = chassis_t.affine_inverse()
	var seat_top: float = chassis_box.center.y + chassis_box.size.y * 0.5  # the box is axis-aligned in the chassis frame for the prototype
	var py: float = seat_top + 0.15
	var pose: Dictionary = {}
	for iteration in SEAT_FIT_ITERATIONS:
		pose = _pose_in_chassis_frame(spec, to_chassis, steering_t, py)
		if not pose.valid:
			return pose
		var lowest: float = INF
		for sphere in RiderSpec.SEGMENTS["pelvis"].spheres:
			var center: Vector3 = pose.bodies["pelvis"].position + pose.bodies["pelvis"].basis * sphere[0]
			lowest = minf(lowest, center.y - sphere[1])
		var error: float = (seat_top + SEAT_CLEARANCE) - lowest
		py += error
		if absf(error) < 1.0e-5:
			break
	pose = _pose_in_chassis_frame(spec, to_chassis, steering_t, py)
	if not pose.valid:
		return pose
	# To the world frame.
	var world_bodies: Dictionary = {}
	for body_name in pose.bodies:
		var frame: Dictionary = pose.bodies[body_name]
		world_bodies[body_name] = {"position": chassis_t * frame.position, "rotation": (chassis_t.basis * frame.basis).get_rotation_quaternion()}
	var world_joints: Array = []
	for joint in pose.joints:
		var converted: Dictionary = joint.duplicate()
		converted.anchor = chassis_t * joint.anchor
		converted.axis = chassis_t.basis * joint.axis
		if joint.has("reference"):
			converted.reference = chassis_t.basis * joint.reference
		world_joints.append(converted)
	return {"valid": true, "reason": "", "bodies": world_bodies, "joints": world_joints,
		"grips": {"right": chassis_t * pose.grips.right, "left": chassis_t * pose.grips.left}, "pegs": pose.pegs,
		"foot_attach": {"right": chassis_t * pose.pegs[0].attach, "left": chassis_t * pose.pegs[1].attach}}


## Orthonormal right-handed frame with local +Y = `y_axis` and local -Z as close to the bike's forward (-Z) as possible.
static func _frame(y_axis: Vector3) -> Basis:
	var y: Vector3 = y_axis.normalized()
	var forward: Vector3 = Vector3(0.0, 0.0, -1.0)
	var forward_perp: Vector3 = forward - y * y.dot(forward)
	if forward_perp.length() < 0.2:
		forward_perp = Vector3.UP - y * y.dot(Vector3.UP)
	var z: Vector3 = -forward_perp.normalized()
	return Basis(y.cross(z), y, z)


## Closed-form two-bone IK: the joint between `root -> joint -> target` with segment lengths l1 (root side) and l2, bending towards `pole`.
## The target must be reachable (the caller checks); a degenerate pole falls back to +Z.
static func _two_bone(root: Vector3, target: Vector3, l1: float, l2: float, pole: Vector3) -> Vector3:
	var d: Vector3 = target - root
	var dist: float = d.length()
	var dir: Vector3 = d / dist
	var along: float = (l1 * l1 - l2 * l2 + dist * dist) / (2.0 * dist)
	var height: float = sqrt(maxf(l1 * l1 - along * along, 0.0))
	var perp: Vector3 = pole - dir * dir.dot(pole)
	perp = perp.normalized() if perp.length() > 1.0e-6 else Vector3.BACK
	return root + dir * along + perp * height


## One limb segment between its LOW and HIGH joint centres (frame +Y low -> high; COM at com_t from the low end).
static func _limb(segment: String, low: Vector3, high: Vector3) -> Dictionary:
	var t: float = RiderSpec.SEGMENTS[segment].com_t
	return {"position": low + (high - low) * t, "basis": _frame(high - low)}


static func _pose_in_chassis_frame(spec: RiderSpec, to_chassis: Transform3D, steering_t: Transform3D, pelvis_y: float) -> Dictionary:
	var result: Dictionary = {"valid": false, "reason": "", "bodies": {}, "joints": [], "grips": {}, "pegs": []}
	var bodies: Dictionary = {}
	var joints: Array = []
	var pp: float = deg_to_rad(spec.pelvis_pitch_deg)
	var tl: float = deg_to_rad(spec.trunk_lean_deg)
	var hp: float = deg_to_rad(spec.head_pitch_deg)
	var sizes: Dictionary = RiderSpec.SEGMENTS

	# Trunk and head.
	var pelvis_center: Vector3 = Vector3(0.0, pelvis_y, spec.hip_z)
	var pelvis_axis: Vector3 = Vector3(0.0, cos(pp), -sin(pp))
	var pelvis_basis: Basis = _frame(pelvis_axis)
	bodies["pelvis"] = {"position": pelvis_center, "basis": pelvis_basis}
	var lumbar: Vector3 = pelvis_center + pelvis_axis * RiderSpec.LUMBAR_ABOVE_PELVIS_COM
	var torso_axis: Vector3 = Vector3(0.0, cos(tl), -sin(tl))
	var torso_length: float = sizes["torso"].size.y
	var neck: Vector3 = lumbar + torso_axis * torso_length
	bodies["torso"] = _limb("torso", lumbar, neck)
	var head_axis: Vector3 = Vector3(0.0, cos(hp), -sin(hp))
	var head_top: Vector3 = neck + head_axis * sizes["head"].size.y
	bodies["head"] = _limb("head", neck, head_top)
	joints.append({"name": "lumbar", "kind": "ball", "parent": "pelvis", "child": "torso", "anchor": lumbar, "axis": torso_axis, "limit": spec.cone_lumbar, "twist": spec.twist_lumbar})
	joints.append({"name": "neck", "kind": "ball", "parent": "torso", "child": "head", "anchor": neck, "axis": head_axis, "limit": spec.cone_neck, "twist": spec.twist_neck})

	var grips_world: Dictionary = {}
	for side_name in ["right", "left"]:
		var side: float = 1.0 if side_name == "right" else -1.0
		var suffix: String = "_r" if side > 0.0 else "_l"

		# Arm: shoulder -> elbow -> wrist, hand centre on the grip.
		var shoulder: Vector3 = neck - torso_axis * RiderSpec.SHOULDER_BELOW_NECK + Vector3(side * RiderSpec.SHOULDER_OFFSET, 0.0, 0.0)
		var grip: Vector3 = to_chassis * (steering_t * Vector3(side * spec.grip_local.x, spec.grip_local.y, spec.grip_local.z))
		grips_world[side_name] = grip
		var hand_dir: Vector3 = (grip - shoulder).normalized()
		var wrist: Vector3 = grip - hand_dir * (RiderSpec.HAND_LENGTH * 0.5)
		var upper_length: float = sizes["upper_arm"].size.y
		var fore_length: float = sizes["forearm"].size.y
		var reach: float = (wrist - shoulder).length()
		if reach > upper_length + fore_length - 0.01 or reach < absf(upper_length - fore_length) + 0.01:
			result.reason = "the %s grip is out of the arm's reach (%.3f m from the shoulder, reach %.3f m)" % [side_name, reach, upper_length + fore_length]
			return result
		var elbow: Vector3 = _two_bone(shoulder, wrist, upper_length, fore_length, Vector3(side * 0.5, -1.0, 0.0))
		bodies["upper_arm" + suffix] = _limb("upper_arm", elbow, shoulder)
		bodies["forearm" + suffix] = _limb("forearm", wrist, elbow)
		var hand_low: Vector3 = wrist + hand_dir * RiderSpec.HAND_LENGTH
		bodies["hand" + suffix] = _limb("hand", hand_low, wrist)
		joints.append({"name": "shoulder" + suffix, "kind": "ball", "parent": "torso", "child": "upper_arm" + suffix, "anchor": shoulder,
			"axis": (shoulder - elbow).normalized(), "limit": spec.cone_shoulder, "twist": spec.twist_shoulder})
		var elbow_joint: Dictionary = _hinge_data("elbow" + suffix, "upper_arm" + suffix, "forearm" + suffix, shoulder, elbow, wrist, spec.max_elbow_flexion)
		if elbow_joint.is_empty():
			result.reason = "the %s elbow starts (almost) straight or beyond its flexion limit" % side_name
			return result
		joints.append(elbow_joint)
		joints.append({"name": "wrist" + suffix, "kind": "ball", "parent": "forearm" + suffix, "child": "hand" + suffix, "anchor": wrist,
			"axis": (wrist - hand_low).normalized(), "limit": spec.cone_wrist, "twist": spec.twist_wrist})

		# Leg: hip -> knee -> ankle, foot flat with the ball of the foot on the peg.
		var hip: Vector3 = pelvis_center + pelvis_basis * Vector3(side * RiderSpec.HIP_OFFSET.x, RiderSpec.HIP_OFFSET.y, RiderSpec.HIP_OFFSET.z)
		var peg_center: Vector3 = Vector3(side * spec.peg_center.x, spec.peg_center.y, spec.peg_center.z)
		var ball_radius: float = sizes["foot"].spheres[0][1]
		var ball_center: Vector3 = Vector3(peg_center.x, peg_center.y + spec.peg_size.y * 0.5 + ball_radius + 0.001, spec.peg_ball_z)
		var foot_center: Vector3 = ball_center - RiderSpec.FOOT_BALL_OFFSET
		var ankle: Vector3 = foot_center + RiderSpec.FOOT_ANKLE_OFFSET
		var thigh_length: float = sizes["thigh"].size.y
		var shank_length: float = sizes["shank"].size.y
		var leg_reach: float = (ankle - hip).length()
		if leg_reach > thigh_length + shank_length - 0.01 or leg_reach < absf(thigh_length - shank_length) + 0.01:
			result.reason = "the %s footpeg is out of the leg's reach (%.3f m from the hip, reach %.3f m)" % [side_name, leg_reach, thigh_length + shank_length]
			return result
		var knee: Vector3 = _two_bone(hip, ankle, thigh_length, shank_length, Vector3(side * 0.7, 0.0, -1.0))
		bodies["thigh" + suffix] = _limb("thigh", knee, hip)
		bodies["shank" + suffix] = _limb("shank", ankle, knee)
		bodies["foot" + suffix] = {"position": foot_center, "basis": _frame(Vector3.UP)}
		joints.append({"name": "hip" + suffix, "kind": "ball", "parent": "pelvis", "child": "thigh" + suffix, "anchor": hip,
			"axis": (hip - knee).normalized(), "limit": spec.cone_hip, "twist": spec.twist_hip})
		var knee_joint: Dictionary = _hinge_data("knee" + suffix, "thigh" + suffix, "shank" + suffix, hip, knee, ankle, spec.max_knee_flexion)
		if knee_joint.is_empty():
			result.reason = "the %s knee starts (almost) straight or beyond its flexion limit" % side_name
			return result
		joints.append(knee_joint)
		joints.append({"name": "ankle" + suffix, "kind": "ball", "parent": "shank" + suffix, "child": "foot" + suffix, "anchor": ankle,
			"axis": Vector3(0.0, 0.0, -1.0), "limit": spec.cone_ankle, "twist": spec.twist_ankle})
		result.pegs.append({"name": "peg" + suffix, "center": peg_center, "size": spec.peg_size, "attach": ball_center - Vector3(0.0, ball_radius, 0.0)})

	result.valid = true
	result.bodies = bodies
	result.joints = joints
	result.grips = grips_world
	return result


## Hinge data of an elbow / knee: axis n = p x d (p = proximal -> joint, d = joint -> distal) so that a positive angle INCREASES the flexion;
## the limits are the flexion range [0, max_flexion] relative to the initial flexion. Empty when the initial flexion is not in (MIN, max).
static func _hinge_data(joint_name: String, parent: String, child: String, root: Vector3, joint: Vector3, tip: Vector3, max_flexion: float) -> Dictionary:
	var p: Vector3 = (joint - root).normalized()
	var d: Vector3 = (tip - joint).normalized()
	var n: Vector3 = p.cross(d)
	var flexion: float = atan2(n.length(), p.dot(d))
	if not (flexion > MIN_INITIAL_FLEXION and flexion < max_flexion) or not (n.length() > 1.0e-6):
		return {}
	return {"name": joint_name, "kind": "hinge", "parent": parent, "child": child, "anchor": joint, "axis": n.normalized(), "reference": p,
		"lower": -flexion, "upper": max_flexion - flexion}
