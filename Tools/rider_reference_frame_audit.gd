extends SceneTree
## M3 Stage 3B0.1, investigation A. Read-only audit of the rider's joint reference frames; changes no production code.
##   godot --headless --path . --script res://Tools/rider_reference_frame_audit.gd -- <out_dir>
## The "anatomical" angles are a TEST-ONLY prototype of the proposed convention (never applied to the simulation):
## segment frame X = right, Y = proximal, Z = posterior; limb roll taken from the elbow / knee hinge axis, not from the bike.

const SimWorld = preload("res://Simulation/Core/sim_world.gd")
const Prototype = preload("res://Simulation/Motorcycle/motorcycle_prototype.gd")
const BikeBuilder = preload("res://Simulation/Motorcycle/motorcycle_builder.gd")
const RiderBuilder = preload("res://Simulation/Rider/rider_builder.gd")
const RiderSpec = preload("res://Simulation/Rider/rider_spec.gd")

const VARIANTS: Array = [["default", {}], ["lean_70", {"trunk_lean_deg": 70.0}], ["lean_60", {"trunk_lean_deg": 60.0}],
	["pelvis_5", {"pelvis_pitch_deg": 5.0}], ["head_0", {"head_pitch_deg": 0.0}], ["hip_z_040", {"hip_z": 0.40}],
	["grip_wide", {"grip_local": Vector3(0.38, 0.12, 0.10)}], ["pegs_forward", {"peg_center": Vector3(0.20, -0.26, 0.20), "peg_ball_z": 0.12}]]

var out_dir: String


func _initialize() -> void:
	out_dir = OS.get_cmdline_user_args()[0]
	DirAccess.make_dir_recursive_absolute(out_dir)
	var base = _build({})
	_pose_independence(base)
	_anatomical_angles()
	_reference_vector(base)
	_world_orientation(base)
	_left_right(base)
	_repeatability(base)
	quit()


func _build(overrides: Dictionary, bike_rotation: Basis = Basis.IDENTITY, lift: float = 0.0):
	var world = SimWorld.new()
	var bike = BikeBuilder.build(Prototype.config_with_patches(), world)
	if bike_rotation != Basis.IDENTITY or lift != 0.0:
		var pivot: Vector3 = bike.chassis.position
		for b in [bike.chassis, bike.steering]:
			b.position = pivot + bike_rotation * (b.position - pivot) + Vector3(0, lift, 0)
			b.orientation = bike_rotation.get_rotation_quaternion() * b.orientation
			b.reset_published_state()
	var spec = RiderSpec.new()
	spec.active_control = false
	for k in overrides:
		spec.set(k, overrides[k])
	return RiderBuilder.build(bike, spec)


static func _deg(a: Vector3, b: Vector3) -> float:
	return rad_to_deg(atan2(a.cross(b).length(), a.dot(b)))


func _pose_independence(base) -> void:
	var rows: Array = []
	for v in VARIANTS:
		var r = _build(v[1])
		if r == null:
			rows.append({"variant": v[0], "joint": "BUILD_FAILED"})
			continue
		for n in base.joints:
			var j = r.joints[n]
			var b = base.joints[n]
			var row: Dictionary = {"variant": v[0], "joint": n, "parent_axis_change_deg": _deg(j.local_axis_a, b.local_axis_a),
				"child_axis_change_deg": _deg(j.local_axis_b, b.local_axis_b)}
			if "cone_half_angle" in j:
				row.kind = "ball"
				# The other variant's construction configuration, judged by the DEFAULT rider's limits.
				var q_rel: Quaternion = j.body_a.orientation.inverse() * j.body_b.orientation
				var st: Vector2 = b.swing_twist_of_relative(q_rel)
				row.swing_in_default_frame_deg = rad_to_deg(st.x)
				row.twist_in_default_frame_deg = rad_to_deg(st.y)
				row.outside_default_limits = st.x > b.cone_half_angle or absf(st.y) > b.twist_half_angle
			else:
				row.kind = "hinge"
				row.initial_flexion_deg = rad_to_deg(-j.lower_limit)
				row.max_flexion_deg = rad_to_deg(j.upper_limit - j.lower_limit)
			rows.append(row)
	_csv("a1_construction_pose.csv", rows)


## Right-handed anatomical frame of a limb: Y = proximal (long axis), X = `lateral` made orthogonal to Y.
static func _limb_frame(body, lateral: Vector3) -> Basis:
	var y: Vector3 = body.orientation * Vector3.UP
	var x: Vector3 = (lateral - y * y.dot(lateral)).normalized()
	return Basis(x, y, x.cross(y))


func _anatomical_angles() -> void:
	var rows: Array = []
	for v in VARIANTS:
		var r = _build(v[1])
		if r == null:
			continue
		for suffix in ["_r", "_l"]:
			var side: float = 1.0 if suffix == "_r" else -1.0
			# Elbow flexion is about +X (forearm moves forward), knee flexion about -X (shank moves back).
			var elbow_axis: Vector3 = r.joints["elbow" + suffix].world_axis_a()
			var knee_axis: Vector3 = -r.joints["knee" + suffix].world_axis_a()
			for item in [["shoulder", Basis(r.bodies["torso"].orientation), _limb_frame(r.bodies["upper_arm" + suffix], elbow_axis)],
					["hip", Basis(r.bodies["pelvis"].orientation), _limb_frame(r.bodies["thigh" + suffix], knee_axis)]]:
				var rel: Basis = item[1].inverse() * item[2]
				var distal: Vector3 = -rel.y
				var swing: Quaternion = Quaternion(Vector3.DOWN, distal)
				var twist: Quaternion = swing.inverse() * rel.get_rotation_quaternion()
				var axial: float = wrapf(2.0 * atan2(twist.y, twist.w), -PI, PI) * side
				var joint = r.joints[item[0] + suffix]
				rows.append({"variant": v[0], "joint": item[0] + suffix, "flexion_deg": rad_to_deg(atan2(-distal.z, -distal.y)),
					"abduction_deg": rad_to_deg(asin(clampf(distal.x * side, -1.0, 1.0))), "axial_rotation_deg": rad_to_deg(axial),
					"elevation_from_neutral_deg": _deg(distal, Vector3.DOWN), "cone_deg": rad_to_deg(joint.cone_half_angle)})
		for item in [["lumbar", "pelvis", "torso"], ["neck", "torso", "head"]]:
			var d: Vector3 = r.bodies[item[1]].orientation.inverse() * (r.bodies[item[2]].orientation * Vector3.UP)
			rows.append({"variant": v[0], "joint": item[0], "flexion_deg": rad_to_deg(atan2(-d.z, d.y)), "abduction_deg": 0.0,
				"axial_rotation_deg": 0.0, "elevation_from_neutral_deg": _deg(d, Vector3.UP), "cone_deg": rad_to_deg(r.joints[item[0]].cone_half_angle)})
	_csv("a2_anatomical_angles.csv", rows)


## Does the choice of the twist reference vector (world RIGHT / UP fallback in from_world) change any measured angle?
func _reference_vector(base) -> void:
	var rng := RandomNumberGenerator.new()
	rng.seed = 1
	var rows: Array = []
	for n in base.joints:
		var j = base.joints[n]
		if not ("cone_half_angle" in j):
			continue
		var original_a: Vector3 = j.local_reference_a
		var original_b: Vector3 = j.local_reference_b
		var samples: Array = []
		for i in 500:
			samples.append(Quaternion(Vector3(rng.randfn(), rng.randfn(), rng.randfn()).normalized(), rng.randf_range(0.0, 2.0)))
		var before: Array = samples.map(func(q): return j.swing_twist_of_relative(q))
		var turn := Quaternion(j.local_axis_b, 1.3)
		var world_ref: Vector3 = j.body_b.orientation * (turn * original_b)
		j.local_reference_a = j.body_a.orientation.inverse() * world_ref
		j.local_reference_b = turn * original_b
		var worst: float = 0.0
		for i in samples.size():
			var after: Vector2 = j.swing_twist_of_relative(samples[i])
			worst = maxf(worst, maxf(absf(after.x - before[i].x), absf(wrapf(after.y - before[i].y, -PI, PI))))
		j.local_reference_a = original_a
		j.local_reference_b = original_b
		rows.append({"joint": n, "samples": 500, "max_angle_change_rad": worst})
	_csv("a3_reference_vector.csv", rows)


func _world_orientation(base) -> void:
	var rows: Array = []
	var cases: Array = [["yaw_37", Basis(Vector3.UP, deg_to_rad(37.0))], ["yaw_90", Basis(Vector3.UP, PI / 2.0)],
		["yaw_180", Basis(Vector3.UP, PI)], ["roll_30", Basis(Vector3.BACK, deg_to_rad(30.0))], ["pitch_25", Basis(Vector3.RIGHT, deg_to_rad(25.0))]]
	for c in cases:
		var r = _build({}, c[1], 5.0)
		if r == null:
			rows.append({"case": c[0], "joint": "BUILD_FAILED"})
			continue
		for n in base.joints:
			var j = r.joints[n]
			var b = base.joints[n]
			var probe := Quaternion(Vector3(0.3, 0.5, 0.8).normalized(), 0.4)
			var q_j: Quaternion = j.body_a.orientation.inverse() * j.body_b.orientation
			var q_b: Quaternion = b.body_a.orientation.inverse() * b.body_b.orientation
			var row: Dictionary = {"case": c[0], "joint": n, "parent_axis_change_deg": _deg(j.local_axis_a, b.local_axis_a),
				"relative_pose_change_deg": rad_to_deg(q_j.angle_to(q_b))}
			if "cone_half_angle" in j:
				var x: Vector2 = j.swing_twist_of_relative(probe * q_b)
				var y: Vector2 = b.swing_twist_of_relative(probe * q_b)
				row.probe_angle_change_rad = maxf(absf(x.x - y.x), absf(x.y - y.y))
				row.stored_reference_change_deg = _deg(j.local_reference_a, b.local_reference_a)
			rows.append(row)
	_csv("a4_world_orientation.csv", rows)


func _left_right(base) -> void:
	var rows: Array = []
	for n in base.joints:
		if not n.ends_with("_r"):
			continue
		var r = base.joints[n]
		var l = base.joints[n.replace("_r", "_l")]
		var row: Dictionary = {"joint": n.trim_suffix("_r")}
		if "cone_half_angle" in r:
			var m := Vector3(-1, 1, 1)  # a direction mirrored in the sagittal plane
			row.parent_axis_mirror_error_deg = _deg(r.local_axis_a, l.local_axis_a * m)
			row.child_axis_mirror_error_deg = _deg(r.local_axis_b, l.local_axis_b * m)
			row.reference_mirror_error_deg = _deg(r.local_reference_a, l.local_reference_a * m)
		else:
			var m := Vector3(1, -1, -1)  # a rotation axis (axial vector) mirrored in the sagittal plane
			row.parent_axis_mirror_error_deg = _deg(r.local_axis_a, l.local_axis_a * m)
			row.child_axis_mirror_error_deg = _deg(r.local_axis_b, l.local_axis_b * m)
			row.range_difference_deg = rad_to_deg(absf(r.lower_limit - l.lower_limit) + absf(r.upper_limit - l.upper_limit))
		rows.append(row)
	_csv("a5_left_right.csv", rows)


func _repeatability(base) -> void:
	var rows: Array = []
	var again = _build({})
	for n in base.joints:
		var same: bool = base.joints[n].local_axis_a == again.joints[n].local_axis_a and base.joints[n].local_axis_b == again.joints[n].local_axis_b
		if "cone_half_angle" in base.joints[n]:
			same = same and base.joints[n].local_reference_a == again.joints[n].local_reference_a
		rows.append({"joint": n, "bit_identical": same, "local_axis_a": str(base.joints[n].local_axis_a), "local_axis_b": str(base.joints[n].local_axis_b)})
	_csv("a6_repeatability.csv", rows)


func _csv(file_name: String, rows: Array) -> void:
	var keys: Array = []
	for row in rows:
		for k in row:
			if not keys.has(k):
				keys.append(k)
	var f := FileAccess.open(out_dir.path_join(file_name), FileAccess.WRITE)
	f.store_csv_line(PackedStringArray(keys))
	for row in rows:
		f.store_csv_line(PackedStringArray(keys.map(func(k): return str(row.get(k, "")))))
