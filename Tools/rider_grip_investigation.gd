extends SceneTree
## M3 Stage 3B0.1, investigation B. Passive rider with different hand attachments; changes no production code.
##   godot --headless --path . --script res://Tools/rider_grip_investigation.gd -- <out_dir> <group> ...
## groups: supported[:config] roll_neg steering free sensitivity cap
## Fixtures: "supported" = the 3B0 fixture (chassis and steering static or prescribed); "steering" = chassis static, steering assembly
## dynamic on its own steering-head hinge; "free" = the complete stationary motorcycle (it falls: only the differences between
## configurations are meaningful). Hands are released at t = 0, through the public release() call.

const Fixture = preload("res://Tools/rider_passive_fixture.gd")
const SimWorld = preload("res://Simulation/Core/sim_world.gd")
const SimRigidBody = preload("res://Simulation/Core/sim_rigid_body.gd")
const SimMassProperties = preload("res://Simulation/Core/sim_mass_properties.gd")
const Prototype = preload("res://Simulation/Motorcycle/motorcycle_prototype.gd")
const BikeBuilder = preload("res://Simulation/Motorcycle/motorcycle_builder.gd")
const RiderBuilder = preload("res://Simulation/Rider/rider_builder.gd")
const RiderSpec = preload("res://Simulation/Rider/rider_spec.gd")
const Grip = preload("res://Simulation/Rider/rider_grip_constraint.gd")

## name -> sides released
const CONFIGS: Dictionary = {"both": [], "none": ["right", "left"], "left_only": ["right"], "right_only": ["left"]}
const EVENT_T: float = 6.0

var out_dir: String
var summary: Array = []
var only: String = ""  # "supported:<config>" runs one configuration (keeps a call under the time limit)


func _initialize() -> void:
	var args: Array = Array(OS.get_cmdline_user_args())
	out_dir = args.pop_front()
	DirAccess.make_dir_recursive_absolute(out_dir)
	for group in args:
		summary = []
		var parts: PackedStringArray = group.split(":")
		only = parts[1] if parts.size() > 1 else ""
		call("_group_" + parts[0])
		_csv("summary_%s.csv" % group.replace(":", "_"), summary)
	quit()


func _group_supported() -> void:
	var events: Dictionary = {"settle": null, "torso_right": ["torso", Vector3(20, 0, 0)], "torso_left": ["torso", Vector3(-20, 0, 0)],
		"torso_fwd": ["torso", Vector3(0, 0, -20)], "torso_down": ["torso", Vector3(0, -20, 0)],
		"arm_r": ["upper_arm_r", Vector3(2, 0, 0)], "arm_l": ["upper_arm_l", Vector3(-2, 0, 0)]}
	for c in CONFIGS:
		if only != "" and c != only:
			continue
		for e in events:
			_run("supported", c, e, events[e], Callable(), 14.0)
		for m in [["pitch", Vector3.RIGHT, 6.0, 1.5], ["roll", Vector3.BACK, 15.0, 2.0], ["roll_neg", Vector3.BACK, -15.0, 2.0]]:
			var motion := func(t):
				var s: float = (t - EVENT_T) / m[3]
				var bump: float = 0.5 * (1.0 - cos(TAU * s)) if s > 0.0 and s < 1.0 else 0.0
				return Transform3D(Basis(m[1], deg_to_rad(m[2]) * bump), Vector3.ZERO)
			_run("supported", c, m[0], null, motion, 14.0)


## Only the second roll direction (the mirror of "roll"), for the single-hand comparison.
func _group_roll_neg() -> void:
	for c in CONFIGS:
		var motion := func(t):
			var u: float = (t - EVENT_T) / 2.0
			var bump: float = 0.5 * (1.0 - cos(TAU * u)) if u > 0.0 and u < 1.0 else 0.0
			return Transform3D(Basis(Vector3.BACK, deg_to_rad(-15.0) * bump), Vector3.ZERO)
		_run("supported", c, "roll_neg", null, motion, 14.0)


func _group_steering() -> void:
	for c in CONFIGS:
		_run("steering", c, "settle", null, Callable(), 10.0)
		_run("steering", c, "torso_right", ["torso", Vector3(20, 0, 0)], Callable(), 10.0)
		_run("steering", c, "torso_fwd", ["torso", Vector3(0, 0, -20)], Callable(), 10.0)


func _group_free() -> void:
	for c in CONFIGS:
		_run("free", c, "settle", null, Callable(), 2.0)
		_run("free", c, "torso_right", ["torso", Vector3(20, 0, 0)], Callable(), 2.0, 0.25)


func _group_sensitivity() -> void:
	for s in [[10, 120.0], [20, 120.0], [40, 120.0], [10, 240.0]]:
		for c in ["both", "none"]:
			_run("supported", c, "torso_right_it%d_hz%d" % [s[0], int(s[1])], ["torso", Vector3(20, 0, 0)], Callable(), 14.0, EVENT_T, s)


## Isolated rig: a 0.427 kg hand gripped to a static bar, pulled with a constant force, no gravity, default rider grip parameters.
func _group_cap() -> void:
	var spec = RiderSpec.new()
	for release_enabled in [true, false]:
		for force in [500.0, 899.0, 905.0, 1000.0, 1200.0, 2000.0]:
			var world = SimWorld.new()
			world.config.gravity = Vector3.ZERO
			var bar = SimRigidBody.new(SimMassProperties.new(0.0), Vector3.ZERO, Quaternion.IDENTITY)
			var mass: float = spec.segment_mass("hand")
			var hand = SimRigidBody.new(SimMassProperties.new(mass, SimMassProperties.box_inertia(mass, RiderSpec.SEGMENTS["hand"].size)),
				Vector3.ZERO, Quaternion.IDENTITY)
			world.add_body(bar)
			world.add_body(hand)
			var grip = Grip.from_world(bar, hand, Vector3.ZERO, Vector3.ZERO, spec.grip_max_force,
				spec.grip_release_time if release_enabled else 1.0e9, spec.grip_release_distance if release_enabled else 1.0e9)
			world.add_constraint(grip)
			var dt: float = world.config.fixed_timestep
			var released_at: float = -1.0
			var row: Dictionary = {"pull_N": force, "release_enabled": release_enabled}
			for i in 240:
				hand.apply_impulse(Vector3(force * dt, 0, 0))
				world.step()
				if released_at < 0.0 and not grip.gripped:
					released_at = (i + 1) * dt
				for mark in [12, 60, 120, 240]:
					if i + 1 == mark:
						row["sep_m_at_%.1fs" % (mark * dt)] = grip.linear_error().length() if grip.gripped else -1.0
						row["speed_at_%.1fs" % (mark * dt)] = hand.linear_velocity.length()
			row.released_at_s = released_at
			row.reason = grip.release_reason
			summary.append(row)
			print(row)


func _make(kind: String):
	if kind != "free":
		var f = Fixture.create("passive")
		if kind == "steering":
			var steering = f.bike.steering
			var chassis = f.bike.chassis
			# A fresh build supplies the steering-head hinge and the steering assembly's mass, which the support fixture removed.
			var donor_world = SimWorld.new()
			var donor = BikeBuilder.build(Prototype.config_with_patches(), donor_world)
			for c in donor_world.constraints:
				if (c.body_a == donor.chassis and c.body_b == donor.steering) or (c.body_b == donor.chassis and c.body_a == donor.steering):
					steering.set_mass_properties(donor.steering.mass_properties)
					var hinge = load("res://Simulation/Solver/hinge_joint_constraint.gd").from_world(chassis, steering,
						c.body_a.position + c.body_a.orientation * c.local_anchor_a, c.world_axis_a(),
						(Vector3.FORWARD - c.world_axis_a() * c.world_axis_a().dot(Vector3.FORWARD)).normalized())
					hinge.limit_enabled = c.limit_enabled
					hinge.lower_limit = c.lower_limit
					hinge.upper_limit = c.upper_limit
					print("steering hinge limits ", c.limit_enabled, " ", c.lower_limit, " ", c.upper_limit)
					f.world.add_constraint(hinge)
					f.set_meta("hinge", hinge)
					f._rest.erase(steering)
		return f
	var f = Fixture.new()
	f.mode = "passive"
	f.world = SimWorld.new()
	f.bike = BikeBuilder.build(Prototype.config_with_patches(), f.world)
	var spec = RiderSpec.new()
	spec.active_control = false
	f.rider = RiderBuilder.build(f.bike, spec)
	return f


func _run(kind: String, config: String, label: String, event, motion: Callable, duration: float, event_t: float = EVENT_T, solver: Array = []) -> void:
	var f = _make(kind)
	if not solver.is_empty():
		f.world.config.solver_iterations = solver[0]
		f.world.config.fixed_timestep = 1.0 / solver[1]
	if motion.is_valid():
		f.set_support_motion(motion)
	for side in CONFIGS[config]:
		f.rider.grips[side].release("configuration")
	var dt: float = f.world.config.fixed_timestep
	var bike = f.bike
	var bar_up: Vector3 = bike.chassis.orientation * Vector3.UP
	var chassis_start: Transform3D = bike.chassis.get_transform()
	var bar_points: Dictionary = {}
	for side in ["right", "left"]:
		bar_points[side] = f.rider.grips[side].local_anchor_a
	var s: Dictionary = {"fixture": kind, "config": config, "case": label, "iterations": f.world.config.solver_iterations,
		"hz": 1.0 / f.world.config.fixed_timestep, "baumgarte": f.world.config.baumgarte_factor, "event_t": event_t, "duration_s": duration}
	var peak: Dictionary = {}
	var series: Array = []
	var events: Array = []
	var was: Dictionary = {}
	for i in int(round(duration / dt)):
		if event != null and i == int(round(event_t / dt)):
			f.impulse(event[0], event[1])
		if not f.step():
			s.fault = f.world.last_error
			break
		var t: float = f.world.simulation_time
		var row: Dictionary = {"t": t}
		var bar_force := Vector3.ZERO
		var bar_moment := Vector3.ZERO
		for side in ["right", "left"]:
			var grip = f.rider.grips[side]
			var foot = f.rider.foot_grips[side]
			var hand = f.rider.bodies["hand_" + side[0]]
			var bar_world: Vector3 = bike.steering.position + bike.steering.orientation * bar_points[side]
			var sep: float = (grip.world_anchor_b() - bar_world).length()
			var force: float = grip.last_force if grip.gripped else 0.0
			if grip.gripped:
				var on_bar: Vector3 = -grip.accumulated_impulse_on_b() / dt
				bar_force += on_bar
				bar_moment += (bar_world - bike.steering.position).cross(on_bar)
			row["grip_%s_N" % side] = force
			row["sep_%s_m" % side] = sep
			row["gripped_%s" % side] = grip.gripped
			row["foot_%s_N" % side] = foot.last_force if foot.gripped else 0.0
			var local: Vector3 = bike.steering.get_transform().affine_inverse() * hand.position
			row["hand_%s_x" % side] = local.x
			row["hand_%s_y" % side] = local.y
			row["hand_%s_z" % side] = local.z
			for key in ["grip_%s_N" % side, "sep_%s_m" % side, "foot_%s_N" % side]:
				peak[key] = maxf(peak.get(key, 0.0), row[key])
			for pair in [["hand", grip], ["foot", foot]]:
				var id: String = pair[0] + "_" + side
				if was.get(id, pair[1].gripped) and not pair[1].gripped:
					events.append("%s@%.3f:%s" % [id, t, pair[1].release_reason])
				was[id] = pair[1].gripped
		for n in ["shoulder_r", "shoulder_l", "wrist_r", "wrist_l"]:
			var j = f.rider.joints[n]
			row[n + "_swing"] = j.swing_angle()
			row[n + "_twist"] = j.twist_angle()
		for n in ["elbow_r", "elbow_l"]:
			row[n + "_angle"] = f.rider.joints[n].angle()
		var com: Vector3 = f.rider.center_of_mass()
		var torso: Vector3 = f.rider.bodies["torso"].position
		for pair in [["com", com], ["torso", torso], ["chassis", bike.chassis.position], ["bar_F", bar_force], ["bar_M", bar_moment]]:
			row[pair[0] + "_x"] = pair[1].x
			row[pair[0] + "_y"] = pair[1].y
			row[pair[0] + "_z"] = pair[1].z
		row.chassis_tilt_deg = rad_to_deg((bike.chassis.orientation * Vector3.UP).angle_to(bar_up))
		row.steer_deg = rad_to_deg(f.get_meta("hinge").angle()) if f.has_meta("hinge") else 0.0
		var contacts: Dictionary = f.contact_report()
		row.steering_contact_N = contacts.get("steering", [0, 0.0, 0.0])[1]
		row.penetration_m = contacts.penetration
		peak.bar_F_N = maxf(peak.get("bar_F_N", 0.0), bar_force.length())
		peak.bar_M_Nm = maxf(peak.get("bar_M_Nm", 0.0), bar_moment.length())
		for key in ["steer_deg", "chassis_tilt_deg", "steering_contact_N", "penetration_m"]:
			peak[key] = maxf(peak.get(key, 0.0), absf(row[key]))
		if (i + 1) % int(round(0.05 / dt)) == 0:
			var joints: Dictionary = f.joint_report()
			for n in joints:
				for k in ["angle", "twist", "rate", "force", "limit_torque"]:
					row["%s_%s" % [n, k]] = joints[n][k]
			for n in RiderSpec.BODY_NAMES:
				var b = f.rider.bodies[n]
				var q: Quaternion = b.orientation
				for pair in [["x", b.position.x], ["y", b.position.y], ["z", b.position.z], ["qx", q.x], ["qy", q.y], ["qz", q.z], ["qw", q.w],
						["wx", b.angular_velocity.x], ["wy", b.angular_velocity.y], ["wz", b.angular_velocity.z]]:
					row["%s_%s" % [n, pair[0]]] = pair[1]
			series.append(row)
	for k in peak:
		s["max_" + k] = peak[k]
	var last: Dictionary = series.back()
	# Time-mean over the last second, for the loads carried at rest.
	for key in ["grip_right_N", "grip_left_N", "foot_right_N", "foot_left_N", "bar_F_x", "bar_F_y", "bar_F_z"]:
		var total: float = 0.0
		for k in 20:
			total += series[series.size() - 1 - k][key]
		s["mean1s_" + key] = total / 20.0
	for key in ["com_x", "com_y", "com_z", "torso_x", "torso_y", "torso_z", "steer_deg", "chassis_tilt_deg", "shoulder_r_swing", "shoulder_l_swing",
			"elbow_r_angle", "elbow_l_angle"]:
		s["end_" + key] = last[key]
	s["hands_end"] = f.rider.hands_gripped()
	s["release_events"] = ";".join(PackedStringArray(events))
	summary.append(s)
	_csv("%s_%s_%s.csv" % [kind, config, label], series)
	print("%s %s %s hands=%d sep=%.3f/%.3f barF=%.0f %s" % [kind, config, label, s.hands_end, peak["sep_right_m"], peak["sep_left_m"], peak.bar_F_N, s.release_events])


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
