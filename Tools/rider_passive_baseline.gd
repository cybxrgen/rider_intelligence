extends SceneTree
## M3 Stage 3B0 experiments. Usage (output directory outside the repository):
##   godot --headless --path . --script res://Tools/rider_passive_baseline.gd -- <out_dir> [group ...]
## groups: settle disturb release motion long cost sensitivity (default: all but sensitivity). Writes <run>_series.csv, <run>_segments.csv, summary_<group>.csv.
## All forces/torques are solver accumulators of the last step (impulse / dt); contact values are per-collider sums.

const Fixture = preload("res://Tools/rider_passive_fixture.gd")
const RiderSpec = preload("res://Simulation/Rider/rider_spec.gd")

const EVENT_T: float = 6.0
const END_T: float = 14.0
## [solver_iterations, Hz]; a run of all of them exceeds 300 s of wall time.
var _sensitivity_cases: Array = [[10, 120.0], [20, 120.0], [40, 120.0], [80, 120.0], [10, 240.0], [10, 480.0]]

var out_dir: String
var summaries: Array = []


func _initialize() -> void:
	var args: Array = Array(OS.get_cmdline_user_args())
	if args.has("sensitivity_hz"):
		_sensitivity_cases = [[10, 240.0], [10, 480.0]]
		args[args.find("sensitivity_hz")] = "sensitivity"
	if args.is_empty():
		push_error("output directory required")
		quit(2)
		return
	out_dir = args.pop_front()
	DirAccess.make_dir_recursive_absolute(out_dir)
	if args.is_empty():
		args = ["settle", "disturb", "release", "motion", "long", "cost"]
	for group in args:
		summaries = []
		call("_group_" + group)
		if not summaries.is_empty():
			_write_summary(group)
	quit()


func _group_settle() -> void:
	for mode in ["passive", "active", "muscle"]:
		_run("e1_settle_" + mode, mode, END_T)


func _group_disturb() -> void:
	# N s; chosen for a free-body velocity change of roughly 1 m/s.
	for d in [["torso", Vector3(20, 0, 0)], ["upper_arm_r", Vector3(2, 0, 0)], ["forearm_r", Vector3(0, 1.2, 0)], ["thigh_r", Vector3(10, 0, 0)]]:
		for mode in ["passive", "active"]:
			_run("e2_%s_%s" % [d[0], mode], mode, END_T, {"event": func(f): f.impulse(d[0], d[1])})


func _group_release() -> void:
	for mode in ["passive", "active"]:
		# A released foot still rests on its peg, so also push the right shank outwards, with and without the attachment.
		var push := func(f): f.impulse("shank_r", Vector3(6, 4, 0))
		_run("e4_footpush_attached_" + mode, mode, END_T, {"event": push})
		_run("e4_footpush_released_" + mode, mode, END_T, {"event": func(f):
			f.rider.foot_grips["right"].release("experiment")
			push.call(f)})
		_run("e3_hand_r_" + mode, mode, END_T, {"event": func(f): f.rider.grips["right"].release("experiment")})
		_run("e4_foot_r_" + mode, mode, END_T, {"event": func(f): f.rider.foot_grips["right"].release("experiment")})


## Smooth 0 -> 1 -> 0 pulse (value, and zero slope at both ends) over `span` seconds starting at EVENT_T.
static func _bump(t: float, span: float) -> float:
	var s: float = (t - EVENT_T) / span
	return 0.5 * (1.0 - cos(TAU * s)) if s > 0.0 and s < 1.0 else 0.0


## Distance travelled under the acceleration a(t) = peak * sin(TAU s) pulse: speeds up, slows down, ends at rest, displaced.
static func _travel(t: float, span: float, peak: float) -> float:
	var s: float = clampf((t - EVENT_T) / span, 0.0, 1.0)
	return peak * span * span * (s / TAU - sin(TAU * s) / (TAU * TAU))


func _group_motion() -> void:
	var motions: Array = [
		["pitch", func(t): return Transform3D(Basis(Vector3.RIGHT, deg_to_rad(6.0) * _bump(t, 1.5)), Vector3.ZERO)],
		["roll", func(t): return Transform3D(Basis(Vector3.BACK, deg_to_rad(15.0) * _bump(t, 2.0)), Vector3.ZERO)],
		["accel_long", func(t): return Transform3D(Basis.IDENTITY, Vector3(0, 0, -_travel(t, 2.0, 5.0)))],
		["accel_lat", func(t): return Transform3D(Basis.IDENTITY, Vector3(_travel(t, 2.0, 5.0), 0, 0))],
	]
	for m in motions:
		for mode in ["passive", "active"]:
			_run("e5_%s_%s" % [m[0], mode], mode, END_T, {"motion": m[1]})


func _group_long() -> void:
	_run("e6_long_passive", "passive", 300.0, {"every": 120})


## Numerical sensitivity (diagnostic only; production SimConfig defaults are not changed): 30 s passive settle.
func _group_sensitivity() -> void:
	for c in _sensitivity_cases:
		var f = Fixture.create("passive")
		f.world.config.solver_iterations = c[0]
		f.world.config.fixed_timestep = 1.0 / c[1]
		for i in int(30.0 * c[1]):
			f.step()
		var j: Dictionary = f.joint_report()
		var row: Dictionary = {"run": "it%d_hz%d" % [c[0], int(c[1])], "iterations": c[0], "hz": c[1], "E_J": f.kinetic() + f.potential(), "KE_J": f.kinetic()}
		for n in ["lumbar", "neck", "shoulder_r", "shoulder_l", "elbow_r", "elbow_l", "hip_r", "hip_l"]:
			row[n + "_angle"] = j[n].angle
			row[n + "_twist"] = j[n].twist
		for n in ["torso", "head", "pelvis"]:
			row[n + "_x_m"] = f.rider.bodies[n].position.x
		summaries.append(row)
		print(row)


func _group_cost() -> void:
	var full_world = load("res://Simulation/Core/sim_world.gd").new()
	load("res://Simulation/Motorcycle/motorcycle_builder.gd").build(load("res://Simulation/Motorcycle/motorcycle_prototype.gd").config_with_patches(), full_world)
	var cases: Array = [["motorcycle_only", func(): full_world.step()]]
	var fixtures: Array = []
	for mode in ["passive", "active", "muscle"]:
		var f = Fixture.create(mode)
		fixtures.append(f)
		cases.append(["supported_rider_" + mode, func(): f.step()])
	for c in cases:
		for i in 240:
			c[1].call()
		var start: int = Time.get_ticks_usec()
		for i in 1200:
			c[1].call()
		summaries.append({"run": c[0], "us_per_step": (Time.get_ticks_usec() - start) / 1200.0})
		print(summaries.back())


func _run(run_name: String, mode: String, duration: float, options: Dictionary = {}) -> void:
	var f = Fixture.create(mode)
	if options.has("motion"):
		f.set_support_motion(options.motion)
	var dt: float = f.world.config.fixed_timestep
	var every: int = options.get("every", 6)
	var steps: int = int(round(duration / dt))
	var event_step: int = int(round(EVENT_T / dt))
	var series: Array = []
	var segments: Array = []
	var start: Dictionary = f.local_positions()
	var energy: float = f.kinetic() + f.potential()
	var s: Dictionary = {"run": run_name, "mode": mode, "duration_s": duration, "providers": f.world.force_providers.size(), "E0_J": energy,
		"max_E_rise_step_J": 0.0, "max_E_J": energy, "max_anchor_m": 0.0, "max_limit_violation_rad": 0.0, "max_axis_error_rad": 0.0,
		"max_penetration_m": 0.0, "max_actuator_Nm": 0.0, "releases": "", "max_dev_m": 0.0}
	var tail: Array = []  # positions 2 s before the end, to measure residual motion
	for i in range(steps):
		if i == event_step and options.has("event"):
			options.event.call(f)
			energy = f.kinetic() + f.potential()
		if not f.step():
			s["fault"] = f.world.last_error
			break
		var ke: float = f.kinetic()
		var pe: float = f.potential()
		s.max_E_rise_step_J = maxf(s.max_E_rise_step_J, ke + pe - energy)
		energy = ke + pe
		s.max_E_J = maxf(s.max_E_J, energy)
		s.max_actuator_Nm = maxf(s.max_actuator_Nm, f.actuator_output())
		if i == steps - int(round(2.0 / dt)):
			tail = [f.local_positions()]
		if (i + 1) % every != 0:
			continue
		var t: float = f.world.simulation_time
		var joints: Dictionary = f.joint_report()
		var contacts: Dictionary = f.contact_report()
		var grips: Dictionary = f.grip_forces()
		var mom: Array = f.momentum()
		var com: Vector3 = f.rider.center_of_mass()
		var row: Dictionary = {"t": t, "KE": ke, "PE": pe, "E": ke + pe, "com_x": com.x, "com_y": com.y, "com_z": com.z,
			"P_x": mom[0].x, "P_y": mom[0].y, "P_z": mom[0].z, "L_x": mom[1].x, "L_y": mom[1].y, "L_z": mom[1].z,
			"actuator_Nm": f.actuator_output(), "penetration_m": contacts.penetration}
		for k in grips:
			row["grip_%s_N" % k] = grips[k]
		for k in ["ground", "chassis", "steering", "peg_r", "peg_l"]:
			var c: Array = contacts.get(k, [0, 0.0, 0.0])
			row[k + "_count"] = c[0]
			row[k + "_normal_N"] = c[1]
			row[k + "_friction_N"] = c[2]
		for n in joints:
			var j: Dictionary = joints[n]
			for k in ["angle", "twist", "rate", "force", "limit_torque"]:
				row["%s_%s" % [n, k]] = j[k]
			s.max_anchor_m = maxf(s.max_anchor_m, j.anchor)
			s.max_limit_violation_rad = maxf(s.max_limit_violation_rad, j.violation)
			s.max_axis_error_rad = maxf(s.max_axis_error_rad, j.axis_error)
		for muscle_joint in ["elbow_r"]:
			var a = f.rider.controller.actuators[muscle_joint] if f.rider.controller != null else null
			if mode == "muscle":
				row["muscle_flexor_activation"] = a.flexor.activation
				row["muscle_extensor_activation"] = a.extensor.activation
				row["muscle_couple_Nm"] = a.generalized_torque
		s.max_penetration_m = maxf(s.max_penetration_m, contacts.penetration)
		series.append(row)
		var positions: Dictionary = f.local_positions()
		var seg: Dictionary = {"t": t}
		for n in RiderSpec.BODY_NAMES:
			var p: Vector3 = f.rider.bodies[n].position
			var q: Quaternion = f.rider.bodies[n].orientation
			var w: Vector3 = f.rider.bodies[n].angular_velocity
			for pair in [["x", p.x], ["y", p.y], ["z", p.z], ["qx", q.x], ["qy", q.y], ["qz", q.z], ["qw", q.w], ["wx", w.x], ["wy", w.y], ["wz", w.z]]:
				seg["%s_%s" % [n, pair[0]]] = pair[1]
			s.max_dev_m = maxf(s.max_dev_m, (positions[n] - start[n]).length())
		segments.append(seg)
	var final: Dictionary = f.local_positions()
	var residual: float = 0.0
	var offset: float = 0.0
	for n in final:
		if not tail.is_empty():
			residual = maxf(residual, (final[n] - tail[0][n]).length())
		offset = maxf(offset, (final[n] - start[n]).length())
		s["end_" + n] = (final[n] - start[n]).length()
	s["end_dev_m"] = offset
	s["moved_last_2s_m"] = residual
	s["E_end_J"] = energy
	s["KE_end_J"] = f.kinetic()
	s["gripped_hands"] = f.rider.hands_gripped()
	s["attached_feet"] = f.rider.feet_attached()
	for side in ["right", "left"]:
		for g in [f.rider.grips[side], f.rider.foot_grips[side]]:
			if not g.gripped:
				s.releases += "%s:%s;" % [g.body_b.body_name, g.release_reason]
	summaries.append(s)
	_write_csv(run_name + "_series.csv", series)
	_write_csv(run_name + "_segments.csv", segments)
	print("%s dev max %.3f end %.3f moved2s %.4f E %.1f->%.1f rise %.4f anchor %.4f viol %.3f pen %.4f act %.1f %s" % [run_name, s.max_dev_m, s.end_dev_m,
		s.moved_last_2s_m, s.E0_J, s.E_end_J, s.max_E_rise_step_J, s.max_anchor_m, s.max_limit_violation_rad, s.max_penetration_m, s.max_actuator_Nm, s.releases])


func _write_csv(file_name: String, rows: Array) -> void:
	if rows.is_empty():
		return
	var file: FileAccess = FileAccess.open(out_dir.path_join(file_name), FileAccess.WRITE)
	var keys: Array = rows[0].keys()
	file.store_csv_line(PackedStringArray(keys))
	for row in rows:
		var line: PackedStringArray = PackedStringArray()
		for k in keys:
			line.append(str(row.get(k, "")))
		file.store_csv_line(line)


func _write_summary(group: String) -> void:
	_write_csv("summary_%s.csv" % group, summaries)
