extends SceneTree
## M3 Stage 3A.3 DIAGNOSTIC harness (measurement only; changes no production file or default).
##   godot --headless --path <project> --script res://Tools/rider_muscle_isolation.gd -- <experiments.json> <out_dir>
## experiments.json: {"name": {overrides}, ...}; keys and defaults are DEF below. One CSV (every step) + <name>.json per run.
const SimWorld = preload("res://Simulation/Core/sim_world.gd")
const Builder = preload("res://Simulation/Motorcycle/motorcycle_builder.gd")
const Prototype = preload("res://Simulation/Motorcycle/motorcycle_prototype.gd")
const Calibration = preload("res://Simulation/Motorcycle/front_wheel_calibration.gd")
const RiderBuilder = preload("res://Simulation/Rider/rider_builder.gd")
const RiderSpec = preload("res://Simulation/Rider/rider_spec.gd")
const ActuatorConfig = preload("res://Simulation/Rider/rider_actuator_config.gd")
const MuscleRig = preload("res://Tests/muscle_rig.gd")
const PdVariant = preload("res://Tools/rider_muscle_isolation_pd.gd")
const Variant_ = preload("res://Tools/rider_muscle_isolation_actuator.gd")

const DEF := {"env": "held", "muscles": "RL", "variant": true, "seconds": 6.0, "hz": 120.0, "iterations": 10, "freeze": "", "freeze_at": 2.0,
	"hold": 1, "hold_what": "", "replay": "", "release": false, "hand_load": [], "freeze_pd": [], "tau_up": 0.015,
	"tau_down": 0.05, "kd_scale": 0.25, "geom": {}, "clamp_c": {}, "clamp_hz": 0.0, "wrist": {}, "elbow_gains": [], "as_couple": false, "v0": 15.0, "gear": 2, "cmd": 0.0}

class HandLoad extends "res://Simulation/Core/sim_force_provider.gd":
	var items: Array = []  # [body, force]
	func involved_bodies() -> Array:
		return items.map(func(i): return i[0])
	func validate() -> PackedStringArray:
		return PackedStringArray()
	func apply_forces(_dt: float, _config) -> void:
		for i in items:
			i[0].apply_force_at_point(i[1], i[0].position)

class PdFreeze extends "res://Simulation/Core/sim_force_provider.gd":
	## Registered after the controller: replaces the named PD actuators' live torque with its mean before freeze_at.
	var list: Array = []  # actuators
	var at := 2.0
	var t := 0.0
	var sums: Dictionary = {}
	var n := 0
	func involved_bodies() -> Array:
		var out := []
		for a in list:
			out.append_array([a.body_parent, a.body_child])
		return out
	func validate() -> PackedStringArray:
		return PackedStringArray()
	func apply_forces(dt: float, _config) -> void:
		for a in list:
			if t >= at:
				var d: Vector3 = sums[a] / float(n) - a.torque
				a.body_child.apply_torque(d)
				a.body_parent.apply_torque(-d)
			elif t >= at - 0.25:
				sums[a] = sums.get(a, Vector3.ZERO) + a.torque
		if t < at and t >= at - 0.25:
			n += 1
		t += dt

var tapes: Dictionary = {}

func _initialize() -> void:
	var args := OS.get_cmdline_user_args()
	var exps: Dictionary = JSON.parse_string(FileAccess.get_file_as_string(args[0]))
	DirAccess.make_dir_recursive_absolute(args[1])
	for name in exps:
		var o: Dictionary = DEF.duplicate(true)
		for k in exps[name]:
			assert(o.has(k))
			o[k] = exps[name][k]
		_run(name, o, args[1])
	quit()

func _run(name: String, o: Dictionary, out: String) -> void:
	var world = SimWorld.new()
	world.config.fixed_timestep = 1.0 / float(o.hz)
	world.config.solver_iterations = int(o.iterations)
	var mc = Prototype.config_with_patches()
	Calibration.apply(mc, Calibration.load_offset())
	var bike = Builder.build(mc, world)
	var cfg = ActuatorConfig.new()
	cfg.experimental_muscle_elbow_r = String(o.muscles).contains("R")
	cfg.experimental_muscle_elbow_l = String(o.muscles).contains("L")
	var m = cfg.muscle_elbow_r_config()
	m.kd_scale = o.kd_scale
	for d in [m.flexor, m.extensor]:
		d["tau_activation"] = o.tau_up
		d["tau_deactivation"] = o.tau_down
	for key in o.geom:  # "extensor.insertion_offset": factor
		var p: PackedStringArray = String(key).split(".")
		var d: Dictionary = m.get(p[0])
		d[p[1]] = d[p[1]] * float(o.geom[key])
	var spec = RiderSpec.new()
	spec.actuator_config = cfg
	var rider = RiderBuilder.build(bike, spec)
	var c = rider.controller
	if o.variant:
		for jn in ["elbow_r", "elbow_l"]:
			var old = c.actuators[jn]
			if old.get("flexor") == null:
				continue
			var v = Variant_.new()
			for p in old.get_property_list():
				if p.usage & PROPERTY_USAGE_SCRIPT_VARIABLE:
					v.set(p.name, old.get(p.name))
			v.freeze = o.freeze
			v.freeze_at = o.freeze_at if o.freeze != "" else INF
			v.hold = int(o.hold)
			v.hold_what = o.hold_what
			v.as_couple = o.as_couple
			if o.replay != "":
				v.replay = tapes[o.replay][jn]
			c._ordered[c._ordered.find(old)] = v
			c.pose._actuators[c.pose._actuators.find(old)] = v
			c.actuators[jn] = v
	for jn in c.actuators.keys():  # every PD joint becomes the diagnostic PD (c = 1, world dt => identical to production)
		var old = c.actuators[jn]
		if old.get("flexor") != null or not o.variant:
			continue
		var v = PdVariant.new()
		for p in old.get_property_list():
			if p.usage & PROPERTY_USAGE_SCRIPT_VARIABLE:
				v.set(p.name, old.get(p.name))
		for group in o.clamp_c:
			if group == "all" or jn.begins_with(group):
				v.clamp_c = float(o.clamp_c[group])
		if jn.begins_with("wrist"):
			for key in o.wrist:
				v.set(key, o.wrist[key])
		if jn.begins_with("elbow") and not o.elbow_gains.is_empty():
			v.kp = float(o.elbow_gains[0])
			v.kd = float(o.elbow_gains[1])
			v.clamp_c = 1.0e9
		if o.clamp_hz > 0.0:
			v.clamp_dt = 1.0 / float(o.clamp_hz)
		c._ordered[c._ordered.find(old)] = v
		c.pose._actuators[c.pose._actuators.find(old)] = v
		c.actuators[jn] = v
	var bikes := [bike.chassis, bike.steering, bike.fork_slider, bike.swingarm, bike.front_wheel, bike.rear_wheel]
	if o.env == "held":
		MuscleRig.hold_motorcycle(world, bike, c)
	else:
		var fwd: Vector3 = bike.chassis.orientation * Vector3.FORWARD
		var right: Vector3 = bike.chassis.orientation * Vector3.RIGHT
		for b in bikes + rider.bodies.values():
			b.linear_velocity = fwd * float(o.v0)
		for w in [bike.front_wheel, bike.rear_wheel]:
			w.angular_velocity = -right * float(o.v0) / w.position.y
		var dr = bike.controls.drivetrain
		dr.set_gear(int(o.gear))
		dr.crank_rate = dr.effective_ratio() * dr.wheel_rate()
	if not o.freeze_pd.is_empty():
		var p := PdFreeze.new()
		p.at = o.freeze_at
		for jn in o.freeze_pd:
			p.list.append(c.actuators[jn])
		world.add_force_provider(p)
	if o.release:
		rider.release_grips()
	if not o.hand_load.is_empty():
		var h := HandLoad.new()
		h.items = [[rider.grips["right"].body_b, Vector3(o.hand_load[0], o.hand_load[1], o.hand_load[2])],
			[rider.grips["left"].body_b, Vector3(o.hand_load[3], o.hand_load[4], o.hand_load[5])]]
		world.add_force_provider(h)
	var header := ["step", "t", "speed", "accel", "pitch", "pitch_rate", "roll", "roll_rate", "steer", "steer_rate"]
	for s in ["r", "l"]:
		for k in ["angle", "rate", "target", "target_vel", "err", "vel_err", "tau_req", "tau_ach", "saturated", "net_force_err",
				"flex_cmd", "flex_act", "flex_N", "flex_len", "flex_vel", "flex_fl", "flex_fv", "flex_arm", "flex_Fx", "flex_Fy", "flex_Fz", "flex_Ox", "flex_Oy", "flex_Oz", "flex_Ix", "flex_Iy", "flex_Iz",
				"ext_cmd", "ext_act", "ext_N", "ext_len", "ext_vel", "ext_fl", "ext_fv", "ext_arm", "ext_Fx", "ext_Fy", "ext_Fz", "ext_Ox", "ext_Oy", "ext_Oz", "ext_Ix", "ext_Iy", "ext_Iz",
				"elbow_anchor_ns", "elbow_err_m", "sh_err", "sh_rate", "sh_anchor_ns", "sh_limit_ns", "sh_tau", "sh_err_m", "wr_err", "wr_rate", "wr_anchor_ns", "wr_limit_ns", "wr_tau",
				"wr_raw_tau", "wr_eff_kp", "wr_eff_kd", "wr_s", "wr_swing", "wr_twist", "wr_limit_on", "el_eff_kp", "el_eff_kd", "grip_Fx", "grip_Fy", "grip_Fz", "grip_rel_speed", "grip_err_m", "hand_x", "hand_y", "hand_z", "hand_speed"]:
			header.append(s + "_" + k)
	var csv := FileAccess.open("%s/%s.csv" % [out, name], FileAccess.WRITE)
	csv.store_line(",".join(header))
	var dt: float = world.config.fixed_timestep
	var prev: Vector3 = bike.chassis.linear_velocity
	var usec := 0
	var done := 0
	for i in int(round(float(o.seconds) / dt)):
		if o.cmd != 0.0 and i == int(1.0 / dt):
			for jn in ["elbow_r", "elbow_l"]:
				c.pose.transition_joint(jn, o.cmd, 0.1)
		var t0 := Time.get_ticks_usec()
		if not world.step():
			break
		usec += Time.get_ticks_usec() - t0
		done += 1
		var ch = bike.chassis
		var q: Quaternion = ch.orientation
		var fwd: Vector3 = q * Vector3.FORWARD
		var row := [i, (i + 1) * dt, ch.linear_velocity.length(), (ch.linear_velocity - prev).dot(fwd) / dt, asin(clampf(fwd.y, -1, 1)), ch.angular_velocity.dot(q * Vector3.RIGHT),
			asin(clampf((q * Vector3.RIGHT).y, -1, 1)), ch.angular_velocity.dot(fwd), bike.steering_joint.angle(), bike.steering_joint.angle_rate()]
		prev = ch.linear_velocity
		for s in ["r", "l"]:
			var a = c.actuators["elbow_" + s]
			var j = rider.joints["elbow_" + s]
			a.measure()
			var mus: bool = a.get("flexor") != null
			var var_: bool = mus and o.variant
			row.append_array([j.angle(), j.angle_rate(), a.target_angle, a.target_velocity, a.error_angle, a.target_velocity - j.angle_rate(),
				a.desired_torque if mus else a.torque_magnitude, a.generalized_torque if mus else a.torque_magnitude, int(a.saturated), a.net_force_err if var_ else 0.0])
			var k := 0
			for mm in ["flexor", "extensor"]:
				if mus:
					var u = a.get(mm)
					var ap: Array = a._held["out%d" % k] if var_ else [u.direction * u.tension, u.origin_world, u.insertion_world]
					row.append_array([u.command, u.pending_activation, u.tension, u.length, u.contraction_velocity, u.force_length, u.force_velocity, u.moment_arm])
					for v3 in ap:
						row.append_array([v3.x, v3.y, v3.z])
				else:
					row.append_array([0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0])
				k += 1
			row.append_array([_imp(j, 0, 3), j.linear_error().length()])
			for pre in ["shoulder_", "wrist_"]:
				var act = c.actuators[pre + s]
				var jj = rider.joints[pre + s]
				act.measure()
				row.append_array([act.error_magnitude, (jj.body_b.angular_velocity - jj.body_a.angular_velocity).length(), _imp(jj, 0, 3), _imp(jj, 3, jj.rows.size() - 3), act.torque_magnitude])
				if pre == "shoulder_":
					row.append(jj.linear_error().length())
			var w = c.actuators["wrist_" + s]
			var wj = rider.joints["wrist_" + s]
			var has: bool = w.get("raw_torque") != null
			var eg: Array = [a.effective_kp, a.effective_kd] if not mus else [a.kp, a.kd]
			row.append_array([w.raw_torque if has else 0.0, w.effective_kp, w.effective_kd, w.last_s if has else 0.0, wj.swing_angle(), wj.twist_angle(),
				1 if _imp(wj, 3, wj.rows.size() - 3) > 0.0 else 0, eg[0], eg[1]])
			var g = rider.grips["right" if s == "r" else "left"]
			var hand = g.body_b
			var F: Vector3 = g.accumulated_impulse_on_b() / dt if g.gripped else Vector3.ZERO
			row.append_array([F.x, F.y, F.z, (hand.velocity_at_point(g.world_anchor_b()) - g.body_a.velocity_at_point(g.world_anchor_a())).length() if g.gripped else 0.0,
				g.linear_error().length() if g.gripped else 0.0, hand.position.x, hand.position.y, hand.position.z, hand.linear_velocity.length()])
		assert(row.size() == header.size())
		csv.store_line(",".join(row.map(func(x): return String.num(x, 7))))
	var tp := {}
	for jn in ["elbow_r", "elbow_l"]:
		if o.variant and c.actuators[jn].get("flexor") != null:
			tp[jn] = c.actuators[jn].tape
	tapes[name] = tp
	var gains := {}
	for jn in ["shoulder_r", "wrist_r", "elbow_r", "lumbar", "neck"]:
		if c.actuators.has(jn):
			var a = c.actuators[jn]
			gains[jn] = {"kp": a.kp, "kd": a.kd, "eff_kp": a.get("effective_kp"), "eff_kd": a.get("effective_kd")}
	var meta := {"name": name, "options": o, "steps_done": done, "us_per_step": float(usec) / maxi(done, 1), "static_mem": OS.get_static_memory_usage(),
		"engine": Engine.get_version_info()["string"], "gains_last_step": gains, "joints": rider.joints.keys()}
	FileAccess.open("%s/%s.json" % [out, name], FileAccess.WRITE).store_string(JSON.stringify(meta, " "))
	print("done ", name, " ", done)

func _imp(j, first: int, n: int) -> float:
	var s := 0.0
	for k in n:
		s += pow(j.rows[first + k].accumulated_impulse, 2)
	return sqrt(s)
