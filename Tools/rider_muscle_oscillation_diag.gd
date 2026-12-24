extends SceneTree
## M3 Stage 3A.2 diagnostic (measurement only, not a test; changes no production behaviour).
##   godot --headless --path <project> --script res://Tools/rider_muscle_oscillation_diag.gd -- --out=<dir> [key=value ...]
## Writes one CSV per run (every fixed step, SI units, radians, N, N m, impulses N s) and runs.json metadata.
## Environments: held (motorcycle static), held_decel (held + inertial force m*d forward on each rider body from t = 1 s: the
## bike-frame equivalent of a translational deceleration d, no new constraint), free_rest, free_throttle_off (real drivetrain,
## gear `gear`, initial speed `v0`, throttle 0 = engine braking). Muscle sets: none, R, L, RL.
## Variant arguments (diagnostic only): kd_scale, tau_up, tau_down, dt_hz, iterations, decel, v0, gear, seconds, cmd (elbow target,
## both elbows, +cmd at 1 s and -cmd at 3 s), release=1 (hands released at t = 0: coupling isolation).

const SimWorld = preload("res://Simulation/Core/sim_world.gd")
const Builder = preload("res://Simulation/Motorcycle/motorcycle_builder.gd")
const Prototype = preload("res://Simulation/Motorcycle/motorcycle_prototype.gd")
const Calibration = preload("res://Simulation/Motorcycle/front_wheel_calibration.gd")
const RiderBuilder = preload("res://Simulation/Rider/rider_builder.gd")
const RiderSpec = preload("res://Simulation/Rider/rider_spec.gd")
const ActuatorConfig = preload("res://Simulation/Rider/rider_actuator_config.gd")
const MuscleRig = preload("res://Tests/muscle_rig.gd")
const Provider = preload("res://Simulation/Core/sim_force_provider.gd")

class InertialLoad extends "res://Simulation/Core/sim_force_provider.gd":
	var bodies: Array = []
	var decel := 0.0
	var forward := Vector3.FORWARD
	var time := 0.0
	var current := 0.0
	func involved_bodies() -> Array:
		return bodies
	func validate() -> PackedStringArray:
		return PackedStringArray()
	func apply_forces(dt: float, _config) -> void:
		current = decel * clampf((time - 1.0) / 0.2, 0.0, 1.0)
		for b in bodies:
			if not b.is_static():
				b.apply_force_at_point(forward * current / b.inverse_mass, b.position)
		time += dt

var opt := {"out": "/tmp/diag", "kd_scale": 0.25, "tau_up": 0.015, "tau_down": 0.05, "dt_hz": 120.0, "iterations": 10,
	"decel": 2.0, "v0": 15.0, "gear": 2, "seconds": 6.0, "cmd": 0.0, "release": 0, "envs": "held,held_decel,free_rest,free_throttle_off",
	"sets": "none,R,L,RL", "tag": "base", "log": 1}

func _initialize() -> void:
	for a in OS.get_cmdline_user_args():
		var kv := a.trim_prefix("--").split("=")
		if not opt.has(kv[0]):
			push_error("unknown option " + kv[0]); quit(2); return
		opt[kv[0]] = kv[1] if typeof(opt[kv[0]]) == TYPE_STRING else float(kv[1])
	DirAccess.make_dir_recursive_absolute(opt.out)
	var meta := []
	for env in String(opt.envs).split(","):
		for s in String(opt.sets).split(","):
			meta.append(_run(env, s))
	var f := FileAccess.open("%s/runs_%s.json" % [opt.out, opt.tag], FileAccess.WRITE)
	f.store_string(JSON.stringify({"engine": Engine.get_version_info()["string"], "options": opt, "runs": meta}, "  "))
	quit()

func _run(env: String, muscles: String) -> Dictionary:
	var world = SimWorld.new()
	world.config.fixed_timestep = 1.0 / float(opt.dt_hz)
	world.config.solver_iterations = int(opt.iterations)
	var mc = Prototype.config_with_patches()
	Calibration.apply(mc, Calibration.load_offset())
	var bike = Builder.build(mc, world)
	var cfg = ActuatorConfig.new()
	cfg.experimental_muscle_elbow_r = muscles.contains("R")
	cfg.experimental_muscle_elbow_l = muscles.contains("L")
	var m = cfg.muscle_elbow_r_config()
	m.kd_scale = opt.kd_scale
	for d in [m.flexor, m.extensor]:
		d["tau_activation"] = opt.tau_up
		d["tau_deactivation"] = opt.tau_down
	var spec = RiderSpec.new()
	spec.actuator_config = cfg
	var rider = RiderBuilder.build(bike, spec)
	var c = rider.controller
	var load_p: InertialLoad = null
	var bike_bodies := [bike.chassis, bike.steering, bike.fork_slider, bike.swingarm, bike.front_wheel, bike.rear_wheel]
	if env.begins_with("held"):
		MuscleRig.hold_motorcycle(world, bike, c)
		if env == "held_decel":
			load_p = InertialLoad.new()
			load_p.bodies = rider.bodies.values()
			load_p.decel = opt.decel
			load_p.forward = bike.chassis.orientation * Vector3.FORWARD
			world.add_force_provider(load_p)
	elif env == "free_throttle_off":
		var fwd: Vector3 = bike.chassis.orientation * Vector3.FORWARD
		var right: Vector3 = bike.chassis.orientation * Vector3.RIGHT
		for b in bike_bodies + rider.bodies.values():
			b.linear_velocity = fwd * float(opt.v0)
		for w in [bike.front_wheel, bike.rear_wheel]:
			w.angular_velocity = -right * float(opt.v0) / w.position.y
		var dr = bike.controls.drivetrain
		dr.set_gear(int(opt.gear))
		dr.crank_rate = dr.effective_ratio() * dr.wheel_rate()
	if opt.release == 1:
		rider.release_grips()
	var header := ["t", "speed", "accel", "pitch", "pitch_rate", "roll", "roll_rate", "steer", "steer_rate", "load_decel"]
	for side in ["r", "l"]:
		for k in ["angle", "rate", "target", "target_vel", "err", "tau_req", "tau_ach", "anchor_ns", "axis_nms", "limit_nms", "anchor_m",
				"flex_cmd", "flex_act", "flex_N", "flex_len", "flex_vel", "flex_fl", "flex_fv", "flex_arm",
				"ext_cmd", "ext_act", "ext_N", "ext_len", "ext_vel", "ext_fl", "ext_fv", "ext_arm",
				"sh_err", "sh_rate", "sh_anchor_ns", "sh_limit_nms", "grip_ns", "grip_rel_speed", "grip_err_m", "gripped"]:
			header.append(side + "_" + k)
	var name := "%s_%s_%s" % [opt.tag, env, muscles]
	var csv: FileAccess = FileAccess.open("%s/%s.csv" % [opt.out, name], FileAccess.WRITE) if opt.log == 1 else null
	if csv: csv.store_line(",".join(header))
	var dt: float = world.config.fixed_timestep
	var prev_v: Vector3 = bike.chassis.linear_velocity
	var ok := true
	var usec := 0
	var steps := int(float(opt.seconds) / dt)
	for i in steps:
		var t: float = i * dt
		if opt.cmd != 0.0 and (i == int(1.0 / dt) or i == int(3.0 / dt)):
			for j in ["elbow_r", "elbow_l"]:
				c.pose.transition_joint(j, opt.cmd if t < 2.0 else -opt.cmd, 0.1)
		var t0 := Time.get_ticks_usec()
		ok = world.step()
		usec += Time.get_ticks_usec() - t0
		if not ok: break
		if csv == null: continue
		var ch = bike.chassis
		var q: Quaternion = ch.orientation
		var v: Vector3 = ch.linear_velocity
		var fwd: Vector3 = q * Vector3.FORWARD
		var st = bike.steering_joint
		var row := [t + dt, v.length(), (v - prev_v).dot(fwd) / dt, asin(clampf(fwd.y, -1, 1)), ch.angular_velocity.dot(q * Vector3.RIGHT),
			asin(clampf((q * Vector3.RIGHT).y, -1, 1)), ch.angular_velocity.dot(fwd), st.angle(), st.angle_rate(), load_p.current if load_p else 0.0]
		prev_v = v
		for side in ["r", "l"]:
			var a = c.actuators["elbow_" + side]
			var j = rider.joints["elbow_" + side]
			a.measure()
			var is_m: bool = a.get("flexor") != null
			row.append_array([j.angle(), j.angle_rate(), a.target_angle, a.target_velocity, a.error_angle,
				a.desired_torque if is_m else 0.0, a.generalized_torque if is_m else a.torque_magnitude,
				_imp(j, 0, 3), _imp(j, j.ROW_AXIS_P, 2), maxf(absf(j.lower_limit_impulse()), absf(j.upper_limit_impulse())), j.linear_error().length()])
			for mm in (["flexor", "extensor"]):
				if is_m:
					var u = a.get(mm)
					row.append_array([u.command, u.pending_activation, u.tension, u.length, u.contraction_velocity, u.force_length, u.force_velocity, u.moment_arm])
				else:
					row.append_array([0, 0, 0, 0, 0, 0, 0, 0])
			var sh = c.actuators["shoulder_" + side]
			sh.measure()
			var sj = rider.joints["shoulder_" + side]
			var g = rider.grips["right" if side == "r" else "left"]
			var pa: Vector3 = g.world_anchor_a()
			var pb: Vector3 = g.world_anchor_b()
			row.append_array([sh.error_magnitude, (sj.body_b.angular_velocity - sj.body_a.angular_velocity).length(), _imp(sj, 0, 3), _imp(sj, 3, 1),
				_imp(g, 0, 3) if g.gripped else 0.0, (g.body_b.velocity_at_point(pb) - g.body_a.velocity_at_point(pa)).length() if g.gripped else 0.0,
				g.linear_error().length() if g.gripped else 0.0, 1 if g.gripped else 0])
		csv.store_line(",".join(row.map(func(x): return String.num(x, 7))))
	return {"name": name, "env": env, "muscles": muscles, "steps_ok": ok, "steps": steps, "dt": dt, "us_per_step": float(usec) / steps,
		"rider_mass": rider.total_mass(), "gear": int(opt.gear) if env == "free_throttle_off" else 0}

func _imp(joint, first: int, n: int) -> float:
	var s := 0.0
	for k in n:
		s += pow(joint.rows[first + k].accumulated_impulse, 2)
	return sqrt(s)
