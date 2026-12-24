extends SceneTree
## Elbow flare diagnostic (measurement only, not a test). Both elbows, motorcycle held, a forward inertial load on the rider as a braking stand-in.
##   godot --headless --path . --script res://Tools/rider_muscle_flare.gd -- [key=value ...]
## musc=0 PD elbows; forces=1 restores the former endpoint forces (use with kds=0.25 for the former behaviour); decel (m/s^2); kds (< 0 = config);
## hz; it (solver iterations); free=1 rolling motorcycle at 20 m/s in gear 2, throttle closed; rel=1 hands released; t0, t1 measurement window (s).
## flare_pp = peak-to-peak elbow_r position along the motorcycle's initial right axis. |dw|*dt = velocity kick from the accumulated torque, before the solve.
const SimWorld = preload("res://Simulation/Core/sim_world.gd")
const Builder = preload("res://Simulation/Motorcycle/motorcycle_builder.gd")
const Prototype = preload("res://Simulation/Motorcycle/motorcycle_prototype.gd")
const Calibration = preload("res://Simulation/Motorcycle/front_wheel_calibration.gd")
const RiderBuilder = preload("res://Simulation/Rider/rider_builder.gd")
const RiderSpec = preload("res://Simulation/Rider/rider_spec.gd")
const Cfg = preload("res://Simulation/Rider/rider_actuator_config.gd")
const Rig = preload("res://Tests/muscle_rig.gd")
const Diag = preload("res://Tools/rider_muscle_isolation_actuator.gd")

class Load extends "res://Simulation/Core/sim_force_provider.gd":
	var bodies: Array = []
	var decel := 0.0
	var fwd := Vector3.FORWARD
	var t := 0.0
	var probe: Array = []
	var peak := [0.0, 0.0]
	func involved_bodies() -> Array: return bodies
	func validate() -> PackedStringArray: return PackedStringArray()
	func apply_forces(dt: float, _c) -> void:
		if t > 2.0:
			for k in probe.size():
				var p = probe[k]
				peak[k] = maxf(peak[k], (p.inverse_inertia_world * p.torque_accumulator).length() * dt * dt)
		for b in bodies:
			b.apply_force(fwd * decel * clampf((t - 0.5) / 0.2, 0.0, 1.0) / b.inverse_mass)
		t += dt

func _initialize() -> void:
	var o := {"musc":1,"forces":0,"it":10,"hz":120,"decel":5.0,"kds":-1.0,"kps":1.0,"tu":0.015,"td":0.05,"pdkp":-1.0,"pdkd":-1.0,"name":"x","free":0,"rel":0,"t1":5.0,"t0":2.0}
	for a in OS.get_cmdline_user_args():
		var kv := a.split("=")
		o[kv[0]] = kv[1] if kv[0] == "name" else float(kv[1])
	var w = SimWorld.new()
	w.config.fixed_timestep = 1.0 / o.hz
	w.config.solver_iterations = int(o.it)
	var mc = Prototype.config_with_patches()
	Calibration.apply(mc, Calibration.load_offset())
	var bike = Builder.build(mc, w)
	var cfg = Cfg.new()
	cfg.experimental_muscle_elbow_r = o.musc > 0
	cfg.experimental_muscle_elbow_l = o.musc > 0
	var m = cfg.muscle_elbow_r_config()
	if o.kds >= 0: m.kd_scale = o.kds
	m.kp_scale = o.kps
	for d in [m.flexor, m.extensor]:
		d.tau_activation = o.tu
		d.tau_deactivation = o.td
	if o.pdkp >= 0:
		cfg.overrides = {"elbow_r": {"kp": o.pdkp, "kd": o.pdkd, "stability_scale": 100.0}, "elbow_l": {"kp": o.pdkp, "kd": o.pdkd, "stability_scale": 100.0}}
	var spec = RiderSpec.new()
	spec.actuator_config = cfg
	var rider = RiderBuilder.build(bike, spec)
	var c = rider.controller
	if o.free > 0:
		var fw: Vector3 = bike.chassis.orientation * Vector3.FORWARD
		var rt: Vector3 = bike.chassis.orientation * Vector3.RIGHT
		for b in [bike.chassis, bike.steering, bike.fork_slider, bike.swingarm, bike.front_wheel, bike.rear_wheel] + rider.bodies.values():
			b.linear_velocity = fw * 20.0
		for wh in [bike.front_wheel, bike.rear_wheel]:
			wh.angular_velocity = -rt * 20.0 / wh.position.y
		var dr0 = bike.controls.drivetrain
		dr0.set_gear(2)
		dr0.crank_rate = dr0.effective_ratio() * dr0.wheel_rate()
		o.decel = 0.0
	else:
		Rig.hold_motorcycle(w, bike, c)
	if o.rel > 0: rider.release_grips()
	var l := Load.new()
	l.bodies = rider.bodies.values()
	l.decel = o.decel
	l.probe = [rider.joints["elbow_r"].body_a, rider.joints["elbow_r"].body_b]
	l.fwd = bike.chassis.orientation * Vector3.FORWARD
	w.add_force_provider(l)
	if o.forces > 0:
		for n in ["elbow_r", "elbow_l"]:
			var old = c.actuators[n]
			var f = Diag.new()
			for p in ["joint_name","joint","body_parent","body_child","flexor","extensor","kp","kd","max_torque","limit_margin","recruitment_lambda","min_moment_arm","min_torque_capacity","target_angle"]:
				f.set(p, old.get(p))
			f.as_couple = false
			var i: int = c._ordered.find(old)
			c._ordered[i] = f
			c.pose._actuators[i] = f
			c.actuators[n] = f
	var j = rider.joints["elbow_r"]
	var s := {"ang": [], "rate": [], "ext": [], "flx": [], "F": 0.0, "arm": [], "anch": 0.0, "sh": [], "grip": [], "cross": 0}
	var lat: Array = []
	var rt0: Vector3 = bike.chassis.orientation * Vector3.RIGHT
	var vmax := 0.0
	var onoff := 0
	for i in int(o.t1 * o.hz):
		w.step()
		if i < o.t0 * o.hz: continue
		var a = c.actuators["elbow_r"]
		s.ang.append(j.angle())
		lat.append(j.world_anchor_a().dot(rt0))
		vmax = maxf(vmax, absf(j.angle_rate()))
		if o.musc > 0 and (a.extensor.tension > 50.0 or a.flexor.tension > 50.0): onoff += 1
		s.rate.append(j.angle_rate())
		s.anch = maxf(s.anch, j.linear_error().length())
		var sh = c.actuators["shoulder_r"]
		sh.measure()
		s.sh.append(sh.error_magnitude)
		s.grip.append(rider.grips["right"].last_force)
		if o.musc > 0:
			s.ext.append(a.extensor.tension)
			s.flx.append(a.flexor.tension)
			s.arm.append(a.extensor.moment_arm)
	var mean := func(v: Array) -> float:
		var t := 0.0
		for x in v: t += x
		return t / maxi(1, v.size())
	var mu: float = mean.call(s.ang)
	var sq := 0.0
	var zc := 0
	var dr := 0.0
	for k in s.ang.size():
		sq += pow(s.ang[k] - mu, 2)
		if k > 0:
			dr += absf(s.rate[k] - s.rate[k-1])
			if (s.ang[k] - mu) * (s.ang[k-1] - mu) < 0: zc += 1
	var mx := func(v: Array) -> float: return v.max() if v.size() else 0.0
	print("%s  torque kick |dw|*dt: upper arm %.2f rad, forearm %.2f rad" % [o.name, l.peak[0], l.peak[1]])
	print("%-22s ang_mean %6.3f rms %.4f pp %.3f ~%4.1f Hz |drate| %.2f | ext mean %5.0f max %5.0f flx max %5.0f arm %.4f | sh_err %.3f grip %4.0f N hands %d | flare_pp %4.1f mm  peak rate %.2f" % [o.name, mu, sqrt(sq/s.ang.size()), s.ang.max()-s.ang.min(), zc/(2.0*(o.t1-o.t0)), dr/(s.ang.size()-1), mean.call(s.ext), mx.call(s.ext), mx.call(s.flx), mean.call(s.arm), mean.call(s.sh), mean.call(s.grip), rider.hands_gripped(), 1000.0*(lat.max()-lat.min()), vmax])
	quit()
