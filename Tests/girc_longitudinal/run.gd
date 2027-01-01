extends SceneTree
## Longitudinal scenarios (tool). Args: name front_torque rear_torque front_ramp rear_ramp [csv]
const Rig = preload("res://Tests/prediction_rig.gd")
const Source = preload("res://Simulation/Rider/girc/rider_pose_source.gd")
const DT: float = 1.0 / 120.0


## [throttle target, front brake, rear brake] at time t (request at 2 s).
static func command(name: String, t: float) -> Array:
	var on: bool = t >= 2.0 and t < 4.0
	match name:
		"both": return [0.0, 1.0 if on else 0.0, 1.0 if on else 0.0]
		"half": return [0.0, 0.5 if on else 0.0, 0.5 if on else 0.0]
		"front": return [0.0, 1.0 if on else 0.0, 0.0]
		"rear": return [0.0, 0.0, 1.0 if on else 0.0]
		"step": return [0.0, (0.4 if t < 3.0 else 1.0) if on else 0.0, (0.4 if t < 3.0 else 1.0) if on else 0.0]
		"throttle": return [1.0 if on else 0.0, 0.0, 0.0]
		"partial_full": return _brake((0.4 if t < 2.8 else 1.0) if on else 0.0)
		"full_partial": return _brake((1.0 if t < 2.8 else 0.4) if on else 0.0)
		"repeat": return _brake(1.0 if on and fmod(t - 2.0, 0.6) < 0.3 else 0.0)
		"throttle_brake": return [1.0 if t >= 2.0 and t < 3.5 else 0.0, 1.0 if t >= 3.5 and t < 5.0 else 0.0, 1.0 if t >= 3.5 and t < 5.0 else 0.0]
		"partial_throttle": return [1.0 if t >= 3.5 and t < 5.0 else 0.0, 0.4 if t >= 2.0 and t < 3.5 else 0.0, 0.4 if t >= 2.0 and t < 3.5 else 0.0]
		"alternate": return [1.0 if on and fmod(t - 2.0, 1.0) >= 0.5 else 0.0, 1.0 if on and fmod(t - 2.0, 1.0) < 0.5 else 0.0, 1.0 if on and fmod(t - 2.0, 1.0) < 0.5 else 0.0]
		"brake_throttle": return [1.0 if t >= 4.0 and t < 6.0 else 0.0, 1.0 if on else 0.0, 1.0 if on else 0.0]
	return [0.0, 0.0, 0.0]


static func ride(cfg: Dictionary) -> Dictionary:
	var drive: bool = cfg.name.contains("throttle") or cfg.name == "alternate"
	var rig = Rig.new(cfg.get("speed", 20.0), 2 if drive else 0)
	var source = Source.install(rig.rider)
	source.set_mode(Source.Mode.GIRC_LIVE)
	source.set_steering_mode(Source.SteeringMode.LIVE)
	source.set_longitudinal(cfg.get("longitudinal", Source.Longitudinal.PREDICTIVE))
	source.recording = true
	source.neutral_posture = cfg.get("neutral", false)
	for key in ["lead", "prep_share"]:
		if cfg.has(key):
			source.anticipator.set(key, cfg[key])
	for key in ["long_omega", "long_rate", "long_accel"]:
		if cfg.has(key):
			source.generator.set(key, cfg[key])
	var s = rig.bike.controls.spec
	s.max_front_brake_torque = cfg.get("tf", 250.0)
	s.max_rear_brake_torque = cfg.get("tr", 150.0)
	s.front_brake_ramp_time = cfg.get("rf", 0.15)
	s.rear_brake_ramp_time = cfg.get("rr", 0.15)
	var throttle: float = 0.0
	var fault: bool = false
	for i in roundi(cfg.get("seconds", 7.0) / DT):
		var c: Array = command(cfg.name, i * DT)
		throttle = minf(c[0], throttle + 2.5 * DT) if c[0] > throttle else maxf(c[0], throttle - 8.0 * DT)
		rig.bike.controls.set_throttle_request(c[0], 2.5, 8.0)
		rig.bike.controls.set_inputs(throttle, 0.0, 0.0, 0.0, c[1], c[2])
		if not rig.world.step():
			fault = true
			break
	return {"rows": source.rows, "source": source, "rig": rig, "fault": fault}


static func _brake(level: float) -> Array:
	return [0.0, level, level]


## Times after the 2 s request (s) at which things happen, and the peaks during the request.
static func summary(r: Dictionary) -> Dictionary:
	var rows: Array = r.rows
	var base: Dictionary = rows[235]
	var out := {"t_brace": -1.0, "t_decel": -1.0, "t_reactive": -1.0, "peak_accel": 0.0, "peak_z": 0.0, "com_fwd": 0.0, "com_back": 0.0, "sat": 0}
	for i in range(240, rows.size()):
		var row: Dictionary = rows[i]
		var t: float = (i - 240) * DT
		var change: float = absf(row.combined_brace - base.combined_brace) + absf(row.combined_z - base.combined_z) / 0.08
		if out.t_brace < 0.0 and change > 0.03:
			out.t_brace = t
		if out.t_reactive < 0.0 and absf(row.reactive_brace - base.reactive_brace) > 0.03:
			out.t_reactive = t
		if out.t_decel < 0.0 and absf(row.accel_forward - base.accel_forward) > 1.0:
			out.t_decel = t
		if t < 2.0:
			out.peak_accel = row.accel_forward if absf(row.accel_forward) > absf(out.peak_accel) else out.peak_accel
			out.peak_z = row.combined_z if absf(row.combined_z) > absf(out.peak_z) else out.peak_z
			out.com_fwd = minf(out.com_fwd, row.com_z - base.com_z)
			out.com_back = maxf(out.com_back, row.com_z - base.com_z)
		for n in ["shoulder_r", "elbow_r", "wrist_r", "shoulder_l", "elbow_l", "wrist_l"]:
			out.sat += 1 if row[n + "_saturated"] else 0
	return out


func _initialize() -> void:
	var a: PackedStringArray = OS.get_cmdline_user_args()
	for mode in [Source.Longitudinal.REACTIVE, Source.Longitudinal.PREDICTIVE]:
		var cfg := {"name": a[0], "tf": float(a[1]), "tr": float(a[2]), "rf": float(a[3]), "rr": float(a[4]), "longitudinal": mode}
		var r: Dictionary = ride(cfg)
		var s: Dictionary = summary(r)
		print("%-14s %3s/%3s ramp %s/%s %-10s brace@%6.3f reactive@%6.3f accel@%6.3f | peak a %+6.2f z %+.3f | COM fwd %+.3f back %+.3f | sat %d%s" % [
			a[0], a[1], a[2], a[3], a[4], Source.LONGITUDINAL_NAMES[mode], s.t_brace, s.t_reactive, s.t_decel, s.peak_accel, s.peak_z, s.com_fwd, s.com_back, s.sat, " FAULT" if r.fault else ""])
		if a.size() > 5:
			r.source.export_csv("%s_%s.csv" % [a[5], Source.LONGITUDINAL_NAMES[mode]])
	quit()
