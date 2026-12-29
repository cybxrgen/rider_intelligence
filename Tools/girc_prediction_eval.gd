extends SceneTree
## GIRC Stage 2 prediction measurement. PROTOCOL (written before the first run):
##  * Manoeuvres: Tests/prediction_scenarios.gd. Time constants are chosen on tuning() only (pooled RMS over the groups and
##    horizons of that signal); every reported number is from held_out().
##  * Horizons: RiderPrediction.HORIZONS. A forecast is made every 6th step inside each manoeuvre's window.
##  * Error = predicted - observed at t + h. Observed: rear contact, speed, roll, pitch, steering at that step; long accel
##    and yaw rate are centred 0.1 s means.
##  * Apparent gravity (Stage 2.1 correction), g - a_COM in chassis axes at the chassis COM, instantaneous, two tracks:
##    g_*      FILTERED (primary): a from the estimator's first-order filter, tau 0.03 s, on backward differences at
##             120 Hz (documented delay dt/2 + tau = 0.034 s). Truth at t + h and persistence (value at t) use the same signal.
##    g_*_raw  RAW diagnostic: the unfiltered backward difference, truth and persistence alike. The forecast is unchanged.
##  * Reported per group, signal and horizon: RMS, 95th percentile, maximum, and the RMS of PERSISTENCE (the present value
##    held; position: straight line at the present velocity; heading: unchanged). skill = 1 - rms / persistence rms.
##  * No pass threshold is set for planner use. A signal and horizon is only a CANDIDATE when skill > 0 in every group.
## Usage: -- record   (simulates, writes user://girc_logs/*.bin, resumable)     -- fit     -- report [held_out|held_out_lateral]

const Rig = preload("res://Tests/prediction_rig.gd")
const Scenarios = preload("res://Tests/prediction_scenarios.gd")
const Estimator = preload("res://Simulation/Rider/girc/motorcycle_state_estimator.gd")
const Predictor = preload("res://Simulation/Rider/girc/motorcycle_motion_predictor.gd")
const Prediction = preload("res://Simulation/Rider/girc/rider_prediction.gd")
const Motion = preload("res://Simulation/Rider/rider_motion_state.gd")
const Dynamic = preload("res://Simulation/Rider/girc/rider_dynamic_state.gd")

const DIR: String = "user://girc_logs"
const SIGNALS: Array = ["position", "speed", "long_accel", "heading", "yaw_rate", "roll", "roll_rate", "pitch", "steering", "g_long", "g_lat", "g_vert", "g_long_raw", "g_lat_raw", "g_vert_raw"]
const DYN: Array = ["time", "orientation", "roll", "pitch", "yaw", "angular_velocity", "linear_accel", "linear_accel_raw", "gravity", "steering_angle", "steering_rate", "confidence",
	"angular_accel", "front_susp_disp", "rear_susp_length", "front_contact", "rear_contact"]


func _initialize() -> void:
	var mode: String = OS.get_cmdline_user_args()[0] if not OS.get_cmdline_user_args().is_empty() else "report"
	DirAccess.make_dir_recursive_absolute(DIR)
	match mode:
		"record": _record()
		"fit": _fit()
		_: _report()
	quit(0)


func _cases(set_name: String) -> Array:
	match set_name:
		"tuning": return Scenarios.tuning()
		"held_out": return Scenarios.held_out()
	return Scenarios.held_out_lateral()


func _path(set_name: String, i: int) -> String:
	return "%s/%s_%02d.bin" % [DIR, set_name, i]


func _record() -> void:
	var started := Time.get_ticks_msec()
	for set_name in ["tuning", "held_out", "held_out_lateral"]:
		var cases: Array = _cases(set_name)
		for i in cases.size():
			if FileAccess.file_exists(_path(set_name, i)):
				continue
			if Time.get_ticks_msec() - started > 220000:
				print("time budget reached, run again")
				return
			var c: Dictionary = cases[i]
			var rig = Rig.new(c.speed, c.gear)
			var estimator = Estimator.new()
			estimator.accel_filter_tau = 0.03
			var log: Array = []
			_keep(log, rig, estimator)
			for step in roundi(c.run * 120.0):
				var u: Array = c.command.call(step / 120.0)
				rig.bike.controls.set_inputs(u[0], u[1], u[2])
				if not rig.world.step():
					break
				rig.record()
				_keep(log, rig, estimator)
			var file := FileAccess.open(_path(set_name, i), FileAccess.WRITE)
			file.store_var({"name": c.name, "group": c.group, "from": c.from, "to": c.to, "log": log})
	print("recording complete")


func _keep(log: Array, rig, estimator) -> void:
	var s = estimator.read(rig.bike, rig.rider)
	var dyn: Dictionary = {}
	for field in DYN:
		dyn[field] = s.get(field).duplicate() if field == "confidence" else s.get(field)
	var m = rig.log.back()
	var motion: Dictionary = {}
	for p in m.get_property_list():
		if p.usage & PROPERTY_USAGE_SCRIPT_VARIABLE:
			motion[p.name] = m.get(p.name)
	log.append([motion, dyn, rig.bike.chassis.position])


func _load(set_name: String) -> Array:
	var runs: Array = []
	for i in _cases(set_name).size():
		var run: Dictionary = FileAccess.open(_path(set_name, i), FileAccess.READ).get_var()
		var states: Array = []
		for entry in run.log:
			var m = Motion.new()
			for key in entry[0]:
				m.set(key, entry[0][key])
			var d = Dynamic.new()
			for key in entry[1]:
				d.set(key, entry[1][key])
			states.append([m, d, entry[2]])
		run.states = states
		runs.append(run)
	return runs


func _observed(states: Array, j: int) -> Dictionary:
	var m = states[j][0]
	var d = states[j][1]
	var yaw := 0.0
	var accel := 0.0
	var n := 0
	for i in range(maxi(j - 6, 1), mini(j + 7, states.size())):
		yaw += states[i][0].yaw_rate_raw
		accel += (states[i][0].velocity.length() - states[i - 1][0].velocity.length()) * 120.0
		n += 1
	var g: Vector3 = d.gravity - d.linear_accel
	var raw: Vector3 = d.gravity - d.linear_accel_raw
	return {"position": m.rear_contact, "speed": m.velocity.length(), "long_accel": accel / n, "heading": m.heading,
		"yaw_rate": yaw / n, "roll": d.roll,
		"roll_rate": Predictor.attitude_rates(d.orientation, d.angular_velocity).x, "pitch": d.pitch, "steering": d.steering_angle, "g_long": -g.z, "g_lat": g.x, "g_vert": -g.y,
		"g_long_raw": -raw.z, "g_lat_raw": raw.x, "g_vert_raw": -raw.y}


## {group: {signal: [per horizon [errors, persistence errors]]}}; also the same pooled under "all".
func _evaluate(runs: Array, predictor) -> Dictionary:
	var out: Dictionary = {}
	for run in runs:
		var states: Array = run.states
		predictor.reset()
		var first: int = roundi(run.from * 120.0)
		var last: int = roundi(run.to * 120.0)
		for k in states.size():
			var m = states[k][0]
			var d = states[k][1]
			var p = predictor.predict_motion(m, d)
			if k < first or k >= last or k % 6 != 0 or p.validity != 0:
				continue
			var measured: Vector3 = d.gravity - d.linear_accel
			var unfiltered: Vector3 = d.gravity - d.linear_accel_raw
			var held: Dictionary = {"speed": m.velocity.length(), "long_accel": m.long_accel if m.long_accel_reliable else 0.0,
				"yaw_rate": m.yaw_rate, "roll": d.roll,
				"roll_rate": Predictor.attitude_rates(d.orientation, d.angular_velocity).x, "pitch": d.pitch, "steering": d.steering_angle,
				"g_long": -measured.z, "g_lat": measured.x, "g_vert": -measured.y,
				"g_long_raw": -unfiltered.z, "g_lat_raw": unfiltered.x, "g_vert_raw": -unfiltered.y}
			for h in Prediction.HORIZONS.size():
				var t: float = Prediction.HORIZONS[h]
				var j: int = k + roundi(t * 120.0)
				if j >= states.size() - 6:
					continue
				var seen: Dictionary = _observed(states, j)
				for name in SIGNALS:
					var error: float
					var base: float
					if name == "position":
						if not p.is_valid("position", h):
							continue
						var e: Vector3 = p.values.position[h] - seen.position
						var b: Vector3 = m.rear_contact + m.velocity * t - seen.position
						error = Vector2(e.x, e.z).length()
						base = Vector2(b.x, b.z).length()
					elif name == "heading":
						var turned: float = m.heading.signed_angle_to(seen.heading, Vector3.UP)
						error = p.values.heading[h] - turned
						base = -turned
					elif name.begins_with("g_"):
						if not p.values.apparent_gravity[h].is_finite():
							continue
						var a: Vector3 = p.values.apparent_gravity[h]
						var value: float = -a.z if name.begins_with("g_long") else (a.x if name.begins_with("g_lat") else -a.y)
						error = value - seen[name]
						base = held[name] - seen[name]
					else:
						if not p.is_valid(name, h):
							continue
						error = p.values[name][h] - seen[name]
						base = held[name] - seen[name]
					for group in [run.group, "all"]:
						if not out.has(group):
							out[group] = {}
						if not out[group].has(name):
							var rows: Array = []
							for unused in Prediction.HORIZONS:
								rows.append([[], []])
							out[group][name] = rows
						out[group][name][h][0].append(absf(error))
						out[group][name][h][1].append(absf(base))
	return out


func _rms(values: Array) -> float:
	var sum := 0.0
	for v in values:
		sum += v * v
	return sqrt(sum / maxi(values.size(), 1))


func _fit() -> void:
	var runs: Array = _load("tuning")
	for tau in [0.0, 0.025, 0.05, 0.1, 0.2, 0.4, 0.8]:
		var predictor = Predictor.new()
		predictor.roll_tau = tau
		predictor.pitch_tau = tau
		predictor.steering_tau = tau
		var out: Dictionary = _evaluate(runs, predictor).all
		var line: String = "attitude tau %.3f:" % tau
		for name in ["roll", "pitch", "steering"]:
			var total := 0.0
			for h in out[name]:
				total += _rms(h[0])
			line += "  %s %.5f" % [name, total]
		print(line)
	for tau in [0.0, 0.025, 0.05, 0.1, 0.2, 0.4, 0.8]:
		var predictor = Predictor.new()
		predictor.residual_tau = tau
		var out: Dictionary = _evaluate(runs, predictor).all
		var total := 0.0
		for name in ["g_long", "g_lat", "g_vert"]:
			for h in out[name]:
				total += _rms(h[0])
		print("residual tau %.3f: g_app %.4f" % [tau, total])


func _report() -> void:
	var args: PackedStringArray = OS.get_cmdline_user_args()
	var set_name: String = args[1] if args.size() > 1 else "held_out"
	var target: String = "stage2_set_corrected" if set_name == "held_out" else set_name
	var out: Dictionary = _evaluate(_load(set_name), Predictor.new())
	var csv := "group,signal,horizon_s,n,rms,p95,max,persistence_rms,skill\n"
	for group in out:
		for name in SIGNALS:
			for h in Prediction.HORIZONS.size():
				var errors: Array = out[group][name][h][0]
				if errors.is_empty():
					continue
				errors.sort()
				var rms := _rms(errors)
				var base := _rms(out[group][name][h][1])
				csv += "%s,%s,%s,%d,%.5f,%.5f,%.5f,%.5f,%.3f\n" % [group, name, Prediction.HORIZONS[h], errors.size(), rms,
					errors[int(0.95 * (errors.size() - 1))], errors.back(), base, 1.0 - rms / base if base > 1.0e-9 else 0.0]
	FileAccess.open("res://Tests/girc_prediction/%s.csv" % target, FileAccess.WRITE).store_string(csv)
	print("candidates (skill > 0 in every group):")
	for name in SIGNALS:
		var line: String = "%-11s" % name
		for h in Prediction.HORIZONS.size():
			var worst := INF
			for group in out:
				if group != "all":
					worst = minf(worst, 1.0 - _rms(out[group][name][h][0]) / maxf(_rms(out[group][name][h][1]), 1.0e-9))
			line += "  %.2fs rms %.4f skill %+.2f%s" % [Prediction.HORIZONS[h], _rms(out.all[name][h][0]),
				1.0 - _rms(out.all[name][h][0]) / maxf(_rms(out.all[name][h][1]), 1.0e-9), "*" if worst > 0.0 else " "]
		print(line)
