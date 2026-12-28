extends "res://Tools/girc_prediction_eval.gd"
## GIRC Stage 2.1: lateral apparent gravity. Uses the recordings of girc_prediction_eval.gd (run its `record` first).
##  -- diagnose   reference point, error components and divergence, on the tuning and Stage 2 sets (never the new set)
##  -- candidates compares forecast candidates and their parameters on tuning() only
##  -- heldout    the frozen candidate on held_out_lateral()
## CRITERIA, written before the new set was evaluated. Primary track: filtered g_lat (tau 0.03 s), instantaneous.
## A horizon is proposed as useful only when, in EVERY group of held_out_lateral(): (1) skill over persistence > 0, and
## (2) absolute RMS <= 0.5 m/s^2 (about 0.05 g). Meeting both does not by itself make the signal planner-ready.

const GROUPS: Array = ["straight", "steady turn", "entry", "exit", "reversal", "slalom", "braking", "accelerating", "brake in turn"]
const STEPS: int = 120


func _initialize() -> void:
	var mode: String = OS.get_cmdline_user_args()[0] if not OS.get_cmdline_user_args().is_empty() else "diagnose"
	match mode:
		"diagnose": _diagnose()
		"candidates": _candidates()
		"heldout": _heldout()
	quit(0)


## Sample indices of a run at which forecasts are judged: [[k, {signal: values copy}, divergence, model0]]. model0 is the
## path model's lateral g_app at t = 0, recomputed here so that the replaced Stage 2 forecast can still be reconstructed
## (the predictor's residual_part.x now carries persistence).
func _forecasts(run: Dictionary) -> Array:
	var predictor = Predictor.new()
	var out: Array = []
	var states: Array = run.states
	for k in states.size():
		var p = predictor.predict_motion(states[k][0], states[k][1])
		if k < roundi(run.from * STEPS) or k >= roundi(run.to * STEPS) or k % 6 != 0 or p.validity != 0:
			continue
		var values: Dictionary = {}
		for name in p.values:
			values[name] = p.values[name].duplicate()
		var m = states[k][0]
		var d = states[k][1]
		var path = predictor.prediction
		var model: Array = predictor._load_at(d.orientation * d.gravity, d.yaw, d.pitch, d.roll, m,
			m.long_accel if path.acceleration_used else 0.0, m.velocity.length(), path.curvature, 0.0, path.sideslip)
		out.append([k, values, p.divergence, model[0].x + model[1].x])
	return out


func _add(table: Dictionary, key: String, value: float) -> void:
	if not table.has(key):
		table[key] = []
	table[key].append(value)


func _a_com(d, raw: bool = false) -> Vector3:
	return d.linear_accel_raw if raw else d.linear_accel


func _diagnose() -> void:
	for set_name in ["tuning", "held_out"]:
		var now: Dictionary = {}
		var future: Dictionary = {}
		var divergence: Dictionary = {}
		var parts: Dictionary = {}
		for run in _load(set_name):
			var states: Array = run.states
			var g: String = run.group
			for f in _forecasts(run):
				var k: int = f[0]
				var m = states[k][0]
				var d = states[k][1]
				# Present: chassis COM versus the chassis-fixed point at the rear contact (rigid body), lateral, chassis axes.
				var r: Vector3 = d.orientation.inverse() * (m.rear_contact - states[k][2])
				var w: Vector3 = d.angular_velocity
				var a_com: Vector3 = d.linear_accel
				var a_point: Vector3 = a_com + d.angular_accel.cross(r) + w.cross(w.cross(r))
				var direction: Vector3 = d.orientation.inverse() * m.velocity.normalized()
				var left: Vector3 = (d.orientation.inverse() * Vector3.UP.cross(m.velocity.normalized()))
				var a_path: Vector3 = left * (m.velocity.length() * m.yaw_rate) + direction * m.long_accel
				var sideslip: float = m.heading.signed_angle_to(m.velocity, Vector3.UP)
				var sideslip_rate: float = (states[k + 1][0].heading.signed_angle_to(states[k + 1][0].velocity, Vector3.UP)
					- states[k - 1][0].heading.signed_angle_to(states[k - 1][0].velocity, Vector3.UP)) * 0.5 * STEPS
				for pair in [["a_com", a_com.x], ["a_point", a_point.x], ["a_path_model", a_path.x],
						["transfer (com - point)", a_com.x - a_point.x], ["path (point - model)", a_point.x - a_path.x],
						["model at COM error", a_com.x - a_path.x], ["v * sideslip rate", m.velocity.length() * sideslip_rate],
						["roll deg", rad_to_deg(d.roll)], ["roll rate", m.lean_rate], ["sideslip deg", rad_to_deg(sideslip)],
						["steer deg", rad_to_deg(d.steering_angle)], ["steer rate", d.steering_rate]]:
					_add(now, "%s|%s" % [g, pair[0]], pair[1])
				# Future components at 0.5 s: predicted minus observed, lateral.
				var j: int = k + 60
				if j < states.size() - 6:
					var o = states[j][1]
					var att: float = f[1].gravity_part[2].x - o.gravity.x
					var inertial: float = f[1].inertial_part[2].x - (-o.linear_accel.x)
					var residual: float = ((d.gravity - d.linear_accel).x - f[3]) * exp(-0.5 / 0.2)
					var total: float = att + inertial + residual
					for pair in [["attitude", att], ["inertial", inertial], ["residual", residual], ["total", total],
							["persistence", (d.gravity - d.linear_accel).x - (o.gravity - o.linear_accel).x]]:
						_add(future, "%s|%s" % [g, pair[0]], pair[1])
					_add(parts, g + "|att", att)
					_add(parts, g + "|in", inertial)
				# Divergence contributions: the 0.25 s forecast in units of its scale.
				if k + 30 < states.size():
					var m2 = states[k + 30][0]
					var d2 = states[k + 30][1]
					var best := ""
					var top := 0.0
					for pair in [["speed", m2.velocity.length()], ["yaw_rate", m2.yaw_rate], ["roll", d2.roll], ["steering", d2.steering_angle]]:
						var e: float = absf(f[1][pair[0]][1] - pair[1]) / Predictor.SCALE[pair[0]]
						_add(divergence, "unit_" + pair[0], e)
						if e > top:
							top = e
							best = pair[0]
					_add(divergence, "max_" + best, 1.0)
				_add(divergence, g, f[2])
		print("\n=== %s: present, lateral RMS (m/s^2 unless stated) ===" % set_name)
		_table(now, ["a_com", "a_point", "a_path_model", "transfer (com - point)", "path (point - model)", "model at COM error",
			"v * sideslip rate", "roll deg", "roll rate", "sideslip deg", "steer deg", "steer rate"])
		print("=== %s: forecast error at 0.5 s by component, RMS ===" % set_name)
		_table(future, ["attitude", "inertial", "residual", "total", "persistence"])
		var line: String = "attitude/inertial error correlation:"
		for g in GROUPS:
			line += "  %s %.2f" % [g, _correlation(parts[g + "|att"], parts[g + "|in"])]
		print(line)
		print("=== %s: divergence D (median / p95 / share with trust < 0.5) ===" % set_name)
		var all: Array = []
		for g in GROUPS:
			var v: Array = divergence[g]
			all.append_array(v)
			_divergence_line(g, v)
		_divergence_line("all", all)
		for factor in [0.5, 2.0]:
			_divergence_line("all, scales x%.1f" % factor, all.map(func(x): return x / factor))
		for name in Predictor.SCALE:
			print("  %-9s rms %.2f units, largest of the four in %d forecasts" % [name, _rms(divergence["unit_" + name]),
				divergence.get("max_" + name, []).size()])


func _divergence_line(name: String, values: Array) -> void:
	var v: Array = values.duplicate()
	v.sort()
	var high := 0
	for x in v:
		high += 1 if x > 1.0 else 0
	print("  %-18s %.2f / %.2f / %.0f %%" % [name, v[v.size() / 2], v[int(0.95 * (v.size() - 1))], 100.0 * high / v.size()])


func _table(table: Dictionary, rows: Array) -> void:
	var header: String = "%-24s" % ""
	for g in GROUPS:
		header += " %8s" % g.left(8)
	print(header)
	for row in rows:
		var line: String = "%-24s" % row
		for g in GROUPS:
			line += " %8.3f" % _rms(table["%s|%s" % [g, row]])
		print(line)


func _correlation(a: Array, b: Array) -> float:
	var ma := 0.0
	var mb := 0.0
	for i in a.size():
		ma += a[i]
		mb += b[i]
	ma /= a.size()
	mb /= b.size()
	var ab := 0.0
	var aa := 0.0
	var bb := 0.0
	for i in a.size():
		ab += (a[i] - ma) * (b[i] - mb)
		aa += pow(a[i] - ma, 2)
		bb += pow(b[i] - mb, 2)
	return ab / sqrt(maxf(aa * bb, 1.0e-12))


## Per-run rows: {k, m, d, and per horizon the current forecast's lateral parts}. Plus the slow mean for "relaxation".
func _rows(run: Dictionary) -> Array:
	var out: Array = []
	var states: Array = run.states
	for f in _forecasts(run):
		var k: int = f[0]
		var d = states[k][1]
		var r: Vector3 = d.orientation.inverse() * (states[k][0].rear_contact - states[k][2])
		var transfer: float = (d.angular_accel.cross(r) + d.angular_velocity.cross(d.angular_velocity.cross(r))).x
		out.append([k, f[1], transfer, f[3]])
	return out


## Predicted filtered g_lat at horizon index h. `c` = [name, tau, tau_slow]; `series` = measured g_lat per step.
func _predict(c: Array, series: PackedFloat64Array, slow: PackedFloat64Array, rate: PackedFloat64Array, row: Array, h: int, gc0: float) -> float:
	var k: int = row[0]
	var v: Dictionary = row[1]
	var t: float = Prediction.HORIZONS[h]
	var now: float = series[k]
	var model0: float = row[3]
	var residual0: float = now - model0
	var model_t: float = v.gravity_part[h].x + v.inertial_part[h].x
	var tau: float = c[1]
	match c[0]:
		"current (Stage 2)": return model_t + residual0 * exp(-t / 0.2)
		"persistence": return now
		"model, residual held": return now + model_t - model0
		"attitude change only": return now + v.gravity_part[h].x - gc0
		"inertial change only": return now + v.inertial_part[h].x - (model0 - gc0)
		# Model inertia moved to the COM: a_com = a_point - (alpha x r + w x w x r), the present term dying with tau.
		"reference point": return model_t + row[2] * exp(-t / tau) + (residual0 - row[2]) * exp(-t / 0.2)
		"measured rate": return now + rate[k] * tau * (1.0 - exp(-t / tau))
		"relaxation": return slow[k] + (now - slow[k]) * exp(-t / tau)
	return NAN


func _lowpass(series: PackedFloat64Array, tau: float) -> PackedFloat64Array:
	var out := PackedFloat64Array()
	var x: float = 0.0
	var started := false
	for v in series:
		if is_finite(v):
			x = lerpf(x, v, 1.0 - exp(-1.0 / (STEPS * tau))) if started else v
			started = true
		out.append(x)
	return out


func _prepare(set_name: String) -> Array:
	var prepared: Array = []
	for run in _load(set_name):
		var series := PackedFloat64Array()
		var raw := PackedFloat64Array()
		var gravity := PackedFloat64Array()
		for s in run.states:
			series.append(s[1].gravity.x - s[1].linear_accel.x)
			raw.append(s[1].gravity.x - s[1].linear_accel_raw.x)
			gravity.append(s[1].gravity.x)
		var difference := PackedFloat64Array()
		for i in series.size():
			var value: float = (series[i] - series[i - 1]) * STEPS if i > 0 else 0.0
			difference.append(value if is_finite(value) else 0.0)
		prepared.append({"group": run.group, "series": series, "raw": raw, "gravity": gravity,
			"rate": _lowpass(difference, 0.05), "rows": _rows(run), "states": run.states})
	return prepared


## {group: [per horizon [errors, persistence errors]]}
func _score(prepared: Array, c: Array, raw: bool = false) -> Dictionary:
	var out: Dictionary = {}
	for run in prepared:
		var slow: PackedFloat64Array = _lowpass(run.series, c[2]) if c[2] > 0.0 else PackedFloat64Array()
		if c[2] == 0.0:
			slow.resize(run.series.size())
		var truth: PackedFloat64Array = run.raw if raw else run.series
		for row in run.rows:
			var k: int = row[0]
			for h in Prediction.HORIZONS.size():
				var j: int = k + roundi(Prediction.HORIZONS[h] * STEPS)
				if j >= run.states.size() - 6:
					continue
				var value: float = _predict(c, run.series, slow, run.rate, row, h, run.gravity[k])
				for group in [run.group, "all"]:
					if not out.has(group):
						var rows: Array = []
						for unused in Prediction.HORIZONS:
							rows.append([[], []])
						out[group] = rows
					out[group][h][0].append(absf(value - truth[j]))
					out[group][h][1].append(absf(truth[k] - truth[j]))
	return out


func _summary(score: Dictionary) -> Array:
	var skills: Array = []
	var pooled: Array = []
	for h in Prediction.HORIZONS.size():
		var worst := INF
		for g in GROUPS:
			worst = minf(worst, 1.0 - _rms(score[g][h][0]) / _rms(score[g][h][1]))
		skills.append(worst)
		pooled.append(_rms(score.all[h][0]))
	return [skills, pooled]


func _candidates() -> void:
	var prepared: Array = _prepare("tuning")
	var list: Array = [["current (Stage 2)", 0.0, 0.0], ["persistence", 0.0, 0.0], ["model, residual held", 0.0, 0.0],
		["attitude change only", 0.0, 0.0], ["inertial change only", 0.0, 0.0]]
	for tau in [0.05, 0.2, 0.8]:
		list.append(["reference point", tau, 0.0])
	for tau in [0.025, 0.05, 0.1, 0.2]:
		list.append(["measured rate", tau, 0.0])
	for tau in [0.5, 1.0, 2.0, 4.0, 8.0]:
		for slow in [0.0, 1.0, 3.0]:
			list.append(["relaxation", tau, slow])
	print("candidate, tau, tau_slow | per horizon: worst-group skill / pooled RMS")
	for c in list:
		var summary: Array = _summary(_score(prepared, c))
		var line: String = "%-22s %5.3f %3.1f |" % [c[0], c[1], c[2]]
		var good := 0
		var mean := 0.0
		for h in Prediction.HORIZONS.size():
			line += " %+.2f/%.3f" % [summary[0][h], summary[1][h]]
			good += 1 if summary[0][h] > 0.0 else 0
			mean += summary[0][h] / Prediction.HORIZONS.size()
		print("%s | useful %d, mean worst %+.2f" % [line, good, mean])


## FROZEN before this ran: the predictor's lateral forecast is persistence (parameters: none). "current (Stage 2)" is the
## replaced model; "relaxation" (tau 0.5 s, slow 3 s; beat persistence on tuning at 0.1 s only) is reported, not adopted.
func _heldout() -> void:
	var prepared: Array = _prepare("held_out_lateral")
	var csv := "forecast,signal,group,horizon_s,n,rms,p95,max,persistence_rms,skill\n"
	var list: Array = [["current (Stage 2)", 0.0, 0.0], ["persistence", 0.0, 0.0], ["relaxation", 0.5, 3.0]]
	for c in list:
		for raw in [false, true]:
			var score: Dictionary = _score(prepared, c, raw)
			csv += _lines(score, c[0], "g_lat_raw" if raw else "g_lat")
			if not raw:
				var summary: Array = _summary(score)
				var line: String = "%-20s" % c[0]
				for h in Prediction.HORIZONS.size():
					var worst_rms := 0.0
					for g in GROUPS:
						worst_rms = maxf(worst_rms, _rms(score[g][h][0]))
					line += " | %.2fs skill %+.2f rms %.3f max-group %.3f %s" % [Prediction.HORIZONS[h], summary[0][h], summary[1][h],
						worst_rms, "USEFUL" if summary[0][h] > 0.0 and worst_rms <= 0.5 else "no"]
				print(line)
	# Chassis COM lateral acceleration implied by the path model (-inertial_part.x) against the measurement.
	var com: Dictionary = {}
	for run in prepared:
		for row in run.rows:
			var k: int = row[0]
			for h in Prediction.HORIZONS.size():
				var j: int = k + roundi(Prediction.HORIZONS[h] * STEPS)
				if j >= run.states.size() - 6:
					continue
				var truth: float = run.states[j][1].linear_accel.x
				for group in [run.group, "all"]:
					if not com.has(group):
						var rows: Array = []
						for unused in Prediction.HORIZONS:
							rows.append([[], []])
						com[group] = rows
					com[group][h][0].append(absf(-row[1].inertial_part[h].x - truth))
					com[group][h][1].append(absf(run.states[k][1].linear_accel.x - truth))
	csv += _lines(com, "path model", "com_accel_lat")
	FileAccess.open("res://Tests/girc_prediction/lateral_candidates_held_out_lateral.csv", FileAccess.WRITE).store_string(csv)


func _lines(score: Dictionary, forecast: String, signal_name: String) -> String:
	var csv := ""
	for group in score:
		for h in Prediction.HORIZONS.size():
			var errors: Array = score[group][h][0].duplicate()
			errors.sort()
			var rms := _rms(errors)
			var base := _rms(score[group][h][1])
			csv += "%s,%s,%s,%s,%d,%.5f,%.5f,%.5f,%.5f,%.3f\n" % [forecast, signal_name, group, Prediction.HORIZONS[h], errors.size(),
				rms, errors[int(0.95 * (errors.size() - 1))], errors.back(), base, 1.0 - rms / base if base > 1.0e-9 else 0.0]
	return csv
