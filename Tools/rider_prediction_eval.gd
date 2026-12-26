extends SceneTree
## Measurement tool (not a test): trajectory prediction errors against the simulated motorcycle (prototype, tyre
## patches, active rider) on the manoeuvres of Tests/prediction_scenarios.gd.
##   godot --headless --path . --script res://Tools/rider_prediction_eval.gd -- --set=tuning|held_out
##       [--cache=<file>]   keep the simulated motion (about 3 minutes per set) and reuse it
##       [--csv=<file>]     per manoeuvre, wheel, horizon and metric: rms, median, p95, worst of the absolute error
## A cache is only valid for the code that wrote it: delete it after changing physics, rider, reader or scenarios.

const Rig = preload("res://Tests/prediction_rig.gd")
const Scenarios = preload("res://Tests/prediction_scenarios.gd")
const HORIZONS: Array = [0.5, 1.0, 2.0]
const FILTERS: Array = ["raw", "lp0.05", "lp0.1", "lp0.2", "ma0.125", "notch8"]


func _process(_delta: float) -> bool:
	var args: Dictionary = {"set": "tuning", "cache": "", "csv": ""}
	for a in OS.get_cmdline_user_args():
		var pair: PackedStringArray = a.trim_prefix("--").split("=")
		args[pair[0]] = pair[1]
	var runs: Array = _runs(args.set, args.cache)
	print("SET %s: %d manoeuvres" % [args.set, runs.size()])
	_filters(runs)
	_models(runs)
	_final(runs, args.csv)
	_cost()
	return true


func _runs(set_name: String, cache: String) -> Array:
	var names: Array = []
	for p in Rig.State.new().get_property_list():
		if p.usage & PROPERTY_USAGE_SCRIPT_VARIABLE:
			names.append(p.name)
	var rows: Array = []
	if cache != "" and FileAccess.file_exists(cache):
		rows = FileAccess.open(cache, FileAccess.READ).get_var()
	else:
		for c in (Scenarios.held_out() if set_name == "held_out" else Scenarios.tuning()):
			var rig = Rig.new(c.speed, c.gear)
			rig.run(c.run, c.command)
			if rig.faulted:
				printerr("SIMULATION FAULT in " + c.name)
			rows.append({"group": c.group, "from": c.from, "to": c.to,
				"log": rig.log.map(func(s): return names.map(func(n): return s.get(n)))})
		if cache != "":
			FileAccess.open(cache, FileAccess.WRITE).store_var(rows)
	for r in rows:
		r.log = r.log.map(func(values):
			var s = Rig.State.new()
			for i in names.size():
				s.set(names[i], values[i])
			return s)
	return rows


## Evaluates all runs; returns {group: {horizon: ...}} including "ALL". `change(log)` returns the log to predict from.
func _pooled(runs: Array, predictor, change: Callable = Callable()) -> Dictionary:
	var rig = Rig.new(0.0)
	var out: Dictionary = {}
	for r in runs:
		rig.log = change.call(r.log) if change.is_valid() else r.log
		var result: Dictionary = rig.evaluate(predictor, roundi(r.from / Rig.DT), roundi(r.to / Rig.DT), HORIZONS)
		for group in [r.group, "ALL"]:
			if not out.has(group):
				out[group] = {}
			for h in HORIZONS:
				if not out[group].has(h):
					out[group][h] = result[h].duplicate(true)
					continue
				var into: Dictionary = out[group][h]
				into.confidence.append_array(result[h].confidence)
				into.within.append_array(result[h].within)
				for wheel in ["rear", "front"]:
					for metric in into[wheel]:
						into[wheel][metric].append_array(result[h][wheel][metric])
	return out


func _table(title: String, columns: Array, results: Array, wheel: String, metric: String) -> void:
	for h in HORIZONS:
		print("\n-- %s, %s %s RMS (m) at %.1f s" % [title, wheel, metric, h])
		print("   %-14s%s" % ["", "".join(columns.map(func(n): return "%11s" % n))])
		for group in results[0]:
			print("   %-14s%s" % [group, "".join(results.map(func(r): return "%11.3f" % Rig.rms(r[group][h][wheel][metric])))])


## Every candidate runs on the same motion; only yaw_rate differs (noise measures stay the reader's).
func _filters(runs: Array) -> void:
	var results: Array = []
	print("\n== YAW FILTERS: ripple = rms of (filtered - 0.125 s centred mean) in straight and steady turns (rad/s);")
	print("   lag = shift (s) that best matches the centred mean of the raw signal in entry, exit, reversal, slalom")
	for kind in FILTERS:
		var ripple: Array = []
		var lags: Array = []
		for r in runs:
			var x: Array = r.log.map(func(s): return s.yaw_rate_raw)
			var y: Array = _filtered(x, kind)
			var first: int = roundi(r.from / Rig.DT)
			var last: int = roundi(r.to / Rig.DT)
			if r.group in ["straight", "steady turn"]:
				for i in range(first, last):
					ripple.append(y[i] - _centred(y, i))
			elif r.group in ["entry", "exit", "reversal", "slalom"]:
				var best: Array = [INF, 0]
				for lag in 40:
					var e: float = 0.0
					for i in range(first, last):
						e += pow(y[i] - _centred(x, i - lag), 2)
					if e < best[0]:
						best = [e, lag]
				lags.append(best[1] * Rig.DT)
		var mean: float = 0.0
		for v in lags:
			mean += v / lags.size()
		print("   %-8s ripple %.4f  lag mean %.3f worst %.3f" % [kind, Rig.rms(ripple), mean, lags.max()])
		results.append(_pooled(runs, Rig.Predictor.new(), func(log): return _with_yaw(log, _filtered(log.map(func(s): return s.yaw_rate_raw), kind))))
	_table("yaw filter", FILTERS, results, "rear", "lat")


func _models(runs: Array) -> void:
	var yaw_only = Rig.Predictor.new()
	yaw_only.acceleration_hold = 0.0
	var results: Array = [
		_pooled(runs, yaw_only, func(log): return _with_yaw(log, log.map(func(_s): return 0.0))),
		_pooled(runs, yaw_only),
		_pooled(runs, Rig.Predictor.new())]
	print("\n== MODELS: straight line at constant speed, constant yaw rate, yaw rate + measured acceleration")
	for wheel in ["rear", "front"]:
		_table("model", ["straight", "yaw", "yaw+accel"], results, wheel, "horizontal")


func _final(runs: Array, csv: String) -> void:
	var result: Dictionary = _pooled(runs, Rig.Predictor.new())
	var file: FileAccess = FileAccess.open(csv, FileAccess.WRITE) if csv != "" else null
	if file != null:
		file.store_csv_line(PackedStringArray(["manoeuvre", "wheel", "horizon_s", "metric", "n", "rms", "median", "p95", "worst"]))
	print("\n== DEFAULT PREDICTOR, all manoeuvres: rms / median / p95 / worst (m; heading in deg)")
	for group in result:
		for h in HORIZONS:
			for wheel in ["rear", "front"]:
				for metric in result[group][h][wheel]:
					var scale: float = rad_to_deg(1.0) if metric == "heading" else 1.0
					var values: Array = result[group][h][wheel][metric].map(func(v): return absf(v) * scale)
					if values.is_empty():
						continue
					values.sort()
					var row: Array = [Rig.rms(values), values[values.size() / 2], values[values.size() * 95 / 100], values[-1]]
					if file != null:
						file.store_csv_line(PackedStringArray([group, wheel, str(h), metric, str(values.size())] + row.map(func(v): return "%.4f" % v)))
					if group == "ALL":
						print("   h=%.1f %-5s %-10s %.3f / %.3f / %.3f / %.3f" % ([h, wheel, metric] + row))
	print("\n== CONFIDENCE: mean reported -> fraction with both contacts within %.1f m (n)" % Rig.Predictor.TOLERANCE)
	for group in result:
		var line: String = "   %-14s" % group
		for h in HORIZONS:
			var e: Dictionary = result[group][h]
			line += "  %.1fs %.2f -> %.2f (%d)" % [h, _mean(e.confidence), _mean(e.within), e.within.size()]
		print(line)
	for bin in [[0.0, 0.2], [0.2, 0.4], [0.4, 0.6], [0.6, 0.8], [0.8, 0.9], [0.9, 1.01]]:
		var reported: Array = []
		var observed: Array = []
		for h in HORIZONS:
			var e: Dictionary = result.ALL[h]
			for i in e.confidence.size():
				if e.confidence[i] >= bin[0] and e.confidence[i] < bin[1]:
					reported.append(e.confidence[i])
					observed.append(e.within[i])
		if not reported.is_empty():
			print("   bin %.1f-%.1f  %.2f -> %.2f (%d)" % [bin[0], minf(bin[1], 1.0), _mean(reported), _mean(observed), reported.size()])


func _cost() -> void:
	var rig = Rig.new(15.0)
	rig.run(1.0, Rig.hold(0.15, 0.0, 0.6))
	var reader = Rig.Reader.new()
	var predictor = Rig.Predictor.new()
	var reads: Array = []
	var predictions: Array = []
	for i in 2000:
		var start: int = Time.get_ticks_usec()
		reader.read(rig.bike, Rig.DT)
		var middle: int = Time.get_ticks_usec()
		predictor.predict(reader.state)
		predictions.append(Time.get_ticks_usec() - middle)
		reads.append(middle - start)
	reads.sort()
	predictions.sort()
	print("\n== COST (us, median / p95 of 2000): read %d / %d, predict %d / %d" % [reads[1000], reads[1900], predictions[1000], predictions[1900]])


func _mean(values: Array) -> float:
	var sum: float = 0.0
	for v in values:
		sum += v
	return sum / maxi(values.size(), 1)


func _with_yaw(log: Array, yaw: Array) -> Array:
	var out: Array = []
	for i in log.size():
		var s = Rig.State.new()
		for p in s.get_property_list():
			if p.usage & PROPERTY_USAGE_SCRIPT_VARIABLE:
				s.set(p.name, log[i].get(p.name))
		s.yaw_rate = yaw[i]
		out.append(s)
	return out


func _centred(x: Array, i: int) -> float:
	var sum: float = 0.0
	for k in range(-7, 8):
		sum += x[clampi(i + k, 0, x.size() - 1)]
	return sum / 15.0


## Causal candidates; lpT = first-order low-pass with time constant T (the reader's form).
func _filtered(x: Array, kind: String) -> Array:
	var y: Array = x.duplicate()
	if kind.begins_with("lp"):
		var blend: float = 1.0 - exp(-Rig.DT / float(kind.substr(2)))
		for i in range(1, x.size()):
			y[i] = lerpf(y[i - 1], x[i], blend)
	elif kind == "ma0.125":
		for i in x.size():
			var sum: float = 0.0
			for k in 15:
				sum += x[maxi(i - k, 0)]
			y[i] = sum / 15.0
	elif kind == "notch8":
		var w: float = TAU * 8.0 * Rig.DT
		var half: float = sin(w) / 2.0
		var b0: float = 1.0 / (1.0 + half)
		var b1: float = -2.0 * cos(w) * b0
		var a2: float = (1.0 - half) * b0
		var x1: float = x[0]
		var x2: float = x[0]
		var y1: float = x[0]
		var y2: float = x[0]
		for i in x.size():
			var v: float = b0 * x[i] + b1 * x1 + b0 * x2 - b1 * y1 - a2 * y2
			x2 = x1
			x1 = x[i]
			y2 = y1
			y1 = v
			y[i] = v
	return y
