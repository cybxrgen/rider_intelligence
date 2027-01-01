extends SceneTree
## Stage-by-stage latency of the longitudinal chain (tool). Args: scenario:front_ramp:rear_ramp ... [csv=/prefix]
## Every stage is read from the same per-step row. t10/50/90: first time after the request at which the signal has covered
## that fraction of the way from its pre-request value to its value 1.5 s after the request. "com effect" is the rider COM
## minus the COM of an otherwise identical run with a NEUTRAL posture, so load-induced displacement cancels.
const Run = preload("res://Tests/girc_longitudinal/run.gd")
const Source = Run.Source
const ONSET: int = 240


static func progression(series: PackedFloat64Array, peak: bool = false) -> Array:
	var base: float = series[ONSET - 1]
	var span: float = series[ONSET + 180] - base
	if peak:
		span = 0.0
		for i in range(ONSET, ONSET + 181):
			span = series[i] - base if absf(series[i] - base) > absf(span) else span
	var out: Array = [-1.0, -1.0, -1.0]
	if absf(span) < 1.0e-6:
		return out
	var levels: Array = [0.1, 0.5, 0.9]
	for i in range(ONSET, ONSET + 181):
		for k in 3:
			if out[k] < 0.0 and (series[i] - base) / span >= levels[k]:
				out[k] = (i - ONSET) * Run.DT
	return out


static func series(rows: Array, key: String) -> PackedFloat64Array:
	var out := PackedFloat64Array()
	for row in rows:
		out.append(row[key])
	return out


static func measure(cfg: Dictionary, csv: String = "") -> Dictionary:
	var run: Dictionary = Run.ride(cfg)
	var neutral_cfg: Dictionary = cfg.duplicate()
	neutral_cfg["neutral"] = true
	var neutral: Dictionary = Run.ride(neutral_cfg)
	var rows: Array = run.rows
	var effect := PackedFloat64Array()
	for i in rows.size():
		rows[i]["com_effect"] = rows[i].com_z - neutral.rows[i].com_z
		effect.append(rows[i].com_effect)
		rows[i]["torque_total"] = rows[i].front_torque_actual + rows[i].rear_torque_actual if i > 0 else 0.0
	if csv != "":
		run.source.rows = rows
		run.source.export_csv(csv)
	var drive: bool = cfg.name.contains("throttle")
	var stages: Array = [["lever", "throttle_delivered" if drive else "front_lever"]]
	if not drive:
		stages.append(["torque", "torque_total"])
	stages.append_array([["accel", "accel_forward"], ["anticip", "anticipated_driving" if drive else "anticipated_braking"],
		["task z", "combined_z"], ["gen z", "gen_value_z"], ["com tgt", "planned_com_z"], ["pelvis", "pelvis_z"],
		["com effect", "com_effect"]])
	var out := {"stages": {}, "rows": rows}
	for stage in stages:
		out.stages[stage[0]] = progression(series(rows, stage[1]), stage[0] == "anticip")
	out["task_final"] = rows[ONSET + 180].combined_z
	out["plan_final"] = rows[ONSET + 180].planned_com_z - rows[ONSET - 1].planned_com_z
	out["effect_final"] = effect[ONSET + 180]
	var sat: int = 0
	for i in range(ONSET, ONSET + 181):
		for key in rows[i]:
			if key.ends_with("_saturated") and rows[i][key]:
				sat += 1
	out["saturated"] = sat
	return out


func _initialize() -> void:
	var csv: String = ""
	var overrides: Dictionary = {}
	var mode: int = Source.Longitudinal.PREDICTIVE
	for arg in OS.get_cmdline_user_args():
		if arg.begins_with("csv="):
			csv = arg.substr(4)
			continue
		if arg.begins_with("mode="):
			mode = int(arg.substr(5))
			continue
		if arg.begins_with("gen="):
			var g: PackedStringArray = arg.substr(4).split(",")
			overrides["long_omega"] = float(g[0])
			overrides["long_rate"] = [float(g[1]), 6.0, 6.0]
			overrides["long_accel"] = [float(g[2]), 60.0, 60.0]
			continue
		var a: PackedStringArray = arg.split(":")
		var cfg := {"name": a[0], "rf": float(a[1]), "rr": float(a[2]), "longitudinal": mode, "seconds": 3.6}
		cfg.merge(overrides)
		var r: Dictionary = measure(cfg, "" if csv == "" else "%s_%s_%s.csv" % [csv, a[0], a[1]])
		var text := ""
		for name in r.stages:
			var t: Array = r.stages[name]
			text += " | %s %.3f/%.3f/%.3f" % [name, t[0], t[1], t[2]]
		print("%s ramp %s mode %d%s || task %+.3f plan %+.3f effect %+.4f sat %d" % [a[0], a[1], mode, text, r.task_final, r.plan_final, r.effect_final, r.saturated])
	quit()
