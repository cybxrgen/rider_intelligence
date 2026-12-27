extends "res://Tools/rider_bump_baseline.gd"
## Stage 3B-b: the baseline bump experiment with the experimental reference generator, against the unchanged rider in the SAME
## conditions. Encounter times are the oracle: the baseline run's measured first tyre loads on the bump.
## Usage: ... --script res://Tools/rider_bump_feasibility.gd -- --trials=<json> --out=<json> [--series=<dir>] [--budget=<s>]
## A trial: {"name", "speed", "params": {...} or null (rider unchanged), "approach", "height", "dt", "iterations", "series"}.
## Trials already in --out are skipped, so the same command can be repeated until it prints ALL DONE.

const Reference = preload("res://Simulation/Rider/experimental/rider_bump_reference.gd")
const BASE_DIR: String = "res://Tests/bump_baseline_3ba"
const ACCEL_LIMITS: Dictionary = {5: {"pelvis_peak": 5.1, "pelvis_rms": 1.36, "torso_peak": 5.42},
	8: {"pelvis_peak": 6.5, "pelvis_rms": 1.90, "torso_peak": 5.61}}

var _params = null
var _times: Vector2 = Vector2(-1.0, -1.0)
var _rider = null
var _cache: Dictionary = {}
var _worst: Dictionary = {}


func _initialize() -> void:
	var args: Dictionary = {}
	for a in OS.get_cmdline_user_args():
		var parts: PackedStringArray = a.trim_prefix("--").split("=")
		args[parts[0]] = parts[1]
	var trials: Array = JSON.parse_string(FileAccess.get_file_as_string(args.trials))
	var done: Array = []
	if FileAccess.file_exists(args.out):
		done = JSON.parse_string(FileAccess.get_file_as_string(args.out))
	var names: Dictionary = {}
	for r in done:
		names[r.name] = true
	_renderer = Renderer.new()
	audit_predictions = false
	var began: int = Time.get_ticks_msec()
	var pending: int = 0
	for trial in trials:
		if names.has(trial.name):
			continue
		if Time.get_ticks_msec() - began > 1000.0 * float(args.get("budget", "230")):
			pending += 1
			continue
		done.append(_trial(trial, args.get("series", "")))
		var f := FileAccess.open(args.out, FileAccess.WRITE)
		f.store_string(JSON.stringify(done))
		f.close()
	_renderer.free()
	print("PENDING %d" % pending if pending > 0 else "ALL DONE")
	quit(0)


func _prepare(world, _bike, rider, _toe_z: float) -> void:
	_rider = rider
	if _params == null:
		return
	var reference = Reference.new()
	reference.params.merge(_params, true)
	reference.install(rider.controller, rider.steering_pose, world, _times.x, _times.y)


func _extra(row: Dictionary, rider, dt: float) -> void:
	for side in ["right", "left"]:
		var s: String = side.substr(0, 1)
		var grip = rider.foot_grips[side]
		row["foot_grip_%s" % s] = grip.accumulated_impulse_on_b().y / dt if grip.gripped else 0.0
		var contact: float = 0.0
		for c in rider.contacts:
			if c.contact_active and c.collider_name == "peg_" + s:
				contact += (c.world_normal() * c.normal_impulse() + c.friction_impulse_world()).y / dt
		row["peg_contact_%s" % s] = contact
	for name in rider.controller.actuators:
		var actuator = rider.controller.actuators[name]
		row["use_" + name] = absf(actuator.torque_magnitude) / maxf(actuator.max_torque, 1.0e-6)  # hinge torques are signed
		var joint = rider.joints[name]
		if actuator.is_hinge():
			row["margin_" + name] = minf(joint.angle() - joint.lower_limit, joint.upper_limit - joint.angle())
		else:
			row["margin_" + name] = minf(joint.cone_half_angle - joint.swing_angle(), joint.twist_half_angle - absf(joint.twist_angle()))


## Unchanged rider under the same conditions (cached within the process).
func _base(speed: float, height: float, dt: float, iterations: int, approach: float) -> Dictionary:
	var key: String = "%s %s %s %s %s" % [speed, height, dt, iterations, approach]
	if not _cache.has(key):
		_params = null
		_cache[key] = _run(speed, height, dt, iterations, approach)
	return _cache[key]


## Worst value over the five committed baseline phase runs of this speed (the reference solver's load limits).
func _limits(speed: int) -> Dictionary:
	if not _worst.has(speed):
		var w: Dictionary = {"hand": 0.0, "peg": 0.0, "seat": 0.0, "head": 0.0}
		for c in JSON.parse_string(FileAccess.get_file_as_string("%s/summary_v%02d.json" % [BASE_DIR, speed])).cases:
			var n: String = c.case
			if n == "v%02d_h050" % speed or n.contains("phase"):
				var m: Dictionary = c.metrics
				w.hand = maxf(w.hand, maxf(m.hand_r_force.max, m.hand_l_force.max))
				w.peg = maxf(w.peg, maxf(m.peg_r_load.max, m.peg_l_load.max))
				w.seat = maxf(w.seat, m.seat_vertical.max)
				w.head = maxf(w.head, m.head_ay50.rms)
		_worst[speed] = w
	return _worst[speed]


func _window(run: Dictionary, window: Array, key: String) -> Array:
	var out: Array = []
	for row in run.rows:
		if row.t >= window[0] and row.t <= window[1]:
			out.append(row[key])
	return out


func _trial(trial: Dictionary, series: String) -> Dictionary:
	var speed: float = trial.speed
	var height: float = trial.get("height", 0.05)
	var dt: float = trial.get("dt", 1.0 / 120.0)
	var iterations: int = int(trial.get("iterations", 10))
	var approach: float = trial.get("approach", 3.0)
	duration = trial.get("duration", approach + 1.7)
	var base: Dictionary = _base(speed, height, dt, iterations, approach)
	var run: Dictionary = base
	if trial.get("params") != null:
		# Oracle times from the baseline run; a run with no bump gets an event placed at the nominal arrival.
		var first: Dictionary = {}
		for row in base.rows:
			for wheel in ["front", "rear"]:
				if not first.has(wheel) and row[wheel + "_bump_load"] > 0.0:
					first[wheel] = row.t
		_times = Vector2(first.get("front", -100.0), first.get("rear", -100.0))
		_params = trial.params
		run = _run(speed, height, dt, iterations, approach)
		_params = null
	var full = null
	if trial.get("params") != null:
		full = Reference.new().params.duplicate()
		full.merge(trial.params, true)
	var result: Dictionary = {"name": trial.name, "speed": speed, "height": height, "dt": dt, "iterations": iterations, "approach": approach,
		"params": full, "oracle": [_times.x, _times.y], "digest": _digest(run), "base_digest": _digest(base),
		"faults": run.faults}
	if height > 0.0:
		var summary: Dictionary = _summarize(run, base)
		result.merge(_judge(run, base, summary, int(speed)))
	if series != "" and trial.get("series", false):
		DirAccess.make_dir_recursive_absolute(series)
		_write_csv("%s/%s.csv" % [series, trial.name], _with_averages(run))
	return result


## Candidate metrics, the baseline's over the same window, and every limit of TESTING.md that is exceeded.
func _judge(run: Dictionary, base: Dictionary, summary: Dictionary, speed: int) -> Dictionary:
	var m: Dictionary = summary.metrics
	var b: Dictionary = summary.flat  # here: the unchanged rider WITH the bump
	var out: Dictionary = {"accel": {}, "loads": {}, "violations": {}, "joint_use": {}, "joint_margin": {}}
	for pair in [["pelvis_peak", "pelvis_ay50", "abs_peak"], ["pelvis_rms", "pelvis_ay50", "rms"], ["torso_peak", "torso_ay50", "abs_peak"],
			["head_rms", "head_ay50", "rms"]]:
		out.accel[pair[0]] = [m[pair[1]][pair[2]], b[pair[1]][pair[2]]]
	out.accel["extrema"] = {"pelvis": [m.pelvis_ay50.min, m.pelvis_ay50.max], "torso": [m.torso_ay50.min, m.torso_ay50.max]}
	for key in ["foot_grip_r", "foot_grip_l", "peg_contact_r", "peg_contact_l", "peg_r_vertical", "peg_l_vertical", "seat_vertical",
			"hand_r_force", "hand_l_force", "hand_r_torque", "hand_l_torque", "peg_r_load", "peg_l_load"]:
		out.loads[key] = {"min": m[key].min, "max": m[key].max, "mean": m[key].mean, "base_min": b[key].min, "base_max": b[key].max,
			"base_mean": b[key].mean, "min50": _min_average(_window(run, summary.window, key), run.dt)}
	var bad: Dictionary = out.violations
	var limit: Dictionary = _limits(speed)
	var faults: Dictionary = run.faults
	if not faults.release_reasons.is_empty():
		bad["grip_release"] = faults.release_reasons.size()
	if faults.numerical_fault or faults.rejected_steps > 0 or faults.actuator_faults > 0 or faults.completed_steps < faults.expected_steps:
		bad["faults"] = 1
	_over(bad, "hand_force", maxf(m.hand_r_force.max, m.hand_l_force.max), minf(450.0, 1.15 * limit.hand))
	_over(bad, "hand_torque", maxf(m.hand_r_torque.max, m.hand_l_torque.max), 12.0)
	_over(bad, "foot_pull_N", -minf(m.peg_r_vertical.min, m.peg_l_vertical.min), 0.0)
	_over(bad, "peg_load", maxf(m.peg_r_load.max, m.peg_l_load.max), 1.25 * limit.peg)
	_over(bad, "seat_load", m.seat_vertical.max, limit.seat)
	_over(bad, "head_rms", m.head_ay50.rms, limit.head)
	_over(bad, "saturated", m.saturated.max, 0.0)
	_over(bad, "other_contacts", m.other_rider_contacts.max, 0.0)
	_over(bad, "roll_excursion", m.roll.max - m.roll.min, b.roll.max - b.roll.min + 0.02)
	_over(bad, "pitch_range", m.pitch.max - m.pitch.min, 1.15 * (b.pitch.max - b.pitch.min))
	var w: Array = summary.window
	var loss: float = _window(run, w, "speed")[0] - _window(run, w, "speed")[-1]
	var base_loss: float = _window(base, w, "speed")[0] - _window(base, w, "speed")[-1]
	_over(bad, "speed_loss", loss, 1.15 * maxf(base_loss, 0.0))
	for wheel in ["front", "rear"]:
		var air: float = _window(run, w, wheel + "_load").count(0.0) * run.dt
		var base_air: float = _window(base, w, wheel + "_load").count(0.0) * run.dt
		_over(bad, wheel + "_airtime_s", air, base_air + 0.0171)
	for key in m.keys():
		if key.begins_with("use_"):
			out.joint_use[key.substr(4)] = m[key].max
		elif key.begins_with("margin_"):
			out.joint_margin[key.substr(7)] = m[key].min
			# 0.1 rad for every joint; a joint the unchanged rider already holds closer may not get closer still.
			var floor_: float = minf(0.1, b[key].min)
			if m[key].min < floor_ - 0.005:
				bad["margin_" + key.substr(7)] = floor_ - m[key].min
		elif key.ends_with("_err"):
			# Ratio test on peaks, ignoring joints whose errors stay negligible.
			if m[key].max > maxf(1.5 * b[key].max, 0.05):
				bad["error_" + key.trim_suffix("_err")] = m[key].max - 1.5 * b[key].max
	var score: float = 0.0
	for key in ACCEL_LIMITS.get(speed, {}):
		score = maxf(score, out.accel[key][0] / ACCEL_LIMITS[speed][key])
	out["score"] = score
	out["window"] = w
	return out


func _over(bad: Dictionary, name: String, value: float, limit: float) -> void:
	if value > limit + 1.0e-9:
		bad[name] = value - limit


## A copy of the run with trailing 50 ms averages of the support loads beside the raw per-step values.
func _with_averages(run: Dictionary) -> Dictionary:
	var n: int = maxi(roundi(0.05 / run.dt), 1)
	var rows: Array = []
	for i in run.rows.size():
		var row: Dictionary = run.rows[i].duplicate()
		for key in ["foot_grip_r", "foot_grip_l", "peg_contact_r", "peg_contact_l", "peg_r_vertical", "peg_l_vertical", "seat_vertical"]:
			var sum: float = 0.0
			for j in range(maxi(i - n + 1, 0), i + 1):
				sum += run.rows[j][key]
			row[key + "_avg50"] = sum / (i - maxi(i - n + 1, 0) + 1)
		rows.append(row)
	return {"rows": rows}


## Lowest 50 ms moving average.
func _min_average(values: Array, dt: float) -> float:
	var n: int = maxi(roundi(0.05 / dt), 1)
	var sum: float = 0.0
	var lowest: float = INF
	for i in values.size():
		sum += values[i]
		if i >= n:
			sum -= values[i - n]
		if i >= n - 1:
			lowest = minf(lowest, sum / n)
	return lowest
