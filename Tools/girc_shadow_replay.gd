extends SceneTree
## GIRC Stage 3 shadow replay on the prototype motorcycle and rider. The simulated rider is still the OLD controller; the
## planner only reads. Writes one CSV per manoeuvre (10 Hz) plus summary.csv to Tests/girc_planner/.
##   godot --headless --path . --script res://Tools/girc_shadow_replay.gd
## THRESHOLDS written before the first run (windows are inside each manoeuvre):
##  1 brake at rest: max total demand < 0.10 (t > 0.5 s)
##  2 strong braking: mean demand > 0.35 while decel > 4; gradual braking: mean demand below strong
##  3 recovery: demand < 0.10 from 1.0 s after the brake is released
##  4 straight: mean |com_x| < 0.02 m
##  5 steady turn (revised in the Stage 3 follow-up; the earlier 2 cm floor was unsupported): mean com_x towards the inside;
##    within 2 mm of the documented mapping -0.65*0.15*a/9.81 applied to the measured lateral acceleration (the 2 mm covers
##    the rate limit and trend lead); left and right magnitudes within 25 %
##  6 every run: |d com_x| <= 0.5 dt and |d demand| <= 6 dt per step

const Rig = preload("res://Tests/prediction_rig.gd")
const Planner = preload("res://Simulation/Rider/girc/rider_task_planner.gd")
const Observer = preload("res://Simulation/Rider/girc/girc_shadow_observer.gd")
const DIR: String = "res://Tests/girc_planner"
const DT: float = 1.0 / 120.0


func _initialize() -> void:
	DirAccess.make_dir_recursive_absolute(DIR)
	var s := 0.5
	var on := func(t: float, a: float) -> float: return 1.0 if t >= a else 0.0
	# [name, speed, seconds, window from, to, command(t) -> [throttle, brake, steer]]
	var cases: Array = [
		["brake_at_rest", 0.0, 2.0, 0.5, 2.0, func(_t): return [0.0, 1.0, 0.0]],
		["straight", 15.0, 3.0, 1.0, 3.0, func(_t): return [0.12, 0.0, 0.0]],
		["gradual_braking", 20.0, 3.0, 1.0, 3.0, func(t): return [0.0, clampf((t - 0.5) * 0.15, 0.0, 0.35), 0.0]],
		["strong_braking", 25.0, 2.5, 0.8, 2.5, func(t): return [0.0, 0.9 * on.call(t, 0.5), 0.0]],
		["brake_release", 20.0, 4.5, 3.0, 4.5, func(t): return [0.0, 0.6 * (on.call(t, 0.5) - on.call(t, 2.0)), 0.0]],
		["steady_left", 15.0, 6.0, 3.5, 6.0, func(t): return [0.15, 0.0, s * on.call(t, 0.6)]],
		["steady_right", 15.0, 6.0, 3.5, 6.0, func(t): return [0.15, 0.0, -s * on.call(t, 0.6)]],
		["entry_exit_left", 15.0, 6.0, 1.0, 6.0, func(t): return [0.15, 0.0, s * (on.call(t, 1.0) - on.call(t, 3.5))]],
		["entry_exit_right", 15.0, 6.0, 1.0, 6.0, func(t): return [0.15, 0.0, -s * (on.call(t, 1.0) - on.call(t, 3.5))]],
		["reversal", 15.0, 6.0, 1.0, 6.0, func(t): return [0.15, 0.0, s * (on.call(t, 1.0) - 2.0 * on.call(t, 3.0) + on.call(t, 5.0))]],
		["slalom", 15.0, 6.0, 1.0, 6.0, func(t): return [0.15, 0.0, 0.7 * s * sin(TAU * t / 3.2)]],
		["brake_in_turn", 20.0, 5.0, 2.5, 5.0, func(t): return [0.0, 0.3 * on.call(t, 2.5), s * on.call(t, 0.6)]],
		["brake_key_no_load", 15.0, 2.0, 0.5, 2.0, func(_t): return [0.0, 0.02, 0.0]],
	]
	var summary := "case,max_brace,mean_brace,mean_brace_decel_gt4,mean_com_x,mean_abs_com_x,mean_decel,max_com_step,max_brace_step,valid_share,approved_updates,us_median,us_p99\n"
	var means: Dictionary = {}
	for c in cases:
		var rig = Rig.new(c[1], 0 if c[1] == 0.0 else 3)
		var observer = Observer.new()
		var rows: Array = []
		var costs: Array = []
		var brace: Array = []
		var hard: Array = []
		var com: Array = []
		var abs_com := 0.0
		var decel := 0.0
		var formula := 0.0
		var steps_com := 0.0
		var steps_brace := 0.0
		var previous := Vector2.ZERO
		var valid := 0
		var approved := 0
		var n: int = roundi(c[2] * 120.0)
		for i in n:
			var u: Array = c[5].call(i * DT)
			rig.bike.controls.set_inputs(u[0], u[1], u[2])
			rig.world.step()
			var t0 := Time.get_ticks_usec()
			var tasks = observer.observe(rig.bike, rig.rider)
			costs.append(Time.get_ticks_usec() - t0)
			if not tasks.state_validity:
				continue
			valid += 1
			approved += 0 if tasks.diagnostics.prediction_eligibility.approved.is_empty() else 1
			var now := Vector2(tasks.balance.desired_com_displacement.x, tasks.bracing.total_demand)
			steps_com = maxf(steps_com, absf(now.x - previous.x))
			steps_brace = maxf(steps_brace, absf(now.y - previous.y))
			previous = now
			if i % 12 == 0:
				rows.append(observer.row())
			if i * DT >= c[3] and i * DT < c[4]:
				brace.append(now.y)
				com.append(now.x)
				formula += Planner.lateral_target(tasks.balance.measurements.lateral_accel_left)
				abs_com += absf(now.x)
				decel += tasks.balance.measurements.decel
				if tasks.balance.measurements.decel > 4.0:
					hard.append(now.y)
		costs.sort()
		_write("%s/%s.csv" % [DIR, c[0]], rows)
		var mean := func(a: Array) -> float: return a.reduce(func(x, y): return x + y, 0.0) / maxi(a.size(), 1)
		means[c[0]] = {"max": brace.max(), "brace": mean.call(brace), "hard": mean.call(hard), "com": mean.call(com),
			"abs": abs_com / com.size(), "formula": formula / com.size(), "com_step": steps_com, "brace_step": steps_brace}
		var line := "%s,%.3f,%.3f,%.3f,%.4f,%.4f,%.2f,%.5f,%.4f,%.3f,%d,%d,%d" % [c[0], brace.max(), mean.call(brace), mean.call(hard),
			mean.call(com), abs_com / com.size(), decel / com.size(), steps_com, steps_brace, float(valid) / n, approved,
			costs[costs.size() / 2], costs[int(0.99 * (costs.size() - 1))]]
		summary += line + "\n"
		print(line)
	FileAccess.open(DIR + "/summary.csv", FileAccess.WRITE).store_string(summary)
	var continuous := true
	for name in means:
		continuous = continuous and means[name].com_step <= 0.5 * DT + 1.0e-6 and means[name].brace_step <= 6.0 * DT + 1.0e-6
	var l: float = means.steady_left.com
	var r: float = means.steady_right.com
	var le: float = l - means.steady_left.formula
	var re: float = r - means.steady_right.formula
	for check in [["1 brake at rest", means.brake_at_rest.max < 0.10, means.brake_at_rest.max],
			["2a strong braking", means.strong_braking.hard > 0.35, means.strong_braking.hard],
			["2b gradual below strong", means.gradual_braking.brace < means.strong_braking.hard, means.gradual_braking.brace],
			["3 recovery", means.brake_release.max < 0.10, means.brake_release.max],
			["4 straight", means.straight.abs < 0.02, means.straight.abs],
			["5a left inside, mapping", l < 0.0 and absf(le) <= 0.002, le], ["5b right inside, mapping", r > 0.0 and absf(re) <= 0.002, re],
			["5c symmetry", absf(absf(l) - absf(r)) <= 0.25 * maxf(absf(l), absf(r)), absf(l) - absf(r)],
			["6 continuity", continuous, 0.0]]:
		print("%s %s (%.4f)" % ["PASS" if check[1] else "FAIL", check[0], check[2]])
	quit(0)


func _write(path: String, rows: Array) -> void:
	var file := FileAccess.open(path, FileAccess.WRITE)
	if rows.is_empty():
		return
	file.store_csv_line(PackedStringArray(rows[0].keys()))
	for row in rows:
		file.store_csv_line(PackedStringArray(row.values().map(func(v): return str(v))))
