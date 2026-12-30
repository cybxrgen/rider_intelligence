extends SceneTree
## Stage 3 closeout: what the COM dot does, against the motion that drives it; and straight-ride jitter attribution.
## Real motorcycle and rider (old pose system, unchanged); the GIRC pipeline only reads. Sampled every physics step.
##   godot --headless --path . --script res://Tools/girc_com_characterization.gd
## Signs: lateral accel and yaw/turn rate + left; roll + lean left; COM x + right, z + rearward (chassis frame).

const Rig = preload("res://Tests/prediction_rig.gd")
const Observer = preload("res://Simulation/Rider/girc/girc_shadow_observer.gd")
const DT: float = 1.0 / 120.0
const DIR: String = "res://Tests/girc_planner"


func _initialize() -> void:
	_scenarios()
	_jitter()
	quit(0)


func _rider_com(rig) -> Vector3:
	var sum := Vector3.ZERO
	var mass := 0.0
	for body in rig.rider.bodies.values():
		sum += body.position * body.mass
		mass += body.mass
	return rig.bike.chassis.orientation.inverse() * (sum / mass - rig.bike.chassis.position)


## Runs `seconds`, returns per-step samples.
func _run(speed: float, gear: int, seconds: float, command: Callable, variant: String = "baseline") -> Array:
	var rig = Rig.new(speed, gear)
	if variant == "steering pose off":
		rig.rider.controller.target_generator = Callable()  # this run only: the legacy steering pose is not consulted
		rig.rider.steering_pose = null
	elif variant == "grips released":
		rig.rider.release_grips()
	var observer = Observer.new()
	var neutral := _rider_com(rig)
	var out: Array = []
	var last_direction := Vector3.ZERO
	for i in roundi(seconds * 120.0):
		var u: Array = command.call(i * DT)
		rig.bike.controls.set_inputs(u[0], u[1], u[2])
		if not rig.world.step():
			break
		var t = observer.observe(rig.bike, rig.rider)
		if not t.state_validity:
			continue
		var v: Vector3 = rig.bike.chassis.linear_velocity
		v.y = 0.0
		var course := NAN
		if v.length() > 0.5:
			if last_direction != Vector3.ZERO:
				course = last_direction.signed_angle_to(v.normalized(), Vector3.UP) / DT
			last_direction = v.normalized()
		var k: Dictionary = t.balance.contributions
		var m: Dictionary = t.balance.measurements
		var measured := _rider_com(rig) - neutral
		out.append({"t": i * DT, "speed": v.length(), "roll_deg": rad_to_deg(m.roll), "roll_rate": m.roll_rate,
			"turn_rate": m.turn_rate, "course_rate": course, "lat_left": k.lateral_accel_left, "trend": k.lateral_trend,
			"trend_contrib": k.trend_contribution, "steer_deg": rad_to_deg(m.steering_angle), "steer_rate": m.steering_rate,
			"decel": t.bracing.inputs.decel, "brace": t.bracing.total_demand, "com_x": k.final_x, "com_z": k.final_z,
			"x_measured_only": k.target_from_measured_x, "x_target": k.target_x, "rider_x": measured.x, "rider_z": measured.z,
			"brake_input": u[1]})
	return out


func _mean(samples: Array, key: String, from: float, to: float) -> float:
	var sum := 0.0
	var n := 0
	for s in samples:
		if s.t >= from and s.t < to and is_finite(s[key]):
			sum += s[key]
			n += 1
	return sum / n if n > 0 else NAN


func _scenarios() -> void:
	var on := func(t: float, a: float) -> float: return 1.0 if t >= a else 0.0
	var cases: Array = [
		["accelerate straight", 8.0, 2, 4.0, 2.0, 4.0, func(t): return [0.6 * on.call(t, 1.0), 0.0, 0.0]],
		["brake straight", 20.0, 3, 3.0, 1.2, 2.5, func(t): return [0.0, 0.5 * on.call(t, 0.8), 0.0]],
		["brake input at rest", 0.0, 0, 1.6, 0.8, 1.6, func(_t): return [0.0, 1.0, 0.0]],
		["left 5 m/s", 5.0, 2, 6.0, 4.0, 6.0, func(t): return [0.06, 0.0, 0.35 * on.call(t, 0.8)]],
		["right 5 m/s", 5.0, 2, 6.0, 4.0, 6.0, func(t): return [0.06, 0.0, -0.35 * on.call(t, 0.8)]],
		["left 20 m/s", 20.0, 4, 6.0, 4.0, 6.0, func(t): return [0.15, 0.0, 0.5 * on.call(t, 0.8)]],
		["right 20 m/s", 20.0, 4, 6.0, 4.0, 6.0, func(t): return [0.15, 0.0, -0.5 * on.call(t, 0.8)]],
		["left entry 15 m/s", 15.0, 3, 3.0, 1.0, 1.5, func(t): return [0.15, 0.0, 0.5 * on.call(t, 1.0)]],
		["standstill, no input (topples)", 0.0, 0, 2.5, 1.0, 2.5, func(_t): return [0.0, 0.0, 0.0]],
	]
	var keys := ["speed", "roll_deg", "turn_rate", "course_rate", "lat_left", "decel", "brace", "com_x", "com_z", "rider_x", "rider_z"]
	var csv := "scenario,window_from,window_to," + ",".join(keys) + "\n"
	for c in cases:
		var samples := _run(c[1], c[2], c[3], c[6])
		var row := "%s,%.1f,%.1f" % [String(c[0]).replace(",", ";"), c[4], c[5]]
		for key in keys:
			row += ",%.4f" % _mean(samples, key, c[4], c[5])
		csv += row + "\n"
	print(csv)
	FileAccess.open(DIR + "/com_scenarios.csv", FileAccess.WRITE).store_string(csv)


func _rms(a: PackedFloat64Array) -> float:
	var mean := 0.0
	for v in a:
		mean += v
	mean /= a.size()
	var sum := 0.0
	for v in a:
		sum += (v - mean) * (v - mean)
	return sqrt(sum / a.size())


## Frequency (1..30 Hz, 0.25 Hz steps) with the largest DFT amplitude of the mean-free signal.
func _dominant(a: PackedFloat64Array) -> float:
	var mean := 0.0
	for v in a:
		mean += v
	mean /= a.size()
	var best := 0.0
	var at := 0.0
	for k in range(4, 121):
		var f := k * 0.25
		var re := 0.0
		var im := 0.0
		for i in a.size():
			re += (a[i] - mean) * cos(TAU * f * i * DT)
			im += (a[i] - mean) * sin(TAU * f * i * DT)
		var p := re * re + im * im
		if p > best:
			best = p
			at = f
	return at


func _jitter() -> void:
	var keys := ["steer_deg", "steer_rate", "roll_deg", "roll_rate", "turn_rate", "lat_left", "trend_contrib", "com_x"]
	var csv := "speed,variant,samples,"
	for key in keys:
		csv += "%s_rms,%s_hz," % [key, key]
	csv += "x_from_measured_rms,x_with_trend_rms,final_x_rms,final_x_max,trend_clamped_share\n"
	for speed in [8.0, 11.0, 15.0, 25.0]:
		for variant in ["baseline", "steering pose off", "grips released"]:
			var samples := _run(speed, 3, 5.0, func(_t): return [0.12, 0.0, 0.0], variant)
			var window: Array = samples.filter(func(s): return s.t >= 1.5)
			var row := "%d,%s,%d," % [speed, variant, window.size()]
			var series: Dictionary = {}
			for key in keys + ["x_measured_only", "x_target"]:
				series[key] = PackedFloat64Array(window.map(func(s): return s[key]))
			for key in keys:
				row += "%.5f,%.2f," % [_rms(series[key]), _dominant(series[key])]
			var peak := 0.0
			var clamped := 0
			for s in window:
				peak = maxf(peak, absf(s.com_x))
				clamped += 1 if absf(s.trend_contrib) >= 0.999 else 0
			row += "%.5f,%.5f,%.5f,%.5f,%.3f" % [_rms(series.x_measured_only), _rms(series.x_target), _rms(series.com_x), peak,
				float(clamped) / window.size()]
			csv += row + "\n"
			if speed == 15.0:
				var full := "t," + ",".join(keys) + "\n"
				for s in window.slice(0, 360):
					full += "%.4f" % s.t
					for key in keys:
						full += ",%.6f" % s[key]
					full += "\n"
				FileAccess.open(DIR + "/jitter_%s_120hz.csv" % variant.replace(" ", "_"), FileAccess.WRITE).store_string(full)
	print(csv)
	FileAccess.open(DIR + "/jitter_attribution.csv", FileAccess.WRITE).store_string(csv)
