extends SceneTree
## Gate C (tool): steering-only closed loop on the free prototype. Args after --: key=value overrides of the effort controller,
## speeds=10,15 script=straight|turns|release csv=/path
const Rig = preload("res://Tests/prediction_rig.gd")
const Source = preload("res://Simulation/Rider/girc/rider_pose_source.gd")
const DT: float = 1.0 / 120.0


static func command(script: String, t: float) -> float:
	match script:
		"left": return 0.5 if t >= 2.0 and t < 7.0 else 0.0
		"right": return -0.5 if t >= 2.0 and t < 7.0 else 0.0
		"reverse": return 0.0 if t < 2.0 else (0.5 if t < 5.0 else (-0.5 if t < 8.0 else 0.0))
		"full": return 0.0 if t < 2.0 else (1.0 if t < 5.0 else (-1.0 if t < 8.0 else 0.0))
		"slalom": return 0.0 if t < 2.0 or t > 10.0 else (0.5 if int((t - 2.0) / 1.5) % 2 == 0 else -0.5)
	return 0.0


func _initialize() -> void:
	var args := {"speeds": "15", "script": "straight", "seconds": "12", "mode": "live", "pose": "neutral", "brake": "0"}
	for a in OS.get_cmdline_user_args():
		var kv: PackedStringArray = a.split("=")
		args[kv[0]] = kv[1]
	for speed_text in args.speeds.split(","):
		for script in args.script.split(","):
			_ride(float(speed_text), script, args)
	quit()


func _ride(speed: float, script: String, args: Dictionary) -> void:
	var rig = Rig.new(speed)
	var source = Source.install(rig.rider)
	source.set_mode(Source.Mode.GIRC_LIVE)
	source.neutral_posture = args.pose == "neutral"
	for k in args:
		if k != "script" and source.effort.get(k) != null:
			source.effort.set(k, float(args[k]))
		if k.begins_with("m_"):
			source.mapper.set(k.substr(2), float(args[k]))
	if args.mode == "live":
		source.set_steering_mode(Source.SteeringMode.LIVE)
	source.recording = true
	var steps: int = roundi(float(args.seconds) / DT)
	var fell := -1.0
	var saturated := 0
	var last_window: Array = []
	var peak_roll := 0.0
	var track := 0.0
	var tracked := 0
	for i in steps:
		var t: float = i * DT
		rig.bike.controls.set_inputs(0.0, float(args.brake) if t > 4.0 and t < 6.0 else 0.0, command(script, t))
		if not rig.world.step():
			fell = t
			break
		var row: Dictionary = source.rows.back()
		for n in ["shoulder_r", "elbow_r", "wrist_r", "shoulder_l", "elbow_l", "wrist_l"]:
			saturated += 1 if row[n + "_saturated"] else 0
		peak_roll = maxf(peak_roll, absf(row.roll))
		if absf(row.roll) > 1.0:
			fell = t
			break
		if t > 1.0:
			track += pow(row.roll - source.effort.lean_target, 2.0)
			tracked += 1
		if t > float(args.seconds) - 2.0:
			last_window.append([row.steering, row.roll, row.desired_effort])
	var std: Array = [0.0, 0.0, 0.0]
	var mean: Array = [0.0, 0.0, 0.0]
	for j in 3:
		for r in last_window:
			mean[j] += r[j] / last_window.size()
		for r in last_window:
			std[j] += pow(r[j] - mean[j], 2.0) / last_window.size()
	var end: Dictionary = source.rows.back()
	print("v%4.0f %-8s fell %5.2f peakroll %.3f trackrms %.4f | tail bar %.5f/%.5f roll %.4f/%.4f tau_std %.2f | sat %d held %s v_end %.1f" % [
		speed, script, fell, peak_roll, sqrt(track / maxi(tracked, 1)), mean[0], sqrt(std[0]), mean[1], sqrt(std[1]), sqrt(std[2]), saturated, rig.rider.hands_gripped(), end.speed])
	if args.has("csv"):
		source.export_csv("%s_%d_%s.csv" % [args.csv, int(speed), script])
