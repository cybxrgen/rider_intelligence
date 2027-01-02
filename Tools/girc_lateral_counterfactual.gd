extends "res://Tools/girc_lateral_characterization.gd"
## Stage 4A attribution: the same legacy turn with parts of the OLD pose system switched off in this run only (test
## configuration, no code or default changed). Asks whether the pelvis movement is needed for the roll runaway.


func _initialize() -> void:
	var csv := "speed,max_lean_deg,variant,fell_s,roll_peak_deg,dx_mean_cm,dx_peak_cm,dx_end_cm,share_pelvis_loaded,com_dx_peak_cm\n"
	for speed in [15.0, 22.0]:
		for lean in [25.0, 30.0, 33.0, 35.0, 45.0]:
			for variant in ["as built", "lift off", "no sideways pelvis shift"]:
				var v := _summary(_variant(speed, lean, variant))
				csv += ",".join(PackedStringArray([speed, lean, variant, v[0], v[1], v[4], v[5], v[6], v[11], v[16]].map(func(x): return str(x)))) + "\n"
	print(csv)
	FileAccess.open(DIR + "/counterfactual_legacy_left.csv", FileAccess.WRITE).store_string(csv)
	quit(0)


func _variant(speed: float, lean: float, variant: String) -> Array:
	var rig = Rig.new(speed)
	var source = Source.install(rig.rider)
	var pose = rig.rider.steering_pose
	if variant == "lift off":
		pose.lift_enabled = false
	elif variant == "no sideways pelvis shift":
		pose.turn_pelvis_shift = 0.0
		pose.counter_pelvis_shift = 0.0
	var s = rig.bike.controls.spec
	rig.bike.controls.apply_tuning(deg_to_rad(lean), deg_to_rad(360.0), s.gain_schedule, s.d_filter_alpha, s.max_output_rate, s.max_steering_torque)
	source.recording = true
	for i in roundi(9.0 / DT):
		var u := command("left", i * DT)
		rig.bike.controls.set_inputs(u[0], u[1], u[2])
		if not rig.world.step() or absf(source.rows.back().roll) > 1.2:
			break
	return source.rows
