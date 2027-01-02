extends "res://Tools/girc_lateral_characterization.gd"
## Stage 4A: search for the reported state, a pelvis that STAYS displaced while the motorcycle survives. LEGACY, as built.
## 12 s: repeated turns / reversals, then straight from t = 8 s. Reported: pelvis offset in the last second.


func _initialize() -> void:
	var patterns: Dictionary = {
		"reversals 1.2 s": func(t): return (1.0 if int((t - 2.0) / 1.2) % 2 == 0 else -1.0) if t >= 2.0 and t < 8.0 else 0.0,
		"taps left": func(t): return (1.0 if int((t - 2.0) / 0.7) % 2 == 0 else 0.0) if t >= 2.0 and t < 8.0 else 0.0,
		"long left": func(t): return 1.0 if t >= 2.0 and t < 8.0 else 0.0,
	}
	var csv := "speed,max_lean_deg,pattern,fell_s,roll_peak_deg,dx_peak_cm,dx_last_second_cm,off_region_share,loaded_last_second\n"
	for speed in [12.0, 18.0, 28.0]:
		for lean in [25.0, 28.0]:
			for pattern in patterns:
				var rig = Rig.new(speed)
				var source = Source.install(rig.rider)
				var s = rig.bike.controls.spec
				rig.bike.controls.apply_tuning(deg_to_rad(lean), deg_to_rad(360.0), s.gain_schedule, s.d_filter_alpha, s.max_output_rate, s.max_steering_torque)
				source.recording = true
				var fell := -1.0
				for i in roundi(12.0 / DT):
					rig.bike.controls.set_inputs(0.12, 0.0, patterns[pattern].call(i * DT))
					if not rig.world.step() or absf(source.rows.back().roll) > 1.2:
						fell = snappedf(i * DT, 0.01)
						break
				var rows: Array = source.rows
				var tail: Array = rows.slice(maxi(rows.size() - 120, 0))
				var last := 0.0
				var loaded := 0
				for r in tail:
					last += r.lat_pelvis_dx / tail.size()
					loaded += 1 if r.lat_support_state == "PELVIS_LOADED" else 0
				var peak := 0.0
				var roll := 0.0
				var off := 0
				for r in rows:
					roll = maxf(roll, absf(r.lat_bike_roll))
					if absf(r.lat_pelvis_dx) > absf(peak):
						peak = r.lat_pelvis_dx
					off += 0 if r.lat_pelvis_over_seat else 1
				csv += ",".join(PackedStringArray([speed, lean, pattern, fell, snappedf(rad_to_deg(roll), 0.1), snappedf(peak * 100.0, 0.1),
					snappedf(last * 100.0, 0.1), snappedf(float(off) / rows.size(), 0.01), snappedf(float(loaded) / tail.size(), 0.01)].map(func(x): return str(x)))) + "\n"
	print(csv)
	FileAccess.open(DIR + "/stuck_search_legacy.csv", FileAccess.WRITE).store_string(csv)
	quit(0)
