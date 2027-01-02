extends "res://Tools/girc_lateral_characterization.gd"
## Stage 4A: low-speed turns, LEGACY as built (and the same with its sideways pelvis shift off, test configuration only).


func _initialize() -> void:
	var csv := "speed,max_lean_deg,variant,turn,fell_s,fell_side,dx_at_3s_cm,dx_peak_cm,sphere_off_s,pelvis_off_s,off_region_share,roll_at_3s_deg,com_dx_at_3s_cm\n"
	for speed in [4.0, 6.0, 8.0]:
		for lean in [-1.0, 45.0]:
			for variant in ["as built", "no sideways pelvis shift"]:
				for turn in ["left", "right"]:
					var rig = Rig.new(speed)
					var source = Source.install(rig.rider)
					if variant != "as built":
						rig.rider.steering_pose.turn_pelvis_shift = 0.0
						rig.rider.steering_pose.counter_pelvis_shift = 0.0
					var s = rig.bike.controls.spec
					var limit: float = rad_to_deg(s.max_lean_angle) if lean < 0.0 else lean
					if lean > 0.0:
						rig.bike.controls.apply_tuning(deg_to_rad(lean), deg_to_rad(360.0), s.gain_schedule, s.d_filter_alpha, s.max_output_rate, s.max_steering_torque)
					source.recording = true
					var fell := -1.0
					for i in roundi(9.0 / DT):
						var u := command(turn, i * DT)
						rig.bike.controls.set_inputs(u[0], 0.0, u[2])
						if not rig.world.step() or absf(source.rows.back().roll) > 1.2:
							fell = snappedf(i * DT, 0.01)
							break
					var rows: Array = source.rows
					var at: Dictionary = rows[mini(360, rows.size() - 1)]
					var peak := 0.0
					var sphere := -1.0
					var region := -1.0
					var off := 0
					for r in rows:
						if absf(r.lat_pelvis_dx) > absf(peak):
							peak = r.lat_pelvis_dx
						if sphere < 0.0 and r.lat_seat_spheres_over_face < 2:
							sphere = snappedf(r.time, 0.01)
						if not r.lat_pelvis_over_seat:
							off += 1
							if region < 0.0:
								region = snappedf(r.time, 0.01)
					var side: String = "" if fell < 0.0 else ("left" if rows.back().roll > 0.0 else "right")
					csv += ",".join(PackedStringArray([speed, snappedf(limit, 1.0), variant, turn, fell, side, snappedf(at.lat_pelvis_dx * 100, 0.1),
						snappedf(peak * 100, 0.1), sphere, region, snappedf(float(off) / rows.size(), 0.01), snappedf(rad_to_deg(at.lat_bike_roll), 0.1),
						snappedf(at.lat_com_dx * 100, 0.1)].map(func(x): return str(x)))) + "\n"
					if speed == 6.0 and lean < 0.0 and variant == "as built" and turn == "left":
						_trace(DIR + "/trace_6_legacy_left_default.csv", rows)
	print(csv)
	FileAccess.open(DIR + "/low_speed_legacy.csv", FileAccess.WRITE).store_string(csv)
	quit(0)
