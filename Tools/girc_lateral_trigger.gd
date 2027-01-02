extends SceneTree
## Stage 4A follow-up, from the user recordings: does a throttle lift-off, a quick steering flick, or both, unseat the pelvis?
## GIRC_LIVE with steering LIVE, 45 deg / 360 deg/s applied BEFORE live steering is selected. Observation only.
##   godot --headless --path . --script res://Tools/girc_lateral_trigger.gd
const Rig = preload("res://Tests/prediction_rig.gd")
const Source = preload("res://Simulation/Rider/girc/rider_pose_source.gd")
const DT := 1.0/120.0
func _initialize():
	print("speed,longitudinal,event,fell_s,seatN_min,dx_peak_cm,dx_2s_later_cm,pitch_change_deg,arm_limit_share,lean_target_max")
	for speed in [6.0, 8.0, 10.0]:
		for lon in ["PREDICTIVE"]:
			for ev in ["nothing", "lift-off", "flick", "both"]:
				var rig = Rig.new(speed, 1)
				var src = Source.install(rig.rider)
				var s = rig.bike.controls.spec
				rig.bike.controls.apply_tuning(deg_to_rad(45), deg_to_rad(360), s.gain_schedule, s.d_filter_alpha, s.max_output_rate, s.max_steering_torque)
				src.set_mode(Source.Mode.GIRC_LIVE)
				src.set_steering_mode(Source.SteeringMode.LIVE)  # after the limits, so they are the ones copied
				if lon == "PREDICTIVE": src.set_longitudinal(Source.Longitudinal.PREDICTIVE)
				src.recording = true
				var fell := -1.0
				for i in roundi(6.0/DT):
					var t = i*DT
					var thr = 0.0 if (ev in ["lift-off","both"] and t >= 2.5) else 1.0
					var st := 0.0
					if ev in ["flick","both"]:
						if t >= 2.5 and t < 2.75: st = 0.6
						elif t >= 2.75 and t < 3.0: st = -0.6
					rig.bike.controls.set_inputs(thr, 0.0, st)
					if not rig.world.step() or absf(src.rows.back().roll) > 1.2:
						fell = t; break
				var w = src.rows.filter(func(r): return r.time >= 2.5 and r.time < 3.5)
				var nmin := INF; var peak := 0.0; var p0 := 0.0; var pmax := 0.0; var armn := 0
				for r in w:
					nmin = minf(nmin, r.lat_seat_normal_n)
					if absf(r.lat_pelvis_dx) > absf(peak): peak = r.lat_pelvis_dx
					if p0 == 0.0: p0 = r.pitch
					pmax = maxf(pmax, absf(r.pitch - p0))
					armn += 1 if str(r.arm_limited) == "true" else 0
				var later = src.rows[mini(src.rows.size()-1, roundi(5.0/DT))].lat_pelvis_dx
				var lt := 0.0
				for r in src.rows: lt = maxf(lt, absf(r.lean_target))
				print("%d,%s,%s,%.2f,%.0f,%.1f,%.1f,%.1f,%.2f,%.0f" % [speed, lon, ev, fell, nmin, peak*100, later*100, rad_to_deg(pmax), float(armn)/maxi(w.size(),1), rad_to_deg(lt)])
	quit()
