extends SceneTree
## Stage 4A: scripted lateral scenarios on the real motorcycle and rider, recorded through RiderPoseSource (observe only).
## LEGACY = old pose system rides. LIVE = GIRC_LIVE pose + experimental steering effort LIVE (a different control path).
## "max" = the F4 panel's limits, 45 deg lean and 360 deg/s. +x right, + roll left, steering command + left.
##   godot --headless --path . --script res://Tools/girc_lateral_characterization.gd -- [speed=15]
## Writes Tests/girc_lateral/summary_<speed>.csv and a 120 Hz trace (lat_ columns) for the aggressive turns.

const Rig = preload("res://Tests/prediction_rig.gd")
const Source = preload("res://Simulation/Rider/girc/rider_pose_source.gd")
const DT: float = 1.0 / 120.0
const DIR: String = "res://Tests/girc_lateral"


static func command(name: String, t: float) -> Array:
	var turn := 0.0
	var brake := 0.0
	match name:
		"left", "brake_left": turn = 1.0 if t >= 2.0 and t < 7.0 else 0.0
		"right", "brake_right": turn = -1.0 if t >= 2.0 and t < 7.0 else 0.0
		"left_right": turn = 0.0 if t < 2.0 else (1.0 if t < 4.5 else (-1.0 if t < 7.0 else 0.0))
		"right_left": turn = 0.0 if t < 2.0 else (-1.0 if t < 4.5 else (1.0 if t < 7.0 else 0.0))
	if name.begins_with("brake") and t >= 4.0 and t < 5.5:
		brake = 0.3
	return [0.12, brake, turn]


## LEGACY settings sweep: where does the pelvis stay displaced? One 5 s left turn then release, per speed / lean / rate.
func _sweep() -> void:
	var csv := "speed,max_lean_deg,lean_rate_deg_s,fell_s,roll_peak_deg,dx_peak_cm,dx_end_cm,first_sphere_off_s,pelvis_off_region_s,share_pelvis_loaded,share_no_seat,com_dx_peak_cm,recovered\n"
	for speed in [10.0, 15.0, 22.0, 30.0]:
		for lean in [35.0, 40.0, 45.0]:
			for rate in [90.0, 360.0]:
				var rows := _run(speed, "LEGACY", "default", "left", lean, rate)
				var v := _summary(rows)
				var fell: bool = v[0] > 0.0
				csv += ",".join(PackedStringArray([speed, lean, rate, v[0], v[1], v[5], v[6], v[8], v[9], v[11], v[12], v[16],
					"" if fell else str(absf(v[6]) < 2.0)].map(func(x): return str(x)))) + "\n"
				if speed == 15.0 and rate == 360.0 and lean == 45.0:
					_trace(DIR + "/trace_15_legacy_left_45_360.csv", rows)
	print(csv)
	FileAccess.open(DIR + "/sweep_legacy_left.csv", FileAccess.WRITE).store_string(csv)
	quit(0)


func _initialize() -> void:
	if OS.get_cmdline_user_args().has("sweep"):
		_sweep()
		return
	var speed := 15.0
	for a in OS.get_cmdline_user_args():
		if a.begins_with("speed="):
			speed = float(a.trim_prefix("speed="))
	var head := ["mode", "setting", "scenario", "fell_s", "roll_peak_deg", "torso_rel_peak_deg", "torso_world_over_bike", "dx_mean_cm",
		"dx_peak_cm", "dx_end_cm", "vx_peak_cm_s", "first_sphere_off_s", "pelvis_off_region_s", "share_off_region", "share_pelvis_loaded",
		"share_no_seat", "share_friction_at_limit", "share_legacy_lifting", "com_dx_mean_cm", "com_dx_peak_cm", "com_pelvis_share",
		"outward_share", "lift_peak"]
	var csv := ",".join(head) + "\n"
	for setting in ["default", "max"]:
		for mode in ["LEGACY", "LIVE"]:
			for name in ["neutral", "left", "right", "left_right", "right_left", "brake_left", "brake_right"]:
				var rows := _run(speed, mode, setting, name)
				csv += ",".join(PackedStringArray([mode, setting, name] + _summary(rows).map(func(v): return str(v)))) + "\n"
				if setting == "max" and name in ["left", "right", "left_right"]:
					_trace("%s/trace_%d_%s_%s.csv" % [DIR, speed, mode.to_lower(), name], rows)
	print(csv)
	FileAccess.open("%s/summary_%d.csv" % [DIR, speed], FileAccess.WRITE).store_string(csv)
	quit(0)


func _run(speed: float, mode: String, setting: String, name: String, lean: float = 45.0, rate: float = 360.0) -> Array:
	var rig = Rig.new(speed)
	var source = Source.install(rig.rider)
	if mode == "LIVE":
		source.set_mode(Source.Mode.GIRC_LIVE)
		source.set_steering_mode(Source.SteeringMode.LIVE)
		if name.begins_with("brake"):
			source.set_longitudinal(Source.Longitudinal.REACTIVE)  # the validated longitudinal response, unchanged
	if setting == "max" or lean != 45.0 or rate != 360.0 or OS.get_cmdline_user_args().has("sweep"):
		var s = rig.bike.controls.spec
		rig.bike.controls.apply_tuning(deg_to_rad(lean), deg_to_rad(rate), s.gain_schedule, s.d_filter_alpha, s.max_output_rate, s.max_steering_torque)
	source.recording = true
	for i in roundi(9.0 / DT):
		var u := command(name, i * DT)
		rig.bike.controls.set_inputs(u[0], u[1], u[2])
		if not rig.world.step() or absf(source.rows.back().roll) > 1.2:
			break
	return source.rows


func _summary(rows: Array) -> Array:
	var fell := -1.0
	var last: Dictionary = rows.back()
	if rows.size() < roundi(9.0 / DT):
		fell = snappedf(last.time, 0.01)
	var window: Array = rows.filter(func(r): return r.time >= 2.0 and r.time < 7.0 and r.has("lat_pelvis_dx"))
	var roll_peak := 0.0
	var rel_peak := 0.0
	var ratio := 0.0
	var ratio_n := 0
	var dx := 0.0
	var dx_peak := 0.0
	var vx_peak := 0.0
	var sphere_off := -1.0
	var region_off := -1.0
	var off := 0
	var loaded := 0
	var none := 0
	var limit := 0
	var lifting := 0
	var com := 0.0
	var com_peak := 0.0
	var com_pelvis := 0.0
	var outward := 0
	var leaning := 0
	var lift_peak := 0.0
	for r in window:
		roll_peak = maxf(roll_peak, absf(r.lat_bike_roll))
		rel_peak = maxf(rel_peak, absf(r.lat_torso_chassis_roll))
		if absf(r.lat_bike_horizon_roll) > 0.17 and is_finite(r.lat_torso_horizon_roll):
			ratio += r.lat_torso_horizon_roll / r.lat_bike_horizon_roll
			ratio_n += 1
		dx += r.lat_pelvis_dx
		if absf(r.lat_pelvis_dx) > absf(dx_peak):
			dx_peak = r.lat_pelvis_dx
		vx_peak = maxf(vx_peak, absf(r.lat_pelvis_vx))
		if sphere_off < 0.0 and r.lat_seat_spheres_over_face < 2:
			sphere_off = snappedf(r.time, 0.01)
		if not r.lat_pelvis_over_seat:
			off += 1
			if region_off < 0.0:
				region_off = snappedf(r.time, 0.01)
		loaded += 1 if r.lat_support_state == "PELVIS_LOADED" else 0
		none += 1 if r.lat_support_state == "NO_SEAT_CONTACT" else 0
		limit += 1 if r.lat_friction_state == "AT_LIMIT" else 0
		if is_finite(r.lat_legacy_lift):
			lifting += 1 if r.lat_legacy_lift > 0.01 else 0
			lift_peak = maxf(lift_peak, r.lat_legacy_lift)
		com += r.lat_com_dx
		if absf(r.lat_com_dx) > absf(com_peak):
			com_peak = r.lat_com_dx
		com_pelvis += absf(r.lat_com_dx_pelvis) / maxf(absf(r.lat_com_dx), 1.0e-4)
		# Outward = away from the turn: leaning left (+), pelvis right (+x).
		if absf(r.lat_bike_roll) > 0.17:
			leaning += 1
			outward += 1 if r.lat_pelvis_dx * r.lat_bike_roll > 0.0 else 0
	var n: int = maxi(window.size(), 1)
	var end: float = last.get("lat_pelvis_dx", NAN)
	return [fell, snappedf(rad_to_deg(roll_peak), 0.1), snappedf(rad_to_deg(rel_peak), 0.1), snappedf(ratio / ratio_n, 0.01) if ratio_n > 0 else "",
		snappedf(100.0 * dx / n, 0.1), snappedf(100.0 * dx_peak, 0.1), snappedf(100.0 * end, 0.1), snappedf(100.0 * vx_peak, 1.0),
		sphere_off, region_off, snappedf(float(off) / n, 0.01), snappedf(float(loaded) / n, 0.01), snappedf(float(none) / n, 0.01),
		snappedf(float(limit) / n, 0.01), snappedf(float(lifting) / n, 0.01), snappedf(100.0 * com / n, 0.1), snappedf(100.0 * com_peak, 0.1),
		snappedf(com_pelvis / n, 0.01), snappedf(float(outward) / leaning, 0.01) if leaning > 0 else "", snappedf(lift_peak, 0.01)]


func _trace(path: String, rows: Array) -> void:
	var file := FileAccess.open(path, FileAccess.WRITE)
	var keys: Array = rows.back().keys().filter(func(k): return k.begins_with("lat_"))
	keys.append_array(["mode", "steering_mode", "longitudinal"])
	file.store_csv_line(PackedStringArray(keys))
	for row in rows:
		file.store_csv_line(PackedStringArray(keys.map(func(k): return str(row.get(k, "")))))
