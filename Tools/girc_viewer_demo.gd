extends SceneTree
## Scripted ride through Scenes/girc_debug.tscn using only key events (the same path as a person's keyboard), with
## screenshots and a recorded session. Needs a display (e.g. xvfb-run). The only non-key actions are on the viewer itself
## (tab, freeze, record, export).
##   xvfb-run -a godot --path . --rendering-driver opengl3 --script res://Tools/girc_viewer_demo.gd -- --out=/tmp/shots

var out_dir: String = "user://girc_shots"
var scene
var down: Dictionary = {}
var taken: Dictionary = {}
var log_lines: PackedStringArray = []


func _initialize() -> void:
	for a in OS.get_cmdline_user_args():
		if a.begins_with("--out="):
			out_dir = a.trim_prefix("--out=")
	DirAccess.make_dir_recursive_absolute(out_dir)
	_drive()


func _key(code: int, pressed: bool) -> void:
	if down.get(code, false) == pressed:
		return
	down[code] = pressed
	var e := InputEventKey.new()
	e.keycode = code
	e.physical_keycode = code
	e.pressed = pressed
	Input.parse_input_event(e)


func _tap(code: int) -> void:
	_key(code, true)
	_key(code, false)


func _shot(name: String, tab: int = 0) -> void:
	if taken.has(name):
		return
	taken[name] = true
	var view = scene.girc_view
	view._tabs.current_tab = tab
	view.refresh()
	view.toggle_freeze()  # the picture and the logged snapshot are the same update
	await process_frame
	await RenderingServer.frame_post_draw
	root.get_texture().get_image().save_png("%s/%s.png" % [out_dir, name])
	var s: Dictionary = view.shown
	var com: Vector3 = s.balance.desired_com_displacement
	log_lines.append("%s t=%.2f v=%.1f roll=%.1f lat=%.2f decel=%.2f com_x=%.3f brace=%.2f stand=%.2f env=%s brake_input=%.2f" % [
		name, s.time, s.measured.forward_speed.value, rad_to_deg(s.measured.roll.value), s.balance.measurements.lateral_accel_left,
		s.balance.measurements.decel, com.x, s.bracing.total_demand, s.posture.stand, s.environment.status,
		scene.assembly.controls.brake])
	print(log_lines[-1])
	view.toggle_freeze()


func _drive() -> void:
	scene = load("res://Scenes/girc_debug.tscn").instantiate()
	root.add_child(scene)
	await process_frame
	await process_frame
	await _shot("00_start_paused_no_data_yet") if scene.girc_tap.observer.tasks != null else null
	_tap(KEY_SPACE)
	scene.girc_view.toggle_record()
	var gears := 1  # brake-at-rest is done with the clutch held: braking against an engaged clutch stalls the engine
	_tap(KEY_E)
	_key(KEY_SHIFT, true)
	while true:
		await process_frame
		var t: float = scene.world.simulation_time
		var tasks = scene.girc_tap.observer.tasks
		if tasks == null:
			continue
		var v: float = scene.girc_tap.observer.state.forward_speed
		var braking: bool = (t < 0.5) or (t >= 14.0 and t < 14.9) or (t >= 16.5 and t < 17.6)
		var left: bool = (t >= 8.0 and t < 9.6) or (t >= 12.0 and t < 12.8) or (t >= 13.2 and t < 14.9)
		var right: bool = (t >= 10.6 and t < 12.0) or (t >= 12.8 and t < 13.2)
		_key(KEY_S, braking)
		_key(KEY_A, left)
		_key(KEY_D, right)
		_key(KEY_W, t >= 0.5 and not braking and v < 14.0 and scene.assembly.controls.throttle < 0.35)
		if t >= 0.8:
			_key(KEY_SHIFT, false)  # dump the clutch with the throttle open
		if t >= 2.6 and gears == 1:
			gears = 2
			_tap(KEY_E)
		if t >= 0.45:
			await _shot("01_brake_input_at_rest", 1)
		if tasks.posture.stand > 0.12:
			await _shot("02_bump_readiness_events", 3)
		if taken.has("02_bump_readiness_events"):
			await _shot("02b_bump_readiness_prediction", 2)
		for item in [["03_straight", 7.0, 0], ["04_left_entry", 8.25, 0], ["05_left_steady", 9.4, 0], ["06_left_exit", 9.95, 0],
				["07_right_steady", 11.7, 0], ["08_reversal", 12.45, 0], ["09_brake_in_turn", 14.45, 0],
				["10_strong_braking", 17.1, 0], ["11_brake_release", 18.3, 0]]:
			if t >= item[1]:
				await _shot(item[0], item[2])
		if t >= 18.6 and not taken.has("released"):
			taken["released"] = true
			_tap(KEY_H)
		if t >= 18.9:
			await _shot("12_contacts_released", 0)
			break
	var view = scene.girc_view
	view.toggle_record()
	view.review(int(view.source.call().recorder.samples.size() / 2))
	await _shot_review()
	var paths: Array = view.export_session()
	if paths.size() == 2:
		for p in paths:
			DirAccess.copy_absolute(p, "%s/session.%s" % [out_dir, p.get_extension()])
	FileAccess.open(out_dir + "/shots.txt", FileAccess.WRITE).store_string("\n".join(log_lines) + "\n")
	quit(0)


func _shot_review() -> void:
	await process_frame
	await RenderingServer.frame_post_draw
	root.get_texture().get_image().save_png(out_dir + "/13_timeline_review.png")
