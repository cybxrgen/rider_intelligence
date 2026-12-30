extends CanvasLayer
## GIRC shadow planner viewer. Renders snapshot dictionaries and nothing else: no planner logic, no access to the
## simulation, no parameter controls. F9 show/hide, F10 freeze the DISPLAY (the simulation keeps running).

const REFRESH: float = 0.1
## Display thresholds only (they colour a row; the value is always shown).
const SHOWN_ACTIVE: float = 0.02
const SHOWN_ACTIVE_M: float = 0.005
const GREEN := "#6fdc6f"
const GREY := "#9a9a9a"
const ORANGE := "#ffb347"
const RED := "#ff5c5c"
const CYAN := "#6fd0ff"


class ComPlot:
	extends Control
	var target: Vector3 = Vector3(NAN, NAN, NAN)
	## True while the rider pose source is in GIRC_LIVE.
	var live: bool = false

	func _draw() -> void:
		var centre := Vector2(size.x * 0.5, size.y * 0.5)
		var scale: float = (size.y * 0.42) / 0.12
		draw_rect(Rect2(centre - Vector2(0.12, 0.08) * scale, Vector2(0.24, 0.16) * scale), Color(0.6, 0.6, 0.6), false, 1.0)
		draw_line(centre - Vector2(0.14 * scale, 0), centre + Vector2(0.14 * scale, 0), Color(0.35, 0.35, 0.35))
		draw_line(centre - Vector2(0, 0.1 * scale), centre + Vector2(0, 0.1 * scale), Color(0.35, 0.35, 0.35))
		var font := ThemeDB.fallback_font
		draw_string(font, Vector2(6, 14), ("LIVE" if live else "SHADOW") + " target, CHASSIS frame (leans with bike), from seated neutral. " + ("Pose may apply only part of it." if live else "Rider NOT moved."),
			HORIZONTAL_ALIGNMENT_LEFT, -1, 11, Color(1, 0.7, 0.3))
		draw_string(font, centre + Vector2(0.125 * scale, 4), "R", HORIZONTAL_ALIGNMENT_LEFT, -1, 11)
		draw_string(font, centre - Vector2(0.135 * scale, -4), "L", HORIZONTAL_ALIGNMENT_LEFT, -1, 11)
		if target.is_finite():
			draw_circle(centre + Vector2(target.x, target.z) * scale, 5.0, Color(0.45, 0.85, 0.45))
		else:
			draw_string(font, centre + Vector2(-32, -6), "UNAVAILABLE", HORIZONTAL_ALIGNMENT_LEFT, -1, 12, Color(1, 0.4, 0.4))


## Set by the owner: returns the live tap (or null). The view only asks it for snapshots and recorder access.
var source: Callable = func(): return null
var frozen: bool = false
var live: bool = false
var shown: Dictionary = {}
var captured: Array = []
var refresh_us: int = 0

var _elapsed: float = REFRESH
var _review: int = -1
var _panel: PanelContainer = PanelContainer.new()
var _tabs: TabContainer = TabContainer.new()
var _texts: Dictionary = {}
var _status: Label = Label.new()
var _timeline: HSlider = HSlider.new()
var _record_button: Button
var _plot: ComPlot = ComPlot.new()


func _init() -> void:
	_panel.anchor_left = 1.0
	_panel.anchor_right = 1.0
	_panel.anchor_bottom = 1.0
	_panel.offset_left = -640.0
	var back := StyleBoxFlat.new()
	back.bg_color = Color(0.05, 0.06, 0.08, 0.9)
	_panel.add_theme_stylebox_override("panel", back)
	add_child(_panel)
	var box := VBoxContainer.new()
	_panel.add_child(box)
	var bar := HBoxContainer.new()
	box.add_child(bar)
	_button(bar, "Live / Freeze [F10]", toggle_freeze)
	_button(bar, "Capture", capture)
	_record_button = _button(bar, "Record", toggle_record)
	_button(bar, "Record 120 Hz", toggle_record.bind(1))
	_button(bar, "Export", export_session)
	_status.add_theme_font_size_override("font_size", 12)
	_status.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	box.add_child(_status)
	_timeline.focus_mode = Control.FOCUS_NONE
	_timeline.step = 1.0
	_timeline.value_changed.connect(review)
	box.add_child(_timeline)
	_plot.custom_minimum_size = Vector2(0, 130)
	box.add_child(_plot)
	_tabs.size_flags_vertical = Control.SIZE_EXPAND_FILL
	_tabs.tab_focus_mode = Control.FOCUS_NONE
	box.add_child(_tabs)
	for name in ["Tasks", "Measurements", "Prediction", "Events"]:
		var text := RichTextLabel.new()
		text.name = name
		text.bbcode_enabled = true
		text.focus_mode = Control.FOCUS_NONE
		text.add_theme_font_size_override("normal_font_size", 13)
		text.add_theme_font_size_override("bold_font_size", 13)
		_tabs.add_child(text)
		_texts[name] = text


func _button(bar: HBoxContainer, label: String, action: Callable) -> Button:
	var b := Button.new()
	b.text = label
	b.focus_mode = Control.FOCUS_NONE  # driving keys (Space, arrows) must never press a button
	b.pressed.connect(action)
	bar.add_child(b)
	return b


func _unhandled_key_input(event: InputEvent) -> void:
	if event is InputEventKey and event.pressed and not event.echo:
		if event.keycode == KEY_F9:
			visible = not visible
		elif event.keycode == KEY_F10:
			toggle_freeze()


func _process(delta: float) -> void:
	_elapsed += delta
	if not visible or _elapsed < REFRESH:
		return
	_elapsed = 0.0
	refresh()


## One display update from the newest snapshot (unless frozen or reviewing).
func refresh(context: Dictionary = {}) -> void:
	var tap = source.call()
	var started: int = Time.get_ticks_usec()
	if tap != null and not frozen and _review < 0:
		shown = tap.observer.snapshot()
		context = tap.context()
	if not shown.is_empty():
		render(shown, context)
	if tap != null:
		var n: int = tap.recorder.samples.size()
		_timeline.max_value = maxi(n - 1, 0)
		var mode: String = "REVIEW sample %d/%d" % [_review + 1, n] if _review >= 0 else ("FROZEN display" if frozen else "LIVE")
		_status.text = "%s | %s %d samples | captured %d | t = %.3f s | refresh %d us" % [mode,
			"RECORDING" if tap.recorder.recording else "recorded", n, captured.size(), shown.get("time", NAN), refresh_us]
	refresh_us = Time.get_ticks_usec() - started


func toggle_freeze() -> void:
	frozen = not frozen
	_review = -1


func capture() -> void:
	if not shown.is_empty():
		captured.append(shown.duplicate(true))


## `stride` = fixed steps per sample: 6 (20 Hz, 60 s) or 1 (every step, 10 s) for oscillation diagnosis.
func toggle_record(stride: int = 6) -> void:
	var tap = source.call()
	if tap == null:
		return
	if tap.recorder.recording:
		tap.recorder.stop()
	else:
		_review = -1
		frozen = false
		tap.recorder.stride = stride
		tap.recorder.start({"engine": Engine.get_version_info().string, "physics_dt": tap.bike.world.config.fixed_timestep,
			"sample_stride": stride, "started_at_s": tap.bike.world.simulation_time,
			"parameters": tap.observer.planner.parameters()})
	_record_button.text = "Stop" if tap.recorder.recording else "Record"


## Timeline scrubbing over the recorded samples; moving to the last one stays in review.
func review(value: float) -> void:
	var tap = source.call()
	if tap == null or tap.recorder.samples.is_empty():
		return
	_review = clampi(int(value), 0, tap.recorder.samples.size() - 1)
	shown = tap.recorder.samples[_review].snapshot
	_timeline.max_value = tap.recorder.samples.size() - 1
	_timeline.set_value_no_signal(_review)
	_status.text = "REVIEW sample %d/%d | t = %.3f s" % [_review + 1, tap.recorder.samples.size(), shown.time]
	render(shown, tap.recorder.samples[_review].driver_input_context)


func export_session() -> Array:
	var tap = source.call()
	if tap == null:
		return []
	DirAccess.make_dir_recursive_absolute("user://girc_sessions")
	var paths: Array = tap.recorder.export("user://girc_sessions/session_%d" % int(Time.get_unix_time_from_system()))
	_status.text = "export failed (nothing recorded?)" if paths.is_empty() else "exported " + ProjectSettings.globalize_path(paths[0])
	_elapsed = -3.0
	return paths


static func _c(color: String, text: String) -> String:
	return "[color=%s]%s[/color]" % [color, text]


static func _n(value, format: String = "%+.3f") -> String:
	if value is Vector3:
		return "(%s, %s, %s)" % [_n(value.x, format), _n(value.y, format), _n(value.z, format)]
	if value == null or (value is float and not is_finite(value)):
		return _c(ORANGE, "n/a")
	return format % value if value is float else str(value)


static func _tag(block_valid: bool, value: float, eps: float = SHOWN_ACTIVE) -> String:
	if not block_valid:
		return _c(RED, "INVALID    ")
	if not is_finite(value):
		return _c(ORANGE, "UNAVAILABLE")
	return _c(GREEN, "ACTIVE     ") if absf(value) > eps else _c(GREY, "inactive   ")


func render(s: Dictionary, context: Dictionary) -> void:
	_texts.Tasks.text = tasks_text(s, live)
	_texts.Measurements.text = measurements_text(s, context)
	_texts.Prediction.text = prediction_text(s)
	_texts.Events.text = events_text(s)
	_plot.target = s.balance.desired_com_displacement
	_plot.live = live
	_plot.queue_redraw()


static func tasks_text(s: Dictionary, live: bool = false) -> String:
	var b: Dictionary = s.balance
	var p: Dictionary = s.posture
	var br: Dictionary = s.bracing
	var com: Vector3 = b.desired_com_displacement
	var m: Dictionary = b.measurements
	var out := "[b]%s[/b]\n\n" % ("GIRC_LIVE: these objectives drive the rider pose (gated; standing is never executed)" if live
		else "SHADOW ONLY: nothing here moves the rider or motorcycle")
	out += "[b]BALANCE[/b] %s confidence %.2f\n" % [_tag(b.valid, com.x, SHOWN_ACTIVE_M), b.confidence]
	out += "  COM shift x %s m (+right), z %s m (+rear)\n  velocity x %s, z %s m/s\n" % [_n(com.x), _n(com.z),
		_n(b.desired_com_velocity.x), _n(b.desired_com_velocity.z)]
	var k: Dictionary = b.contributions
	out += "  the dot is a CHASSIS-frame offset from the seated neutral (leans with the bike): not world space, not the measured COM\n"
	out += "  [b]sideways[/b] (balance only)\n   measured lateral %s m/s² (+left), trend %s m/s³\n   + trend lead %s → effective %s m/s²\n" % [
		_n(k.lateral_accel_left), _n(k.lateral_trend, "%+.1f"), _n(k.trend_contribution), _n(k.effective_lateral)]
	out += "   target from measured alone %s, with lead %s, shown (rate-limited) %s m\n" % [_n(k.target_from_measured_x, "%+.4f"),
		_n(k.target_x, "%+.4f"), _n(k.final_x, "%+.4f")]
	out += "  [b]fore/aft[/b] (measured deceleration, never the brake input)\n   braking %s + driving %s → %s, shown %s m\n" % [
		_n(k.z_from_braking, "%+.4f"), _n(k.z_from_driving, "%+.4f"), _n(k.target_z, "%+.4f"), _n(k.final_z, "%+.4f")]
	out += "  posture and bracing add nothing else to the dot\n"
	out += "  roll %s rad, rate %s | turn rate %s rad/s | steer %s rad, rate %s\n  speed %s m/s | forward accel %s m/s² | roll − load angle %s rad\n\n" % [
		_n(m.roll), _n(m.roll_rate), _n(m.turn_rate), _n(m.steering_angle), _n(m.steering_rate), _n(m.forward_speed, "%.1f"),
		_n(m.long_accel_forward), _n(m.roll_minus_load_angle)]
	out += "[b]POSTURE[/b]\n"
	for key in ["neutral", "tuck", "crouch", "stand", "brace", "transition"]:
		out += "  %s %-10s %s\n" % [_tag(p.valid, p[key]), key, _n(p[key], "%.2f")]
	var i: Dictionary = br.inputs
	out += "\n[b]BRACING[/b] %s total %s\n  trunk %s  hip %s  legs %s  arms %s\n" % [_tag(br.valid, br.total_demand),
		_n(br.total_demand, "%.2f"), _n(br.trunk_demand, "%.2f"), _n(br.hip_demand, "%.2f"), _n(br.leg_support_demand, "%.2f"),
		_n(br.arm_support_demand, "%.2f")]
	out += "  because: measured decel %s m/s² (trend %s), braking %s, driving %s, vertical %s\n\n" % [_n(i.decel),
		_n(i.decel_trend, "%+.1f"), _n(i.braking, "%.2f"), _n(i.driving, "%.2f"), _n(i.vertical, "%.2f")]
	out += "[b]SUPPORT[/b] support_valid %s (coverage %.2f)\n" % [_c(GREEN if s.load.support_valid else ORANGE,
		str(s.load.support_valid)), s.load.coverage]
	for name in s.support:
		var c: Dictionary = s.support[name]
		out += "  %-10s %s load %s N  role %.2f\n" % [name, _c(GREEN, "loaded  ") if c.available and c.loaded else (
			_c(GREY, "unloaded") if c.available else _c(RED, "RELEASED")), _n(c.load_n, "%.0f"), c.role]
	out += "  (a released hand or foot may still rest on its support: that load is shown, but it gets no role)\n"
	var e: Dictionary = s.event_readiness
	out += "\n[b]EVENT READINESS[/b] %s readiness %s\n  event %s, time to it %s s  %s\n" % [
		_c(ORANGE, "UNAVAILABLE") if not e.validity else _tag(true, e.standing_readiness), _n(e.standing_readiness, "%.2f"),
		"#%d" % e.event_identity if e.event_identity >= 0 else "none", _n(e.time_to_event, "%.2f"), e.reason]
	return out


static func measurements_text(s: Dictionary, context: Dictionary) -> String:
	var out := "[b]MEASURED[/b]  %s\n" % s.frames
	for name in ["forward_speed", "linear_velocity", "linear_accel", "roll", "pitch", "yaw", "angular_velocity",
			"angular_accel", "gravity", "steering_angle", "front_contact", "rear_contact", "seat_load", "peg_load_left",
			"peg_load_right", "grip_load_left", "grip_load_right"]:
		var f: Dictionary = s.measured[name]
		out += "  %-17s %s %s [%s]%s\n" % [name, _n(f.value), f.unit, f.frame, "" if f.valid else _c(RED, " INVALID")]
	var l: Dictionary = s.load
	var m: Dictionary = s.balance.measurements
	out += "\n[b]DERIVED[/b]\n  apparent gravity, chassis %s m/s²\n  apparent gravity, world   %s m/s²\n" % [
		_n(l.apparent_gravity_chassis, "%+.2f"), _n(l.apparent_gravity_world, "%+.2f")]
	out += "  longitudinal %s (chassis; includes pitch gravity)\n  lateral %s (chassis; near 0 in a coordinated turn)\n  vertical %s m/s²\n" % [
		_n(l.longitudinal), _n(l.lateral), _n(l.vertical)]
	out += "  lateral accel, world, + left %s m/s²\n  inertial deceleration %s m/s²\n  turn rate %s rad/s\n" % [
		_n(m.lateral_accel_left), _n(m.decel), _n(m.turn_rate)]
	out += "\n" + _c(CYAN, "[b]DRIVER INPUT (context only; the planner never reads it)[/b]") + "\n"
	out += "  throttle %s  brake %s  steering %s\n" % [_n(context.get("throttle"), "%.2f"), _n(context.get("brake"), "%.2f"),
		_n(context.get("steering_command"), "%+.2f")]
	out += "  A pressed brake is not deceleration: see 'inertial deceleration' above.\n"
	if not s.unavailable.is_empty():
		out += "\n" + _c(ORANGE, "Unavailable: " + ", ".join(PackedStringArray(s.unavailable))) + "\n"
	return out


static func prediction_text(s: Dictionary) -> String:
	var p: Dictionary = s.prediction
	var out := _c(CYAN, "[b]PREDICTED (not measured). No objective uses any forecast.[/b]") + "\n"
	out += "base path validity %d, divergence %.2f (diagnostic)\n" % [p.base_validity, p.divergence]
	out += "[b]Lateral load: MEASURED ONLY[/b] (no validated forecast)\n"
	out += "Longitudinal load, roll, roll rate, pitch, steering: measured only\n\n"
	out += "signal         horizon   value                 valid  conf*  planner may use\n"
	for f in p.forecasts:
		var value: String = _n(f.value, "%+.2f")
		var note: String = _c(GREEN, "yes (shadow)") if f.permitted else _c(RED, "no") + " " + str(f.rejected_because)
		out += "%-14s %4.2f s   %s   %s   %.2f   %s\n" % [f.signal, f.horizon, value, "y" if f.valid else "n", f.confidence, note]
	out += "\n* heuristic, uncalibrated. Permission comes from the validation policy, never from confidence.\n"
	return out


static func events_text(s: Dictionary) -> String:
	var env: Dictionary = s.environment
	var colour: String = {"CLEAR": GREEN, "ENCOUNTERS": CYAN, "UNKNOWN": ORANGE}[env.status]
	var meaning: String = {"CLEAR": "evaluated; nothing found along the predicted path up to %.1f s" % env.clear_time,
		"ENCOUNTERS": "known obstacle(s) ahead", "UNKNOWN": "NOT verified clear (unavailable, incomplete or stale)"}[env.status]
	var out := "[b]ENVIRONMENT %s[/b]  %s\n" % [_c(colour, env.status), meaning]
	out += "provider %s, age %s s, queries %d, intersections %d, last update %d us, every %d steps\n" % [
		"attached" if env.attached else _c(RED, "NOT ATTACHED"), _n(env.age, "%.3f"), env.segment_queries, env.intersections,
		env.update_us, env.stride_steps]
	var e: Dictionary = s.event_readiness
	out += "\n[b]STANDING READINESS[/b] %s   braking factor %s\n%s\n" % [_n(e.standing_readiness, "%.2f") if e.validity else
		_c(ORANGE, "UNAVAILABLE"), _n(e.braking_factor, "%.2f"), e.reason]
	for ev in env.events:
		out += "\n[b]event #%d[/b]  observations %d  %s  %s\n" % [ev.identity, ev.observations,
			_c(GREEN, "accepted") if ev.accepted else _c(ORANGE, "not accepted"), "KNOWN" if ev.known else _c(ORANGE, "UNKNOWN")]
		out += "  time to contact %s s  height %s m  length %s m\n  confidence %.2f  age %.3f s  sources %s\n" % [
			_n(ev.time_to_contact, "%.2f"), _n(ev.height, "%.3f"), _n(ev.length, "%.2f"), ev.confidence, ev.age,
			str(ev.source_ids)]
		for reason in ev.estimator_reasons:
			out += "  estimator: " + _c(ORANGE, reason) + "\n"
		for reason in ev.rejection:
			out += "  gate failed: " + _c(RED, reason) + "\n"
		if ev.rejection.is_empty():
			out += "  " + _c(GREEN, "all gates pass") + " (readiness %.2f)\n" % ev.readiness
	return out
