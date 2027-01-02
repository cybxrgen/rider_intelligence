extends CanvasLayer
## Stage 4A diagnostic panel: the seat face seen from above with the pelvis and rider COM on it, and the lateral readings.
## Display only. Its Tap is a force provider that applies NO force and samples the observer once per step.

const LateralObserver = preload("res://Simulation/Rider/girc/rider_lateral_observer.gd")


class Tap:
	extends "res://Simulation/Core/sim_force_provider.gd"
	var bike
	var rider
	var source
	var observer
	var latest: Dictionary = {}

	func _init(p_bike, p_rider, p_source) -> void:
		bike = p_bike
		rider = p_rider
		source = p_source
		observer = LateralObserver.new(p_rider)

	func apply_forces(_dt: float, _config) -> void:
		latest = observer.sample(bike, rider, source)


class Diagram:
	extends Control
	var tap = null

	func _draw() -> void:
		if tap == null or tap.latest.is_empty() or not tap.latest.has("pelvis_x"):
			return
		var s: Dictionary = tap.latest
		var o = tap.observer
		var scale: float = 360.0  # pixels per metre
		var centre := Vector2(size.x * 0.5, size.y * 0.5)
		var half := Vector2(o.half_width, 0.36) * scale
		draw_rect(Rect2(centre - half, half * 2.0), Color(0.6, 0.6, 0.6), false, 2.0)
		draw_line(centre - Vector2(0, half.y), centre + Vector2(0, half.y), Color(0.35, 0.35, 0.35))
		var font := ThemeDB.fallback_font
		draw_string(font, Vector2(6, 14), "Seat = top face of the chassis box, from above (forward up)", HORIZONTAL_ALIGNMENT_LEFT, -1, 11)
		var reference: Vector3 = o.reference_pelvis
		var at := func(x: float, z: float) -> Vector2: return centre + Vector2(x, clampf(z - reference.z, -0.4, 0.4)) * scale
		draw_arc(at.call(reference.x, reference.z), 5.0, 0.0, TAU, 12, Color(0.6, 0.6, 0.6))
		for side in ["left", "right"]:
			if s.has("sphere_%s_x" % side):
				var loaded: bool = s["sphere_%s_normal_n" % side] > 0.0
				draw_arc(at.call(s["sphere_%s_x" % side], s.pelvis_z), 0.08 * scale, 0.0, TAU, 24,
					Color(0.4, 0.85, 0.4) if loaded else Color(1.0, 0.6, 0.2), 2.0)
		draw_circle(at.call(s.pelvis_x, s.pelvis_z), 5.0, Color(1, 1, 1))
		draw_circle(at.call(s.com_x, s.pelvis_z + 0.12), 5.0, Color(0.4, 0.8, 1.0))


var tap = null
var _text: Label = Label.new()
var _diagram: Diagram = Diagram.new()


func _init() -> void:
	var panel := PanelContainer.new()
	panel.anchor_top = 1.0
	panel.anchor_bottom = 1.0
	panel.offset_top = -600.0
	panel.offset_right = 470.0
	add_child(panel)
	var box := VBoxContainer.new()
	panel.add_child(box)
	_diagram.custom_minimum_size = Vector2(460, 300)
	box.add_child(_diagram)
	_text.add_theme_font_size_override("font_size", 12)
	box.add_child(_text)
	visible = false


static func _f(value, scale: float = 1.0, format: String = "%+.1f") -> String:
	if value == null or (value is float and not is_finite(value)):
		return "n/a"
	return format % (value * scale)


func _process(_delta: float) -> void:
	if not visible or tap == null or tap.latest.is_empty():
		return
	_diagram.tap = tap
	_diagram.queue_redraw()
	_text.text = describe(tap.latest)


static func describe(s: Dictionary) -> String:
	var d := 180.0 / PI
	var out := "LATERAL (read only). + roll = left, + x = right\n"
	out += "bike roll %s° rate %s°/s | lat accel %s m/s² (+left) | %s m/s\n" % [_f(s.bike_roll, d), _f(s.bike_roll_rate, d),
		_f(s.lat_accel_left), _f(s.speed)]
	if not s.has("pelvis_x"):
		return out + "rider state unavailable"
	out += "torso roll: to horizon %s°, to motorcycle %s°\n" % [_f(s.torso_horizon_roll, d), _f(s.torso_chassis_roll, d)]
	out += "pelvis from seated: x %s cm, z %s cm, y %s cm | velocity x %s cm/s\n" % [_f(s.pelvis_dx, 100), _f(s.pelvis_dz, 100),
		_f(s.pelvis_dy, 100), _f(s.pelvis_vx, 100)]
	out += "pelvis COM margin to edge: left %s, right %s cm | spheres over face %d of 2\n" % [_f(s.margin_left, 100),
		_f(s.margin_right, 100), s.seat_spheres_over_face]
	out += "support: %s | pelvis normal %s N, side friction %s N, side force %s N\n" % [s.support_state, _f(s.seat_normal_n, 1, "%.0f"),
		_f(s.seat_friction_x_n, 1, "%+.0f"), _f(s.seat_force_x_n, 1, "%+.0f")]
	out += "friction %s (%s of mu N) | other body on seat %s N\n" % [s.friction_state, _f(s.seat_friction_use, 1, "%.2f"),
		_f(s.other_body_on_seat_n, 1, "%.0f")]
	out += "peg load L %s R %s N (foot grip) | hand L %s R %s N\n" % [_f(s.foot_left_force_n, 1, "%.0f"),
		_f(s.foot_right_force_n, 1, "%.0f"), _f(s.hand_left_force_n, 1, "%.0f"), _f(s.hand_right_force_n, 1, "%.0f")]
	out += "rider COM from seated: x %s cm (pelvis %s, trunk %s, arms %s, legs %s)\n" % [_f(s.com_dx, 100), _f(s.com_dx_pelvis, 100),
		_f(s.com_dx_trunk, 100), _f(s.com_dx_arms, 100), _f(s.com_dx_legs, 100)]
	out += "legacy lift %s | F6 records every step (lat_ columns)" % _f(s.legacy_lift, 1, "%.2f")
	return out
