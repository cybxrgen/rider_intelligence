extends Control
## One bar that edits a RANGE [a, b] on a value axis [limit_min, limit_max]: a track with a filled segment between two handles.
##
## Editing (only while `editable`):
##  * drag an end handle       -> stretches / compresses the range on that side
##  * hold Shift while dragging an end -> resizes the range symmetrically about its CENTER (the other end mirrors)
##  * drag the filled segment  -> moves the whole range, keeping its length
##  * click the empty track    -> the nearest end jumps there
## Handle `a` (circle) is the value at the LOW end of the controlled quantity (e.g. low speed), `b` (diamond) the value at the high end.
## allow_cross = false keeps a + min_gap <= b (e.g. a speed range); true lets the handles pass each other (a gain that FALLS with speed).
##
## Telemetry: set_marker(v) draws a live marker at v (NAN = none). The control only draws and emits values_changed; it owns no state of
## the thing being tuned. Its size is fixed by its layout (no text can resize it), so live updates never shift the window.

signal values_changed(value_a: float, value_b: float)

const HEIGHT: float = 64.0
const PAD: float = 12.0
const BAR_Y: float = 38.0
const HANDLE_RADIUS: float = 8.0
const GRAB_RADIUS: float = 14.0
const COLOR_A: Color = Color(0.35, 0.8, 1.0)
const COLOR_B: Color = Color(1.0, 0.65, 0.3)
const COLOR_MARKER: Color = Color(0.55, 1.0, 0.5)
const COLOR_TRACK: Color = Color(0.09, 0.1, 0.13)
const COLOR_TEXT: Color = Color(0.9, 0.9, 0.92)
const COLOR_DIM: Color = Color(0.55, 0.57, 0.62)

enum Drag { NONE, HANDLE_A, HANDLE_B, BODY }

var title_text: String = ""
var unit: String = ""
var limit_min: float = 0.0
var limit_max: float = 100.0
var step: float = 1.0
var min_gap: float = 0.0
var allow_cross: bool = true
var decimals: int = 1
var editable: bool = false:
	set(value):
		editable = value
		mouse_default_cursor_shape = Control.CURSOR_HSIZE if value else Control.CURSOR_ARROW
		queue_redraw()
var value_a: float = 0.0
var value_b: float = 0.0
var marker: float = NAN

var _drag: int = Drag.NONE
var _start_a: float = 0.0
var _start_b: float = 0.0
var _grab_value: float = 0.0


func _init() -> void:
	custom_minimum_size = Vector2(120.0, HEIGHT)
	size_flags_horizontal = Control.SIZE_EXPAND_FILL
	focus_mode = Control.FOCUS_NONE
	tooltip_text = "Edit mode: drag an end to stretch or compress, drag the bar to move it, hold Shift to resize about the center."


## Configures the axis and the initial values (no signal).
func configure(p_title: String, p_unit: String, p_min: float, p_max: float, p_step: float, p_allow_cross: bool, p_min_gap: float, p_decimals: int = 1) -> void:
	title_text = p_title
	unit = p_unit
	limit_min = p_min
	limit_max = p_max
	step = p_step
	allow_cross = p_allow_cross
	min_gap = p_min_gap
	decimals = p_decimals
	queue_redraw()


## Sets both values without emitting values_changed (used for defaults / reset).
func set_values(p_a: float, p_b: float) -> void:
	value_a = clampf(p_a, limit_min, limit_max)
	value_b = clampf(p_b, limit_min, limit_max)
	queue_redraw()


## Live marker (NAN hides it). Redraws only when the value actually changed.
func set_marker(value: float) -> void:
	if is_nan(value) and is_nan(marker):
		return
	if not is_nan(value):
		value = clampf(value, limit_min, limit_max)
		if not is_nan(marker) and is_equal_approx(value, marker):
			return
	marker = value
	queue_redraw()


func _x_of(value: float) -> float:
	return PAD + (value - limit_min) / (limit_max - limit_min) * maxf(size.x - 2.0 * PAD, 1.0)


func _value_of(x: float) -> float:
	return limit_min + (x - PAD) / maxf(size.x - 2.0 * PAD, 1.0) * (limit_max - limit_min)


func _snap(value: float) -> float:
	return clampf(snappedf(value, step), limit_min, limit_max)


func _fmt(value: float) -> String:
	return ("%." + str(decimals) + "f") % value


func _draw() -> void:
	var font: Font = get_theme_default_font()
	var font_size: int = get_theme_default_font_size()
	var xa: float = _x_of(value_a)
	var xb: float = _x_of(value_b)
	var alpha: float = 1.0 if editable else 0.6
	# Header: title on the left, "a -> b unit" on the right (a and b in their handle colours).
	draw_string(font, Vector2(2.0, 14.0), title_text, HORIZONTAL_ALIGNMENT_LEFT, size.x * 0.55, font_size, COLOR_TEXT)
	var tail: String = " " + unit
	var arrow: String = "  >  "
	var text_a: String = _fmt(value_a)
	var text_b: String = _fmt(value_b)
	var width_total: float = font.get_string_size(text_a, HORIZONTAL_ALIGNMENT_LEFT, -1.0, font_size).x + font.get_string_size(arrow, HORIZONTAL_ALIGNMENT_LEFT, -1.0, font_size).x + font.get_string_size(text_b + tail, HORIZONTAL_ALIGNMENT_LEFT, -1.0, font_size).x
	var x: float = maxf(size.x - width_total - 2.0, size.x * 0.4)
	draw_string(font, Vector2(x, 14.0), text_a, HORIZONTAL_ALIGNMENT_LEFT, -1.0, font_size, COLOR_A)
	x += font.get_string_size(text_a, HORIZONTAL_ALIGNMENT_LEFT, -1.0, font_size).x
	draw_string(font, Vector2(x, 14.0), arrow, HORIZONTAL_ALIGNMENT_LEFT, -1.0, font_size, COLOR_DIM)
	x += font.get_string_size(arrow, HORIZONTAL_ALIGNMENT_LEFT, -1.0, font_size).x
	draw_string(font, Vector2(x, 14.0), text_b + tail, HORIZONTAL_ALIGNMENT_LEFT, -1.0, font_size, COLOR_B)
	# Track and the filled range between the handles (blended from colour a to colour b).
	draw_rect(Rect2(PAD, BAR_Y - 3.0, size.x - 2.0 * PAD, 6.0), COLOR_TRACK)
	var left: float = minf(xa, xb)
	var right: float = maxf(xa, xb)
	var segments: int = maxi(int((right - left) / 4.0), 1)
	for i in segments:
		var t0: float = float(i) / segments
		var t1: float = float(i + 1) / segments
		var color_left: Color = COLOR_A.lerp(COLOR_B, t0 if xa <= xb else 1.0 - t0)
		color_left.a = alpha
		draw_rect(Rect2(left + (right - left) * t0, BAR_Y - 3.0, (right - left) * (t1 - t0) + 0.5, 6.0), color_left)
	# End handles: circle = value at the low end, diamond = value at the high end.
	var color_a: Color = COLOR_A if editable else COLOR_A.darkened(0.35)
	var color_b: Color = COLOR_B if editable else COLOR_B.darkened(0.35)
	draw_circle(Vector2(xa, BAR_Y), HANDLE_RADIUS if editable else HANDLE_RADIUS - 2.0, color_a)
	var r: float = HANDLE_RADIUS + 1.0 if editable else HANDLE_RADIUS - 1.0
	draw_colored_polygon(PackedVector2Array([Vector2(xb, BAR_Y - r), Vector2(xb + r, BAR_Y), Vector2(xb, BAR_Y + r), Vector2(xb - r, BAR_Y)]), color_b)
	# Live marker with its value underneath.
	if not is_nan(marker):
		var xm: float = _x_of(marker)
		draw_line(Vector2(xm, BAR_Y - 13.0), Vector2(xm, BAR_Y + 13.0), COLOR_MARKER, 2.0)
		var label: String = "now " + _fmt(marker)
		var label_width: float = font.get_string_size(label, HORIZONTAL_ALIGNMENT_LEFT, -1.0, font_size).x
		draw_string(font, Vector2(clampf(xm - label_width * 0.5, 0.0, maxf(size.x - label_width, 0.0)), BAR_Y + 26.0), label, HORIZONTAL_ALIGNMENT_LEFT, -1.0, font_size, COLOR_MARKER)


func _gui_input(event: InputEvent) -> void:
	if not editable:
		return
	if event is InputEventMouseButton and event.button_index == MOUSE_BUTTON_LEFT:
		if event.pressed:
			_begin_drag(event.position.x)
		else:
			_drag = Drag.NONE
		accept_event()
	elif event is InputEventMouseMotion and _drag != Drag.NONE:
		_apply_drag(event.position.x, event.shift_pressed)
		accept_event()


func _begin_drag(x: float) -> void:
	_start_a = value_a
	_start_b = value_b
	_grab_value = _value_of(x)
	var xa: float = _x_of(value_a)
	var xb: float = _x_of(value_b)
	var da: float = absf(x - xa)
	var db: float = absf(x - xb)
	if minf(da, db) <= GRAB_RADIUS:
		# Overlapping handles: pick by side so either can be pulled out.
		if is_equal_approx(da, db):
			_drag = Drag.HANDLE_B if x >= xa else Drag.HANDLE_A
		else:
			_drag = Drag.HANDLE_A if da < db else Drag.HANDLE_B
	elif x > minf(xa, xb) and x < maxf(xa, xb):
		_drag = Drag.BODY
	else:
		_drag = Drag.HANDLE_A if da < db else Drag.HANDLE_B
		_apply_drag(x, false)  # click on the empty track: the nearest end jumps there


func _apply_drag(x: float, symmetric: bool) -> void:
	var new_a: float = value_a
	var new_b: float = value_b
	var v: float = _value_of(x)
	if _drag == Drag.BODY:
		var low: float = minf(_start_a, _start_b)
		var high: float = maxf(_start_a, _start_b)
		var delta: float = snappedf(clampf(v - _grab_value, limit_min - low, limit_max - high), step)
		delta = clampf(delta, limit_min - low, limit_max - high)
		new_a = _start_a + delta
		new_b = _start_b + delta
	elif symmetric:
		var center: float = (_start_a + _start_b) * 0.5
		var half: float = minf(absf(v - center), minf(center - limit_min, limit_max - center))
		if not allow_cross:
			half = maxf(half, min_gap * 0.5)
		var side: float = 1.0 if v >= center else -1.0
		if _drag == Drag.HANDLE_A:
			new_a = center + side * half if allow_cross else center - half
		else:
			new_b = center + side * half if allow_cross else center + half
		if _drag == Drag.HANDLE_A:
			new_b = 2.0 * center - new_a
		else:
			new_a = 2.0 * center - new_b
		new_a = _snap(new_a)
		new_b = _snap(new_b)
	elif _drag == Drag.HANDLE_A:
		new_a = _snap(v)
		if not allow_cross:
			new_a = minf(new_a, value_b - min_gap)
	elif _drag == Drag.HANDLE_B:
		new_b = _snap(v)
		if not allow_cross:
			new_b = maxf(new_b, value_a + min_gap)
	if not allow_cross and new_b < new_a + min_gap - 0.0001:
		return  # snapping must never leave a non-crossing range narrower than its minimum gap
	if is_equal_approx(new_a, value_a) and is_equal_approx(new_b, value_b):
		return
	value_a = new_a
	value_b = new_b
	queue_redraw()
	values_changed.emit(value_a, value_b)
