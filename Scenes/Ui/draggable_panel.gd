extends Panel
## Floating, draggable window for debug / tuning UI (title bar drag, close button, scrolling content).
##
## Layout guarantees (the reason this is a Panel and not a PanelContainer):
##  * A Panel never grows to fit its children, so content whose size changes every frame (live telemetry text) can NOT resize, shift or
##    push the window off screen. Content wider than the window is clipped, never propagated.
##  * The window is always fully inside the viewport: its size is limited to the viewport minus a margin, and its position is clamped on
##    every drag, every time it is shown and every time the viewport is resized. Content taller than the window scrolls.
## Add the window's widgets to `content`. Controls inside should take no keyboard focus so the driving keys keep working.

const MARGIN: float = 8.0
const TITLE_COLOR: Color = Color(0.2, 0.22, 0.29)

## Container for the window's widgets (inside a scroll area).
var content: VBoxContainer = VBoxContainer.new()

var _title_label: Label = Label.new()
var _preferred_size: Vector2 = Vector2(360.0, 700.0)
var _default_top: float = 12.0
var _placed: bool = false
var _dragging: bool = false
var _grab_offset: Vector2 = Vector2.ZERO


## Builds the window chrome. Call once, before add_child(). p_top = distance of the initial position from the top edge (the window starts
## at the right edge of the viewport).
func setup(p_title: String, p_size: Vector2, p_top: float = 12.0) -> void:
	_preferred_size = p_size
	_default_top = p_top
	clip_contents = true
	var root: VBoxContainer = VBoxContainer.new()
	root.set_anchors_and_offsets_preset(Control.PRESET_FULL_RECT)
	root.add_theme_constant_override("separation", 0)
	add_child(root)
	var title_bar: PanelContainer = PanelContainer.new()
	var title_style: StyleBoxFlat = StyleBoxFlat.new()
	title_style.bg_color = TITLE_COLOR
	title_style.content_margin_left = 8.0
	title_style.content_margin_right = 4.0
	title_style.content_margin_top = 3.0
	title_style.content_margin_bottom = 3.0
	title_bar.add_theme_stylebox_override("panel", title_style)
	title_bar.mouse_default_cursor_shape = Control.CURSOR_MOVE
	title_bar.gui_input.connect(_on_title_input)
	root.add_child(title_bar)
	var title_row: HBoxContainer = HBoxContainer.new()
	title_bar.add_child(title_row)
	_title_label.text = p_title
	_title_label.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	_title_label.clip_text = true
	_title_label.mouse_filter = Control.MOUSE_FILTER_IGNORE  # drags start on the bar, not on the label
	title_row.add_child(_title_label)
	var close: Button = Button.new()
	close.text = "x"
	close.focus_mode = Control.FOCUS_NONE
	close.flat = true
	close.tooltip_text = "Hide (same as the shortcut key)"
	close.pressed.connect(hide)
	title_row.add_child(close)
	var scroll: ScrollContainer = ScrollContainer.new()
	scroll.size_flags_vertical = Control.SIZE_EXPAND_FILL
	scroll.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	scroll.horizontal_scroll_mode = ScrollContainer.SCROLL_MODE_DISABLED
	scroll.vertical_scroll_mode = ScrollContainer.SCROLL_MODE_SHOW_ALWAYS  # the bar never appears / disappears, so the width never changes
	root.add_child(scroll)
	var margin: MarginContainer = MarginContainer.new()
	margin.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	for side in ["left", "right", "top", "bottom"]:
		margin.add_theme_constant_override("margin_" + side, 8)
	scroll.add_child(margin)
	content.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	margin.add_child(content)
	size = p_size


func _ready() -> void:
	get_viewport().size_changed.connect(clamp_to_viewport)
	visibility_changed.connect(_on_visibility_changed)


func _on_visibility_changed() -> void:
	if visible:
		clamp_to_viewport()
		move_to_front()


## Fits the window into the viewport (size limited, position clamped). The first call also places it at the right edge.
func clamp_to_viewport() -> void:
	var viewport_size: Vector2 = get_viewport_rect().size
	var available: Vector2 = Vector2(maxf(viewport_size.x - 2.0 * MARGIN, 1.0), maxf(viewport_size.y - 2.0 * MARGIN, 1.0))
	size = Vector2(minf(_preferred_size.x, available.x), minf(_preferred_size.y, available.y))
	if not _placed:
		position = Vector2(viewport_size.x - size.x - 12.0, _default_top)
		_placed = true
	position = Vector2(clampf(position.x, MARGIN, maxf(MARGIN, viewport_size.x - size.x - MARGIN)),
		clampf(position.y, MARGIN, maxf(MARGIN, viewport_size.y - size.y - MARGIN)))


func _on_title_input(event: InputEvent) -> void:
	if event is InputEventMouseButton and event.button_index == MOUSE_BUTTON_LEFT:
		_dragging = event.pressed
		if _dragging:
			_grab_offset = event.global_position - position  # in a Control's _gui_input, global_position is in the CanvasLayer's space (= position's)
			move_to_front()
		accept_event()
	elif event is InputEventMouseMotion and _dragging:
		position = event.global_position - _grab_offset
		clamp_to_viewport()
		accept_event()
