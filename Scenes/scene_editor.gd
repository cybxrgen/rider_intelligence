extends Node
## Scene editor mode (F2). Presentation / tooling only: it creates, edits and removes SceneLayer objects and moves a free camera; it never
## writes forces or velocities. Entering pauses the simulation (leaving restores the previous pause state), so objects can be placed without
## the bike moving; Space still resumes it if you want to test live.
##
## Controls: Right mouse held = look, W/A/S/D = move, Q/E = down/up, Shift = faster, wheel = dolly, Left click = select, Left drag on a
## selected object = move it on the ground, Delete = remove, Esc = deselect. The window (draggable, scrollable, same DraggablePanel as F5)
## lists the objects: press a button and drag it into the scene (a ghost shows where it will land), or simply click it to drop the object in
## front of the camera. Selecting an object shows its size, mass, friction, orientation and position sliders (every edit re-creates the object
## at its placed pose, like R does for the scene).

const DraggablePanel = preload("res://Scenes/Ui/draggable_panel.gd")
const Layer = preload("res://Simulation/Scene/scene_layer.gd")
const Shape = preload("res://Simulation/Scene/scene_shape.gd")

const LOOK_SENSITIVITY: float = 0.003
const BASE_SPEED: float = 4.0
const MAX_REACH: float = 120.0

var active: bool = false
var layer = null  # SceneLayer
var host = null  # the scene (needs `paused`)
var panel: DraggablePanel = DraggablePanel.new()

var _camera: Camera3D = null
var _free_pos: Vector3 = Vector3.ZERO
var _yaw: float = 0.0
var _pitch: float = 0.0
var _looking: bool = false
var _was_paused: bool = false

var _selected = null
var _moving: bool = false
var _grab_offset: Vector2 = Vector2.ZERO
var _drag_kind: int = -1

var _ghost: MeshInstance3D = MeshInstance3D.new()
var _ghost_kind: int = -1
var _marker: MeshInstance3D = MeshInstance3D.new()
var _status: Label = Label.new()
var _props: VBoxContainer = VBoxContainer.new()


func setup(p_layer, p_host, p_camera: Camera3D, ui_layer: CanvasLayer) -> void:
	layer = p_layer
	host = p_host
	_camera = p_camera
	panel.setup("Scene editor  [F2]", Vector2(330.0, 700.0), 12.0)
	panel.visible = false
	var box: VBoxContainer = panel.content
	var hint: Label = Label.new()
	hint.text = "Drag an object into the scene (or click it).\nRight mouse: look   WASD/QE: move   Shift: fast\nWheel: dolly   Click: select   Drag: move   Del: delete"
	hint.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	box.add_child(hint)
	var palette: HBoxContainer = HBoxContainer.new()
	box.add_child(palette)
	for kind in [Shape.Kind.RAMP, Shape.Kind.BOX, Shape.Kind.BALL, Shape.Kind.CONE]:
		var button: Button = Button.new()
		button.text = Shape.KIND_NAMES[kind]
		button.focus_mode = Control.FOCUS_NONE
		button.size_flags_horizontal = Control.SIZE_EXPAND_FILL
		button.tooltip_text = "Press and drag into the scene"
		button.button_down.connect(_begin_drag.bind(kind))
		palette.add_child(button)
	var clear: Button = Button.new()
	clear.text = "Remove all objects"
	clear.focus_mode = Control.FOCUS_NONE
	clear.pressed.connect(_on_clear)
	box.add_child(clear)
	box.add_child(_status)
	box.add_child(HSeparator.new())
	box.add_child(_props)
	ui_layer.add_child(panel)
	var ghost_material: StandardMaterial3D = StandardMaterial3D.new()
	ghost_material.albedo_color = Color(0.4, 0.8, 1.0, 0.45)
	ghost_material.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
	_ghost.material_override = ghost_material
	_ghost.visible = false
	host.add_child(_ghost)
	var marker_mesh: SphereMesh = SphereMesh.new()
	marker_mesh.radius = 1.0
	marker_mesh.height = 2.0
	_marker.mesh = marker_mesh
	var marker_material: StandardMaterial3D = StandardMaterial3D.new()
	marker_material.albedo_color = Color(1.0, 0.9, 0.2, 0.18)
	marker_material.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
	marker_material.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	_marker.material_override = marker_material
	_marker.visible = false
	host.add_child(_marker)
	_rebuild_props()


func set_active(value: bool) -> void:
	if value == active:
		return
	active = value
	panel.visible = active
	if active:
		_was_paused = host.paused
		host.paused = true
		_free_pos = _camera.global_position
		var euler: Vector3 = _camera.global_transform.basis.get_euler()
		_pitch = euler.x
		_yaw = euler.y
	else:
		host.paused = _was_paused
		_set_looking(false)
		_moving = false
		_drag_kind = -1
		_ghost.visible = false
		_marker.visible = false
		_select(null)


## Called by the scene every frame while active (replaces the chase camera).
func update_camera(delta: float) -> void:
	var basis: Basis = Basis.from_euler(Vector3(_pitch, _yaw, 0.0))
	var move: Vector3 = Vector3.ZERO
	if Input.is_key_pressed(KEY_W):
		move -= basis.z
	if Input.is_key_pressed(KEY_S):
		move += basis.z
	if Input.is_key_pressed(KEY_D):
		move += basis.x
	if Input.is_key_pressed(KEY_A):
		move -= basis.x
	if Input.is_key_pressed(KEY_E):
		move += Vector3.UP
	if Input.is_key_pressed(KEY_Q):
		move -= Vector3.UP
	if move != Vector3.ZERO and host.paused:  # while the sim runs live, WASD drives the bike instead
		_free_pos += move.normalized() * BASE_SPEED * (3.0 if Input.is_key_pressed(KEY_SHIFT) else 1.0) * delta
	_camera.transform = Transform3D(basis, _free_pos)
	if _selected != null and _selected.body != null:
		_marker.visible = true
		_marker.global_position = _selected.body.position
		_marker.scale = Vector3.ONE * _selected.collider.radius
	else:
		_marker.visible = false
	_status.text = "Objects: %d / %d   active contacts: %d" % [layer.objects.size(), Layer.MAX_OBJECTS, layer.active_contact_count()]


## Mouse / key events that the GUI did not consume. Returns true when the editor used the event.
func handle_input(event: InputEvent) -> bool:
	if event is InputEventMouseButton:
		match event.button_index:
			MOUSE_BUTTON_RIGHT:
				_set_looking(event.pressed)
				return true
			MOUSE_BUTTON_WHEEL_UP, MOUSE_BUTTON_WHEEL_DOWN:
				var forward: Vector3 = -_camera.global_transform.basis.z
				_free_pos += forward * (1.0 if event.button_index == MOUSE_BUTTON_WHEEL_UP else -1.0)
				return true
			MOUSE_BUTTON_LEFT:
				if event.pressed:
					var ray: Array = _ray(event.position)
					var hit = layer.pick(ray[0], ray[1])
					_select(hit)
					if hit != null:
						var ground: Vector3 = _ground_point(event.position)
						_grab_offset = Vector2(hit.x - ground.x, hit.z - ground.z)
						_moving = true
				elif _moving:
					_moving = false
					if _selected != null:
						layer.rebuild_object(_selected)  # settles the object cleanly at its new placed pose
				return true
	elif event is InputEventMouseMotion:
		if _looking:
			_yaw -= event.relative.x * LOOK_SENSITIVITY
			_pitch = clampf(_pitch - event.relative.y * LOOK_SENSITIVITY, -1.5, 1.5)
			return true
		if _moving and _selected != null and _selected.body != null:
			var g: Vector3 = _ground_point(event.position)
			_selected.x = g.x + _grab_offset.x
			_selected.z = g.z + _grab_offset.y
			_selected.body.position = layer.world_position(_selected)
			_selected.body.reset_published_state()
			return true
	elif event is InputEventKey and event.pressed and not event.echo:
		if event.keycode == KEY_DELETE or event.keycode == KEY_BACKSPACE:
			if _selected != null:
				var o = _selected
				_select(null)
				layer.remove_object(o)
			return true
		if event.keycode == KEY_ESCAPE:
			_select(null)
			return true
	return false


## Palette drag: receives the motion / release before the GUI, so it works while the cursor leaves the window.
func _input(event: InputEvent) -> void:
	if not active or _drag_kind < 0:
		return
	if event is InputEventMouseMotion:
		_update_ghost(event.position)
	elif event is InputEventMouseButton and event.button_index == MOUSE_BUTTON_LEFT and not event.pressed:
		var kind: int = _drag_kind
		_drag_kind = -1
		_ghost.visible = false
		var over_panel: bool = panel.visible and panel.get_global_rect().has_point(event.position)
		var at: Vector2 = get_viewport().get_visible_rect().size * 0.5 if over_panel else event.position  # a plain click: in front of the camera
		var g: Vector3 = _ground_point(at)
		var o = layer.add_object(kind, g.x, g.z)
		if o != null:
			_select(o)


func _begin_drag(kind: int) -> void:
	_drag_kind = kind
	if _ghost_kind != kind:
		_ghost.mesh = Shape.build_mesh(kind, Layer.default_object(kind).size)
		_ghost_kind = kind
	_update_ghost(get_viewport().get_mouse_position())


func _update_ghost(screen_pos: Vector2) -> void:
	var over_panel: bool = panel.visible and panel.get_global_rect().has_point(screen_pos)
	_ghost.visible = not over_panel
	var o = Layer.default_object(_drag_kind)
	var g: Vector3 = _ground_point(screen_pos)
	_ghost.global_position = Vector3(g.x, layer.rest_height(o, Quaternion.IDENTITY), g.z)


func _on_clear() -> void:
	_select(null)
	layer.clear_objects()


func _set_looking(value: bool) -> void:
	_looking = value
	Input.mouse_mode = Input.MOUSE_MODE_CAPTURED if value else Input.MOUSE_MODE_VISIBLE


func _ray(screen_pos: Vector2) -> Array:
	return [_camera.project_ray_origin(screen_pos), _camera.project_ray_normal(screen_pos)]


## Point of the ground (y = 0) under the cursor; a point 6 m ahead when the ray misses the ground.
func _ground_point(screen_pos: Vector2) -> Vector3:
	var ray: Array = _ray(screen_pos)
	var hit = Plane(Vector3.UP, 0.0).intersects_ray(ray[0], ray[1])
	if hit == null or (hit - ray[0]).length() > MAX_REACH:
		var ahead: Vector3 = -_camera.global_transform.basis.z
		ahead.y = 0.0
		ahead = ahead.normalized() if ahead.length() > 1.0e-6 else Vector3.FORWARD
		var base: Vector3 = _camera.global_position
		return Vector3(base.x, 0.0, base.z) + ahead * 6.0
	return hit


# ---- Property sliders of the selected object ----

func _select(o) -> void:
	if o == _selected:
		return
	_selected = o
	_rebuild_props()


## [key, label, min, max, step, unit] rows for the selected object.
func _rows_for(o) -> Array:
	var rows: Array = []
	match o.kind:
		Shape.Kind.BALL:
			rows.append(["sx", "Diameter", 0.1, 2.0, 0.05, "m"])
		Shape.Kind.CONE:
			rows.append(["sx", "Base diameter", 0.1, 2.0, 0.05, "m"])
			rows.append(["sy", "Height", 0.1, 3.0, 0.05, "m"])
		Shape.Kind.RAMP:
			rows.append(["sx", "Width", 0.4, 4.0, 0.05, "m"])
			rows.append(["sy", "Height", 0.1, 2.0, 0.05, "m"])
			rows.append(["sz", "Length", 0.5, 8.0, 0.1, "m"])
		_:
			rows.append(["sx", "Width", 0.1, 4.0, 0.05, "m"])
			rows.append(["sy", "Height", 0.1, 4.0, 0.05, "m"])
			rows.append(["sz", "Depth", 0.1, 4.0, 0.05, "m"])
	if o.is_dynamic():
		rows.append(["mass", "Mass", 0.5, 500.0, 0.5, "kg"])
	rows.append(["mu", "Friction", 0.05, 1.5, 0.05, ""])
	rows.append(["yaw", "Yaw", -180.0, 180.0, 1.0, "deg"])
	rows.append(["pitch", "Pitch", -90.0, 90.0, 1.0, "deg"])
	rows.append(["roll", "Roll", -180.0, 180.0, 1.0, "deg"])
	rows.append(["lift", "Height above ground", 0.0, 3.0, 0.05, "m"])
	rows.append(["x", "Position X", -50.0, 50.0, 0.1, "m"])
	rows.append(["z", "Position Z", -50.0, 50.0, 0.1, "m"])
	return rows


func _get_value(o, key: String) -> float:
	match key:
		"sx": return o.size.x
		"sy": return o.size.y
		"sz": return o.size.z
		"mass": return o.mass
		"mu": return o.mu
		"yaw": return o.euler_deg.y
		"pitch": return o.euler_deg.x
		"roll": return o.euler_deg.z
		"lift": return o.lift
		"x": return o.x
		_: return o.z


func _set_value(o, key: String, v: float) -> void:
	match key:
		"sx":
			o.size = Vector3(v, v, v) if o.kind == Shape.Kind.BALL else Vector3(v, o.size.y, o.size.z if o.kind != Shape.Kind.CONE else v)
		"sy": o.size.y = v
		"sz": o.size.z = v
		"mass": o.mass = v
		"mu": o.mu = v
		"yaw": o.euler_deg.y = v
		"pitch": o.euler_deg.x = v
		"roll": o.euler_deg.z = v
		"lift": o.lift = v
		"x": o.x = v
		_: o.z = v


func _rebuild_props() -> void:
	for child in _props.get_children():
		_props.remove_child(child)
		child.queue_free()
	if _selected == null:
		var none: Label = Label.new()
		none.text = "No object selected."
		_props.add_child(none)
		return
	var o = _selected
	var title: Label = Label.new()
	title.text = "Selected: %s%s" % [o.label(), " (fixed)" if not o.is_dynamic() else ""]
	_props.add_child(title)
	for row in _rows_for(o):
		var label: Label = Label.new()
		_props.add_child(label)
		var slider: HSlider = HSlider.new()
		slider.min_value = row[2]
		slider.max_value = row[3]
		slider.step = row[4]
		slider.focus_mode = Control.FOCUS_NONE
		slider.size_flags_horizontal = Control.SIZE_EXPAND_FILL
		slider.set_value_no_signal(clampf(_get_value(o, row[0]), row[2], row[3]))
		label.text = _row_text(row, slider.value)
		slider.value_changed.connect(_on_slider.bind(row, label))
		_props.add_child(slider)
	var delete: Button = Button.new()
	delete.text = "Delete object"
	delete.focus_mode = Control.FOCUS_NONE
	delete.pressed.connect(_on_delete)
	_props.add_child(delete)


func _row_text(row: Array, value: float) -> String:
	return "%s: %.2f %s" % [row[1], value, row[5]]


func _on_slider(value: float, row: Array, label: Label) -> void:
	if _selected == null:
		return
	_set_value(_selected, row[0], value)
	label.text = _row_text(row, value)
	layer.rebuild_object(_selected)


func _on_delete() -> void:
	if _selected == null:
		return
	var o = _selected
	_select(null)
	layer.remove_object(o)
