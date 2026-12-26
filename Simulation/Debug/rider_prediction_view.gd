extends Node3D
## Draws a RiderMotionTap: live predicted contact paths (opacity = confidence), the older prediction being judged, and the
## contacts actually taken since it was made. Presentation only.

const REAR: Color = Color(0.1, 0.9, 1.0)
const FRONT: Color = Color(1.0, 0.35, 0.75)
const ACTUAL_REAR: Color = Color(0.6, 1.0, 0.2)
const ACTUAL_FRONT: Color = Color(1.0, 0.85, 0.1)
const OLD_OPACITY: float = 0.35
const MARKS: Array = [0.5, 1.0, 2.0]
const LIFT: Vector3 = Vector3(0.0, 0.05, 0.0)

var _mesh: ImmediateMesh = ImmediateMesh.new()
var _labels: Array = []


func _ready() -> void:
	var instance: MeshInstance3D = MeshInstance3D.new()
	instance.mesh = _mesh
	var material: StandardMaterial3D = StandardMaterial3D.new()
	material.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	material.vertex_color_use_as_albedo = true
	material.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
	material.no_depth_test = true
	instance.material_override = material
	add_child(instance)
	for i in MARKS.size():
		var label: Label3D = Label3D.new()
		label.billboard = BaseMaterial3D.BILLBOARD_ENABLED
		label.no_depth_test = true
		label.fixed_size = true
		label.pixel_size = 0.0008
		label.font_size = 24
		add_child(label)
		_labels.append(label)


func draw(tap) -> void:
	_mesh.clear_surfaces()
	for label in _labels:
		label.visible = false
	if tap.predictions.is_empty() or tap.actual.size() < 2:
		return
	var live: Dictionary = tap.predictions.back()
	var old: Dictionary = tap.judged()
	_mesh.surface_begin(Mesh.PRIMITIVE_LINES)
	if not old.is_empty():
		var since: Array = tap.actual_since(old)
		for i in range(1, since.size()):
			_line(since[i - 1].rear, since[i].rear, ACTUAL_REAR)
			_line(since[i - 1].front, since[i].front, ACTUAL_FRONT)
		for i in range(1, old.times.size()):
			_line(old.rear[i - 1], old.rear[i], Color(REAR, OLD_OPACITY))
			_line(old.front[i - 1], old.front[i], Color(FRONT, OLD_OPACITY))
	for i in range(1, live.times.size()):
		var opacity: float = 0.2 + 0.8 * live.confidence[i]
		_line(live.rear[i - 1], live.rear[i], Color(REAR, opacity))
		_line(live.front[i - 1], live.front[i], Color(FRONT, opacity))
	# A guard so the surface is never empty.
	_line(tap.actual.back().rear, tap.actual.back().front, ACTUAL_REAR)
	_mesh.surface_end()
	for k in _labels.size():
		for i in range(1, live.times.size()):
			if live.times[i] >= MARKS[k] - 1.0e-6:
				_labels[k].position = live.front[i] + Vector3(0.0, 0.35, 0.0)
				_labels[k].text = "%.1f s  %.0f%%" % [MARKS[k], 100.0 * live.confidence[i]]
				_labels[k].visible = true
				break


func _line(a: Vector3, b: Vector3, color: Color) -> void:
	_mesh.surface_set_color(color)
	_mesh.surface_add_vertex(a + LIFT)
	_mesh.surface_set_color(color)
	_mesh.surface_add_vertex(b + LIFT)
