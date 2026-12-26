extends Node3D
## Draws the estimator's events: a bar across each tyre corridor at the entry and exit edges (rear cyan, front pink; orange
## when the event is UNKNOWN) and one label per event. Presentation only.

const Estimator = preload("res://Simulation/Rider/rider_environment_encounter_estimator.gd")
const Encounter = preload("res://Simulation/Rider/rider_encounter.gd")
const REAR: Color = Color(0.1, 0.9, 1.0)
const FRONT: Color = Color(1.0, 0.35, 0.75)
const DOUBT: Color = Color(1.0, 0.6, 0.1)
const LABELS: int = 4

var _mesh: ImmediateMesh = ImmediateMesh.new()
var _labels: Array = []


func _ready() -> void:
	var instance: MeshInstance3D = MeshInstance3D.new()
	instance.mesh = _mesh
	var material: StandardMaterial3D = StandardMaterial3D.new()
	material.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	material.vertex_color_use_as_albedo = true
	material.no_depth_test = true
	instance.material_override = material
	add_child(instance)
	for i in LABELS:
		var label: Label3D = Label3D.new()
		label.billboard = BaseMaterial3D.BILLBOARD_ENABLED
		label.no_depth_test = true
		label.fixed_size = true
		label.pixel_size = 0.0008
		label.font_size = 22
		add_child(label)
		_labels.append(label)


func draw(estimator: Estimator, now: float) -> void:
	_mesh.clear_surfaces()
	for label in _labels:
		label.visible = false
	if estimator.events.is_empty():
		return
	_mesh.surface_begin(Mesh.PRIMITIVE_LINES)
	for k in estimator.events.size():
		var e: Encounter = estimator.events[k]
		var known: bool = e.status == Encounter.Status.KNOWN
		var anchor: Vector3 = Vector3.ZERO
		for side in [[e.rear, REAR, estimator.rear_footprint], [e.front, FRONT, estimator.front_footprint]]:
			var w = side[0]
			if not w.present:
				continue
			var along: Vector3 = w.exit_position - w.entry_position
			along.y = 0.0
			var across: Vector3 = (along.normalized() if along.length() > 1.0e-4 else Vector3.FORWARD).cross(Vector3.UP) * side[2].half_width
			var lift: Vector3 = Vector3(0.0, w.height + 0.03, 0.0)
			var colour: Color = side[1] if known else DOUBT
			for end in [w.entry_position, w.exit_position]:
				_line(end + lift - across, end + lift + across, colour)
				_line(end + lift, end, colour)
			_line(w.entry_position + lift, w.exit_position + lift, colour)
			anchor = w.entry_position
		if k < LABELS:
			_labels[k].position = anchor + Vector3(0.0, 0.6 + 0.25 * k, 0.0)
			_labels[k].text = "#%d %s  %.2f s  h %.0f mm" % [e.id, "KNOWN" if known else "UNKNOWN", e.first_entry() - now if e.first_entry() >= 0.0 else -1.0, 1000.0 * e.height]
			_labels[k].visible = true
	_mesh.surface_end()


func _line(a: Vector3, b: Vector3, colour: Color) -> void:
	_mesh.surface_set_color(colour)
	_mesh.surface_add_vertex(a)
	_mesh.surface_set_color(colour)
	_mesh.surface_add_vertex(b)
