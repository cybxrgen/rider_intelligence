extends Node3D
## Read-only view of the rider actuators, drawn over the models.
## Muscles: a line from origin to insertion, grey (inactive) to red (fully active); cross at each attachment.
## Joint torques (PD, and the muscles' net elbow torque): an arrow along the torque axis, length ~ |N m|; cyan = PD, orange = muscle, white = saturated.

const SimBodyState = preload("res://Simulation/Core/sim_body_state.gd")
const NM_TO_M: float = 0.006

var shown: bool = true
var _mesh: ImmediateMesh = ImmediateMesh.new()
var _text: Label = Label.new()
var _layer: CanvasLayer = CanvasLayer.new()


func _ready() -> void:
	var instance: MeshInstance3D = MeshInstance3D.new()
	instance.mesh = _mesh
	var material: StandardMaterial3D = StandardMaterial3D.new()
	material.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	material.vertex_color_use_as_albedo = true
	material.no_depth_test = true
	instance.material_override = material
	add_child(instance)
	_layer.layer = 2
	add_child(_layer)
	_text.set_anchors_and_offsets_preset(Control.PRESET_BOTTOM_LEFT)
	_text.grow_vertical = Control.GROW_DIRECTION_BEGIN
	_text.position.x = 12
	_text.add_theme_font_size_override("font_size", 13)
	_layer.add_child(_text)


func set_shown(value: bool) -> void:
	shown = value
	visible = value
	_layer.visible = value


func _line(a: Vector3, b: Vector3, color: Color) -> void:
	_mesh.surface_set_color(color)
	_mesh.surface_add_vertex(a)
	_mesh.surface_set_color(color)
	_mesh.surface_add_vertex(b)


func _cross(p: Vector3, size: float, color: Color) -> void:
	for axis in [Vector3.RIGHT, Vector3.UP, Vector3.BACK]:
		_line(p - axis * size, p + axis * size, color)


## The pose the renderer draws this frame (same interpolation and alpha as the body models).
func _drawn(body, alpha: float) -> Transform3D:
	return SimBodyState.interpolate_transform(body.previous_state, body.published_state, alpha)


func update_view(rider, alpha: float = 1.0) -> void:
	_mesh.clear_surfaces()
	_text.text = ""
	if not shown or rider == null or rider.controller == null:
		return
	var controller = rider.controller
	var lines: PackedStringArray = PackedStringArray(["ACTUATORS  [1] left elbow  [2] right elbow  [M] hide" + ("" if controller.enabled else "   (CONTROL OFF)")])
	_mesh.surface_begin(Mesh.PRIMITIVE_LINES)
	for joint_name in controller.actuators:
		var a = controller.actuators[joint_name]
		var joint = rider.joints[joint_name]
		var parent: Transform3D = _drawn(joint.body_a, alpha)
		var pivot: Vector3 = parent * joint.local_anchor_a
		var muscle: bool = a.get("flexor") != null
		var torque: Vector3 = joint.world_axis_a() * a.generalized_torque if muscle else a.torque
		if not controller.enabled:
			torque = Vector3.ZERO
		var color: Color = Color.WHITE if a.saturated else (Color.ORANGE if muscle else Color.CYAN)
		# from the current parent orientation into the drawn one
		torque = parent.basis * (joint.body_a.orientation.inverse() * torque)
		var tip: Vector3 = pivot + torque * NM_TO_M
		_cross(pivot, 0.012, color)
		_line(pivot, tip, color)
		if torque.length() > 1.0:
			var back: Vector3 = -torque.normalized() * 0.03
			var side: Vector3 = torque.normalized().cross(Vector3.UP if absf(torque.normalized().y) < 0.9 else Vector3.RIGHT).normalized() * 0.015
			_line(tip, tip + back + side, color)
			_line(tip, tip + back - side, color)
		a.measure()
		var row: String = "%-12s %-6s err %5.1f deg  torque %6.1f N m%s" % [joint_name, "MUSCLE" if muscle else "PD", rad_to_deg(a.error_magnitude), torque.length(), "  SAT" if a.saturated else ""]
		if muscle:
			for m in [a.flexor, a.extensor]:
				var tint: Color = Color(0.45, 0.45, 0.45).lerp(Color.RED, clampf(m.activation, 0.0, 1.0))
				# attachments on the drawn poses
				var p: Vector3 = _drawn(m.origin_body, alpha) * m.origin_local
				var q: Vector3 = _drawn(m.insertion_body, alpha) * m.insertion_local
				var offset: Vector3 = (q - p).cross(parent.basis * (joint.body_a.orientation.inverse() * joint.world_axis_a())).normalized() * 0.003
				for k in [-1.0, 0.0, 1.0]:
					_line(p + offset * k, q + offset * k, tint)
				_cross(p, 0.01, tint)
				_cross(q, 0.01, tint)
			row += "\n%14sflex act %.2f %4.0f N   ext act %.2f %4.0f N" % ["", a.flexor.activation, a.flexor.tension, a.extensor.activation, a.extensor.tension]
		lines.append(row)
	_mesh.surface_end()
	_text.text = "\n".join(lines)
