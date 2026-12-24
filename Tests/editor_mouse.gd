extends SceneTree
func click(pos: Vector2, pressed: bool, button := MOUSE_BUTTON_LEFT) -> InputEventMouseButton:
	var e := InputEventMouseButton.new(); e.position = pos; e.global_position = pos; e.button_index = button; e.pressed = pressed; return e
func motion(pos: Vector2) -> InputEventMouseMotion:
	var e := InputEventMouseMotion.new(); e.position = pos; e.global_position = pos; return e
func _init() -> void:
	var node = load("res://Scenes/motorcycle_test.tscn").instantiate()
	root.add_child(node)
	await process_frame; await process_frame
	var ed = node.scene_editor
	ed.set_active(true)
	await process_frame
	var size: Vector2 = root.get_visible_rect().size
	print("viewport ", size, " panel rect ", ed.panel.get_global_rect())
	var drop := Vector2(size.x * 0.25, size.y * 0.8)
	# palette drag: press on the Box button, move to the scene, release
	ed._begin_drag(1)
	ed._input(motion(drop))
	print("ghost visible=", ed._ghost.visible, " ghost pos=", ed._ghost.global_position)
	ed._input(click(drop, false))
	var o = node.scene_layer.objects[0]
	print("dropped kind=", o.label(), " at x=%.2f z=%.2f  selected=%s" % [o.x, o.z, ed._selected == o])
	# click-select empty ground clears; click on it selects; drag moves
	var screen: Vector2 = node._camera.unproject_position(o.body.position)
	ed.handle_input(click(Vector2(5, 5), true)); ed.handle_input(click(Vector2(5, 5), false))
	print("empty click selected=", ed._selected)
	ed.handle_input(click(screen, true))
	print("click on object selected=", ed._selected == o)
	var x0: float = o.x; var z0: float = o.z
	ed.handle_input(motion(screen + Vector2(80, 0)))
	ed.handle_input(click(screen + Vector2(80, 0), false))
	print("moved dx=%.2f dz=%.2f body pos=%s" % [o.x - x0, o.z - z0, o.body.position])
	# a plain click on the palette button (released over the panel) drops in front of the camera
	ed._begin_drag(3)
	ed._input(click(ed.panel.get_global_rect().get_center(), false))
	print("objects after panel click=", node.scene_layer.objects.size(), " last=", node.scene_layer.objects.back().label())
	# free camera: RMB look
	var yaw0: float = ed._yaw
	ed.handle_input(click(Vector2(10, 10), true, MOUSE_BUTTON_RIGHT))
	var m := InputEventMouseMotion.new(); m.relative = Vector2(100, 0); ed.handle_input(m)
	ed.handle_input(click(Vector2(10, 10), false, MOUSE_BUTTON_RIGHT))
	print("yaw changed=", ed._yaw != yaw0)
	quit()
