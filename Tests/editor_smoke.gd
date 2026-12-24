extends SceneTree
func _init() -> void:
	var scene = load("res://Scenes/motorcycle_test.tscn") if ResourceLoader.exists("res://Scenes/motorcycle_test.tscn") else null
	var node = scene.instantiate() if scene != null else load("res://Scenes/motorcycle_test.gd").new()
	root.add_child(node)
	await process_frame
	await process_frame
	var ed = node.scene_editor
	ed.set_active(true)
	print("active=", ed.active, " paused=", node.paused, " panel visible=", ed.panel.visible)
	# simulate placing each kind through the layer, then run a few frames and edit sliders
	for k in 4:
		var o = node.scene_layer.add_object(k, -3.0 + k * 1.5, -5.0)
		ed._select(o)
		for row in ed._rows_for(o):
			ed._on_slider(row[3] if row[0] in ["sx", "sy", "sz"] and false else ed._get_value(o, row[0]), row, Label.new())
	node.paused = false
	for i in 90: await process_frame
	print("objects=", node.scene_layer.objects.size(), " fault='", node.world.numerical_fault, "'")
	node._build_scenario()  # R: objects survive
	for i in 10: await process_frame
	print("after R objects=", node.scene_layer.objects.size(), " bodies alive=", node.scene_layer.objects.all(func(o): return o.body != null))
	ed._select(node.scene_layer.objects[1]); ed._on_delete()
	print("after delete objects=", node.scene_layer.objects.size())
	ed.set_active(false)
	print("exit paused=", node.paused)
	quit()
