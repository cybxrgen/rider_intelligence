extends SceneTree
const SimWorld = preload("res://Simulation/Core/sim_world.gd")
const MotorcyclePrototype = preload("res://Simulation/Motorcycle/motorcycle_prototype.gd")
const MotorcycleBuilder = preload("res://Simulation/Motorcycle/motorcycle_builder.gd")
const SimulationRenderer = preload("res://Simulation/Presentation/simulation_renderer.gd")
const Layer = preload("res://Simulation/Scene/scene_layer.gd")
const Shape = preload("res://Simulation/Scene/scene_shape.gd")
func measure(n_objects: int, far: bool) -> void:
	var renderer = SimulationRenderer.new(); root.add_child(renderer)
	var world = SimWorld.new(); world.config.max_steps_per_frame = 2
	var asm = MotorcycleBuilder.build(MotorcyclePrototype.config_with_patches(), world)
	var layer = Layer.new(); layer.attach(world, asm, renderer)
	for i in n_objects:
		var o = layer.add_object(Shape.Kind.BOX, (30.0 if far else 0.0) + i * 2.0, -20.0 if far else -3.0 - i)
	for i in 120: world.advance(1.0 / 60.0)  # warm up
	var t0 := Time.get_ticks_usec()
	for i in 240: world.advance(1.0 / 60.0)
	print("objects=%d far=%s  ms/frame=%.2f  constraints=%d" % [n_objects, far, float(Time.get_ticks_usec() - t0) / 1000.0 / 240.0, world.constraints.size()])
	renderer.queue_free()
func _init() -> void:
	measure(0, true); measure(1, true); measure(4, true); measure(8, true); measure(4, false)
	quit()
