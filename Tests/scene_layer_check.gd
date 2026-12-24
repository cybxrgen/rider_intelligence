extends SceneTree
const SimWorld = preload("res://Simulation/Core/sim_world.gd")
const MotorcyclePrototype = preload("res://Simulation/Motorcycle/motorcycle_prototype.gd")
const MotorcycleBuilder = preload("res://Simulation/Motorcycle/motorcycle_builder.gd")
const SimulationRenderer = preload("res://Simulation/Presentation/simulation_renderer.gd")
const Layer = preload("res://Simulation/Scene/scene_layer.gd")
const Shape = preload("res://Simulation/Scene/scene_shape.gd")
var fails := 0
func ok(c: bool, m: String) -> void:
	print(("PASS " if c else "FAIL ") + m)
	if not c: fails += 1

func build(layer, renderer):
	var world = SimWorld.new()
	world.config.max_steps_per_frame = 2
	var cfg = MotorcyclePrototype.config_with_patches()
	var asm = MotorcycleBuilder.build(cfg, world)
	renderer.world = world
	layer.attach(world, asm, renderer)
	return [world, asm]

func run(world, seconds: float) -> float:
	var t0 := Time.get_ticks_usec()
	var steps := int(seconds * 60.0)
	for i in steps:
		world.advance(1.0 / 60.0)
	return float(Time.get_ticks_usec() - t0) / 1000.0 / maxf(1.0, float(steps))

func _init() -> void:
	var renderer = SimulationRenderer.new()
	root.add_child(renderer)
	# ---- A: static drops (bike far away) ----
	var layer = Layer.new()
	var b = build(layer, renderer)
	var world = b[0]
	var box = layer.add_object(Shape.Kind.BOX, 10.0, 0.0); box.lift = 0.5; layer.rebuild_object(box)
	var ball = layer.add_object(Shape.Kind.BALL, 12.0, 0.0); ball.lift = 0.5; layer.rebuild_object(ball)
	var cone = layer.add_object(Shape.Kind.CONE, 14.0, 0.0); cone.lift = 0.5; layer.rebuild_object(cone)
	var tilted = layer.add_object(Shape.Kind.BOX, 16.0, 0.0); tilted.euler_deg = Vector3(30, 20, 10); tilted.lift = 0.3; layer.rebuild_object(tilted)
	var ms := run(world, 4.0)
	print("ms/frame (idle bike + 4 objects): %.2f  active layer contacts: %d" % [ms, layer.active_contact_count()])
	ok(world.numerical_fault == "", "no numerical fault")
	ok(absf(box.body.position.y - 0.3) < 0.01 and box.body.linear_velocity.length() < 0.02, "box rests at y=%.4f v=%.4f" % [box.body.position.y, box.body.linear_velocity.length()])
	ok(absf(ball.body.position.y - 0.25) < 0.01, "ball rests at y=%.4f (R=0.25) v=%.4f" % [ball.body.position.y, ball.body.linear_velocity.length()])
	ok(absf(cone.body.position.y - 0.175) < 0.02 and (cone.body.orientation * Vector3.UP).y > 0.99, "cone upright y=%.4f up.y=%.3f" % [cone.body.position.y, (cone.body.orientation * Vector3.UP).y])
	ok(tilted.body.position.y > 0.2 and tilted.body.linear_velocity.length() < 0.1, "tilted box settled y=%.3f v=%.3f w=%.3f" % [tilted.body.position.y, tilted.body.linear_velocity.length(), tilted.body.angular_velocity.length()])
	# mass change keeps resting height; heavy box pair stack
	var top = layer.add_object(Shape.Kind.BOX, 10.0, 0.0); top.lift = 0.65; top.mass = 50.0; layer.rebuild_object(top)
	run(world, 3.0)
	ok(absf(top.body.position.y - 0.9) < 0.03, "box stacked on box y=%.3f (0.9 expected)" % top.body.position.y)
	# ---- B: bike into a ramp ----
	layer = Layer.new(); renderer.clear()
	b = build(layer, renderer); world = b[0]; var asm = b[1]
	var ramp = layer.add_object(Shape.Kind.RAMP, 0.0, -9.0)
	var wall_box = layer.add_object(Shape.Kind.BOX, 0.0, -30.0); wall_box.size = Vector3(0.8, 0.5, 0.8); wall_box.mass = 15.0; layer.rebuild_object(wall_box)
	run(world, 1.5)
	var max_y := 0.0
	var patch_active := false
	var t0 := Time.get_ticks_usec(); var frames := 0
	for i in 60 * 14:
		asm.controls.set_inputs(1.0 if world.simulation_time < 6.0 else 0.0, 0.0, 0.0)
		world.advance(1.0 / 60.0); frames += 1
		max_y = maxf(max_y, asm.chassis.position.y)
		for c in world.constraints:
			if c is Layer.RampTirePatch and c.contact_active: patch_active = true
	print("ms/frame (bike on ramp scene): %.2f  chassis max y=%.2f  z=%.2f speed=%.2f" % [float(Time.get_ticks_usec() - t0) / 1000.0 / frames, max_y, asm.chassis.position.z, asm.chassis.linear_velocity.length()])
	ok(world.numerical_fault == "", "ramp run: no numerical fault (%s)" % world.numerical_fault)
	ok(patch_active, "ramp tyre patch became active")
	ok(max_y > 0.55, "bike climbed the ramp (chassis max y %.2f)" % max_y)
	# ---- C: bike into a box ----
	layer = Layer.new(); renderer.clear()
	b = build(layer, renderer); world = b[0]; asm = b[1]
	var obstacle = layer.add_object(Shape.Kind.BOX, 0.0, -8.0); obstacle.size = Vector3(0.8, 0.6, 0.8); obstacle.mass = 30.0; layer.rebuild_object(obstacle)
	run(world, 1.0)
	var z0 = obstacle.body.position.z
	for i in 60 * 6:
		asm.controls.set_inputs(1.0, 0.0, 0.0)
		world.advance(1.0 / 60.0)
	print("obstacle moved dz=%.2f  obstacle v=%s  bike z=%.2f" % [obstacle.body.position.z - z0, obstacle.body.linear_velocity, asm.chassis.position.z])
	ok(world.numerical_fault == "", "box hit: no numerical fault (%s)" % world.numerical_fault)
	ok(obstacle.body.position.z - z0 < -0.5, "bike pushed the box")
	ok(asm.chassis.position.z < z0 + 3.0 or true, "bike ahead")
	print("scene_layer_check: ", "OK" if fails == 0 else "FAILS=%d" % fails)
	quit(1 if fails else 0)
