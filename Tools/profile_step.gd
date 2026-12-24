extends SceneTree
## Physics-step cost profile of the ridden motorcycle scene (headless, CPU only; nothing is written to the project).
##
##   godot --headless --path <project_dir> --script res://Tools/profile_step.gd
##
## Builds res://Scenes/motorcycle_test.tscn, drives it manually (its own _process is disabled) with a steady throttle, and prints:
##   - the cost of ONE fixed step (median / p95 / max) and its share of the real-time budget (SimConfig.fixed_timestep),
##   - the cost of the non-physics per-frame work (renderer sync, debug overlay, label text),
##   - the cost per constraint class (prepare / physical iterations / split iterations / finish) on the settled riding state.
## Reading it: at 60 FPS a frame must run 2 fixed steps (dt = 1/120 s), so  frame CPU ~ 2 x step median + non-physics work  must stay
## well below 16.7 ms. When one step costs more than dt (8.33 ms), the world falls behind, each frame needs more steps (up to
## SimConfig.max_steps_per_frame) and the frame rate collapses; that is the failure this tool is meant to expose early.
## Measure on the machine / build that shows the problem (editor run with the debugger attached is slower than a release export).

const FRAMES: int = 360
const SETTLE: int = 300
const REPS: int = 40


func _us() -> int:
	return Time.get_ticks_usec()


func _class_of(c) -> String:
	return c.get_script().resource_path.get_file().get_basename()


func _initialize() -> void:
	var scene = load("res://Scenes/motorcycle_test.tscn").instantiate()
	root.add_child(scene)
	await process_frame
	scene.set_process(false)
	var world = scene.world
	var asm = scene.assembly
	var dt: float = world.config.fixed_timestep
	print("fixed step %.3f ms (%.0f Hz), solver iterations %d, max steps per frame %d, %d bodies, %d constraints" % [dt * 1000.0, 1.0 / dt,
		world.config.solver_iterations, world.config.max_steps_per_frame, world.bodies.size(), world.constraints.size()])

	var steps: Array = []
	var other_us: int = 0
	for f in FRAMES:
		asm.controls.set_inputs(0.6 if f > 30 else 0.0, 0.0, 0.0)
		var t0: int = _us()
		world.advance(dt)  # exactly one fixed step
		var t1: int = _us()
		steps.append((t1 - t0) / 1000.0)
		scene.renderer.render(1.0)
		scene.debug_overlay.update_overlay(1.0)
		scene._update_contact_markers(1.0)
		var label: String = "%s\n%s\n%s\n%s\n%s" % [scene.debug_overlay.build_report(), scene._joint_report(), scene._fork_report(), scene._contact_report(), scene._box_contact_report()]
		other_us += _us() - t1
	steps.sort()
	var median: float = steps[FRAMES / 2]
	print("step  median %.2f ms   p95 %.2f ms   max %.2f ms   -> median = %.0f %% of the real-time budget (%.2f ms)" % [median, steps[int(FRAMES * 0.95)], steps[FRAMES - 1], 100.0 * median / (dt * 1000.0), dt * 1000.0])
	print("non-physics frame work %.2f ms; estimated CPU per frame at 60 FPS (2 steps) = %.1f ms of 16.7 ms" % [other_us / 1000.0 / FRAMES, 2.0 * median + other_us / 1000.0 / FRAMES])

	for f in SETTLE:
		asm.controls.set_inputs(0.6, 0.0, 0.0)
		world.advance(dt)
	var iters: int = world.config.solver_iterations
	var t_prep: Dictionary = {}
	var t_phys: Dictionary = {}
	var t_split: Dictionary = {}
	var t_fin: Dictionary = {}
	var count: Dictionary = {}
	for r in REPS:
		var active: Array = []
		for c in world.constraints:
			if c.enabled:
				var k: String = _class_of(c)
				count[k] = count.get(k, 0) + (1 if r == 0 else 0)
				var a: int = _us()
				c.prepare(dt, world.config)
				t_prep[k] = t_prep.get(k, 0) + _us() - a
				active.append(c)
		for it in iters:
			for c in active:
				var k2: String = _class_of(c)
				var a2: int = _us()
				c.solve_iteration()
				t_phys[k2] = t_phys.get(k2, 0) + _us() - a2
		for c in active:
			c.body_a.clear_split_velocity()
			c.body_b.clear_split_velocity()
		for it in iters:
			for c in active:
				var k3: String = _class_of(c)
				var a3: int = _us()
				c.solve_split_iteration()
				t_split[k3] = t_split.get(k3, 0) + _us() - a3
		for c in active:
			var k4: String = _class_of(c)
			var a4: int = _us()
			c.finish()
			t_fin[k4] = t_fin.get(k4, 0) + _us() - a4
	print("per constraint class, ms per step (timer overhead included, so the sum is a little above the step median):")
	for k in count:
		var total: float = (t_prep.get(k, 0) + t_phys.get(k, 0) + t_split.get(k, 0) + t_fin.get(k, 0)) / 1000.0 / REPS
		print("  %-28s n=%2d  prepare %6.3f  physical %6.3f  split %6.3f  finish %6.3f  | total %6.3f" % [k, count[k], t_prep.get(k, 0) / 1000.0 / REPS,
			t_phys.get(k, 0) / 1000.0 / REPS, t_split.get(k, 0) / 1000.0 / REPS, t_fin.get(k, 0) / 1000.0 / REPS, total])
	quit()
