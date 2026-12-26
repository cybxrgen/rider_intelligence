extends "res://Tests/sim_test_case.gd"
## The rider perception test scene and its debug view: probe path geometry, the course as the adapter reports it, keys, moving
## geometry, and that sampling and drawing leave the simulation bit-identical. Appearance is not covered (visual inspection).

const ProbePath = preload("res://Simulation/Debug/perception_probe_path.gd")
const Trajectory = preload("res://Simulation/Rider/rider_trajectory.gd")
const SurfaceSample = preload("res://Simulation/Rider/rider_surface_sample.gd")
const Scene = preload("res://Scenes/rider_perception_test.gd")
const Sampler = preload("res://Simulation/Rider/rider_horizon_sampler.gd")
const EnvironmentAdapter = preload("res://Simulation/Scene/scene_layer_environment_adapter.gd")


func _open():
	var scene = Scene.new()
	(Engine.get_main_loop() as SceneTree).root.add_child(scene)
	# The runner executes tests before the tree starts processing, so _ready may not have run yet.
	if scene.world == null:
		scene._ready()
	return scene


func _key(scene, keycode: int) -> void:
	var event: InputEventKey = InputEventKey.new()
	event.keycode = keycode
	event.pressed = true
	scene._unhandled_input(event)


func _close(scene) -> void:
	scene.get_parent().remove_child(scene)
	scene.free()


func test_probe_path_geometry() -> void:
	var path: Trajectory = Trajectory.new()
	ProbePath.fill(path, Vector3(1.0, 0.7, 2.0), Vector3(0.0, 0.3, -1.0), 0.0, 0.5, 0.0)
	check(path.count == Trajectory.CAPACITY, "full")
	# Straight: 20 points of 0.5 m along -Z, on the ground, timed at the nominal speed (float32 tolerance).
	check(path.positions[20].distance_to(Vector3(1.0, 0.0, -8.0)) < 1.0e-5, "straight point")
	check(absf(path.times[20] - 10.0 / ProbePath.NOMINAL_SPEED) < 1.0e-9, "nominal time")
	# Positive curvature turns left (-X when facing -Z); every point lies on the circle of radius 1 / k.
	ProbePath.fill(path, Vector3.ZERO, Vector3.FORWARD, 0.1, 0.5, 20.0)
	check(path.positions[20].x < -1.0, "left")
	for i in [1, 20, 63]:
		check(absf(path.positions[i].distance_to(Vector3(-10.0, 0.0, 0.0)) - 10.0) < 1.0e-4, "on the circle")
	check(absf(path.times[20] - 0.5) < 1.0e-9, "time at speed")
	ProbePath.fill(path, Vector3.ZERO, Vector3.UP, 0.0, 0.5, 0.0)
	check(path.count == 0, "no ground heading gives no path")


func test_course_is_classified() -> void:
	var scene = _open()
	scene._update_perception()
	var profile = scene.sampler.profile
	var seen: Dictionary = {}
	for i in profile.count:
		seen["%d/%d" % [profile.points[i].sample.status, profile.points[i].sample.surface]] = true
	var S = SurfaceSample.Status
	check(seen.has("%d/%d" % [S.VALID, SurfaceSample.Surface.GROUND]), "ground is valid")
	check(seen.has("%d/%d" % [S.VALID, SurfaceSample.Surface.RAMP]), "static ramp is valid")
	check(seen.has("%d/%d" % [S.UNCERTAIN, SurfaceSample.Surface.BOX]), "a movable box ahead in time is uncertain")
	check(seen.has("%d/%d" % [S.UNSUPPORTED, SurfaceSample.Surface.NONE]), "the cone is unsupported")
	check(scene._steering_pose().environment_provider == scene.environment_adapter, "provider injected")
	_close(scene)


func test_keys_change_the_probe() -> void:
	var scene = _open()
	_key(scene, KEY_Z)
	check(scene.curvature > 0.0, "Z bends left")
	_key(scene, KEY_3)
	check(scene.curvature == 0.0, "3 straightens")
	_key(scene, KEY_BRACKETRIGHT)
	_key(scene, KEY_BRACKETRIGHT)
	check(scene.spacing == 1.0, "spacing stops at the coarsest")
	_key(scene, KEY_T)
	var held: Vector3 = scene.probe.positions[10]
	scene.curvature = 0.1  # ignored while frozen
	scene._update_perception()
	check(scene.probe.positions[10] == held, "frozen path stays")
	_key(scene, KEY_R)
	check(not scene.frozen and scene.environment_adapter.assembly == scene.assembly, "reset rebuilds the adapter")
	_close(scene)


func test_pushed_box_is_reported_as_moving() -> void:
	var scene = _open()
	_key(scene, KEY_6)
	for i in 30:
		scene.world.step()
	scene._update_perception()
	check(scene.sampler.profile.moving_geometry, "moving geometry flagged")
	for i in 210:
		scene.world.step()
	var sample: SurfaceSample = SurfaceSample.new()
	scene.environment_adapter.query(Vector3(0.0, 0.0, -10.5), 0.0, sample)
	check(sample.surface == SurfaceSample.Surface.BOX, "the box slid onto the course centre line")
	_close(scene)


func test_perception_view_does_not_touch_the_simulation() -> void:
	var watched = _open()
	var control = _open()
	control.overlay_visible = false
	for i in 120:
		watched.world.step()
		watched._update_perception()
		control.world.step()
	var same: bool = true
	for i in watched.world.bodies.size():
		var a = watched.world.bodies[i]
		var b = control.world.bodies[i]
		same = same and a.position == b.position and a.orientation == b.orientation and a.linear_velocity == b.linear_velocity
	check(same, "bit-identical with and without the overlay sampling and drawing")
	_close(watched)
	_close(control)


## The scene must show what the Stage 2 code says, not a copy of it: same scripts, same numbers as a fresh sampler and adapter
## on the same path, and no environment query of its own in the debug files.
func test_scene_uses_the_stage_2_provider_sampler_and_adapter() -> void:
	var scene = _open()
	scene._update_perception()
	check(scene.sampler.get_script() == Sampler, "Stage 2 sampler")
	check(scene.environment_adapter.get_script() == EnvironmentAdapter, "Stage 2 SceneLayer adapter")
	var shown = scene.sampler.profile
	var fresh = Sampler.new().sample(EnvironmentAdapter.new(scene.assembly, scene.scene_layer), scene.probe)
	check(shown.count == fresh.count and shown.feature_count == fresh.feature_count and shown.count > 0, "same size")
	var same: bool = true
	for i in mini(shown.count, fresh.count):
		var a = shown.points[i].sample
		var b = fresh.points[i].sample
		same = same and a.status == b.status and a.surface == b.surface and a.position == b.position and a.normal == b.normal
	check(same, "identical samples")
	for path in ["res://Scenes/rider_perception_test.gd", "res://Simulation/Debug/rider_perception_view.gd",
			"res://Simulation/Debug/perception_probe_path.gd"]:
		var source: String = FileAccess.get_file_as_string(path)
		check(not source.is_empty() and not source.contains(".query("), "%s queries the environment itself" % path.get_file())
	_close(scene)
