extends "res://Tests/sim_test_case.gd"
## Environment perception: provider contract, SceneLayer adapter, horizon sampler, and that none of it touches the simulation.

const MotorcyclePrototype = preload("res://Simulation/Motorcycle/motorcycle_prototype.gd")
const MotorcycleBuilder = preload("res://Simulation/Motorcycle/motorcycle_builder.gd")
const RiderBuilder = preload("res://Simulation/Rider/rider_builder.gd")
const SceneLayer = preload("res://Simulation/Scene/scene_layer.gd")
const Shape = preload("res://Simulation/Scene/scene_shape.gd")
const Adapter = preload("res://Simulation/Scene/scene_layer_environment_adapter.gd")
const Provider = preload("res://Simulation/Rider/rider_environment_provider.gd")
const Sample = preload("res://Simulation/Rider/rider_surface_sample.gd")
const Trajectory = preload("res://Simulation/Rider/rider_trajectory.gd")
const Sampler = preload("res://Simulation/Rider/rider_horizon_sampler.gd")
const Synthetic = preload("res://Tests/synthetic_environment_provider.gd")


## SceneLayer only needs somewhere to put meshes.
class Renderer:
	var proxies: Array = []
	func add_mesh(_body, _mesh, _color) -> void:
		proxies.append(null)


func _scene() -> Dictionary:
	var world: SimWorld = SimWorld.new()
	var bike = MotorcycleBuilder.build(MotorcyclePrototype.config_with_patches(), world)
	var rider = RiderBuilder.build(bike)
	var layer = SceneLayer.new()
	layer.attach(world, bike, Renderer.new())
	return {"world": world, "bike": bike, "rider": rider, "layer": layer, "adapter": Adapter.new(bike, layer)}


func _ask(provider, x: float, z: float, time: float = 0.0, y: float = 0.5):
	var out = Sample.new()
	provider.query(Vector3(x, y, z), time, out)
	return out


## Straight path along -Z, one point per metre from s = first, at 10 m/s.
func _straight(first: int, last: int, x: float = 0.0) -> Trajectory:
	var t: Trajectory = Trajectory.new()
	for s in range(first, last + 1):
		t.add(Vector3(x, 0.5, -s), s, s / 10.0)
	return t


func test_base_provider_knows_nothing() -> void:
	var out = _ask(Provider.new(), 0.0, 0.0)
	check(out.status == Sample.Status.UNSUPPORTED and not out.has_surface(), "no knowledge is not flat ground")


func test_adapter_ground_ramp_and_box() -> void:
	var scene: Dictionary = _scene()
	var ramp = scene.layer.add_object(Shape.Kind.RAMP, 0.0, -10.0)
	var box = scene.layer.add_object(Shape.Kind.BOX, 0.0, -20.0)
	var flat = _ask(scene.adapter, 3.0, -5.0)
	check(flat.status == Sample.Status.VALID and flat.surface == Sample.Surface.GROUND, "ground")
	check_near(flat.position.y, 0.0, 1e-6, "ground height")
	check_near(flat.normal.y, 1.0, 1e-6, "ground normal")
	for z in [-9.0, -10.0, -11.0]:
		var on = _ask(scene.adapter, 0.2, z)
		check(on.surface == Sample.Surface.RAMP and on.motion == Sample.Motion.STATIC, "static ramp at %s" % z)
		check_near(on.position.y, 0.5 * (-8.5 - z) / 3.0, 1e-5, "ramp height at %s" % z)
		check_near(on.normal.z / on.normal.y, 0.5 / 3.0, 1e-5, "ramp normal at %s" % z)
	check(_ask(scene.adapter, 1.0, -10.0).surface == Sample.Surface.GROUND, "beside the ramp is ground")
	var top = _ask(scene.adapter, 0.0, -20.0)
	check(top.surface == Sample.Surface.BOX and top.motion == Sample.Motion.DYNAMIC, "box is dynamic")
	check_near(top.position.y, 0.6, 1e-5, "box top")
	check(top.source_id == box.body.get_instance_id() and top.source_id != ramp.body.get_instance_id(), "source identity")
	check(top.status == Sample.Status.VALID and top.confidence == 0.5, "a resting box is valid now, with less than full confidence")
	check(_ask(scene.adapter, 0.0, -20.0, 1.0).status == Sample.Status.UNCERTAIN, "and not guaranteed later")
	box.body.linear_velocity = Vector3(2.0, 0.0, 0.0)
	var moving = _ask(scene.adapter, 0.0, -20.0)
	check(moving.status == Sample.Status.UNCERTAIN and moving.source_velocity.x == 2.0, "moving box is uncertain")
	check(scene.adapter.has_moving_geometry(), "moving geometry is announced")


func test_adapter_tilted_solids_match_the_shape_queries() -> void:
	var scene: Dictionary = _scene()
	for kind in [Shape.Kind.RAMP, Shape.Kind.BOX]:
		var o = scene.layer.add_object(kind, 0.0, -10.0 - 10.0 * kind)
		o.euler_deg = Vector3(12.0, 35.0, 8.0)
		scene.layer.rebuild_object(o)
		var hits: int = 0
		for i in range(-6, 7):
			for j in range(-6, 7):
				var found = _ask(scene.adapter, i * 0.2, o.z + j * 0.3)
				if found.source_id != o.body.get_instance_id():
					continue
				hits += 1
				var near: Dictionary = Shape.closest_world(o.kind, o.size, o.body.position, o.body.orientation, found.position)
				if absf(near.d) > 1e-4:
					check(false, "kind %d: reported point is %s m off the surface" % [kind, near.d])
				var above: Dictionary = Shape.closest_world(o.kind, o.size, o.body.position, o.body.orientation, found.position + Vector3.UP * 0.01)
				check(above.d > 0.0, "kind %d: nothing of the solid above the reported point" % kind)
		check(hits > 5, "kind %d: the grid hits the tilted solid (%d)" % [kind, hits])


func test_adapter_unsupported_overhead_invalid_and_missing() -> void:
	var scene: Dictionary = _scene()
	var ball = scene.layer.add_object(Shape.Kind.BALL, 0.0, -10.0)
	check(_ask(scene.adapter, 0.0, -10.0).status == Sample.Status.UNSUPPORTED, "a ball is not reported as ground")
	check(_ask(scene.adapter, 0.0, -12.0).status == Sample.Status.VALID, "its neighbour column is unaffected")
	ball.body.position.y = 5.0
	check(_ask(scene.adapter, 0.0, -10.0).surface == Sample.Surface.GROUND, "a ball overhead is not surface")
	var box = scene.layer.add_object(Shape.Kind.BOX, 4.0, -10.0)
	box.body.position.y = 3.0
	check(_ask(scene.adapter, 4.0, -10.0).surface == Sample.Surface.GROUND, "a box overhead is not surface")
	box.body.position.y = NAN
	check(_ask(scene.adapter, 0.0, -30.0).status == Sample.Status.INVALID_GEOMETRY, "an object with no usable pose blocks trust")
	var empty = Adapter.new(null, null)
	check(_ask(empty, 0.0, 0.0).status == Sample.Status.NO_SURFACE, "no ground, no surface")
	check(_ask(scene.adapter, NAN, 0.0).status == Sample.Status.INVALID_QUERY, "non-finite query")
	check(_ask(scene.adapter, 0.0, 0.0, -1.0).status == Sample.Status.INVALID_QUERY, "past time")


func test_horizon_ramp_step_features_and_slopes() -> void:
	var world = Synthetic.new()
	world.add_ramp(5.0, 4.0, 0.4)
	world.add_box(15.0, 2.0, 0.2)
	var profile = Sampler.new().sample(world, _straight(0, 30))
	check(profile.count == 31 and profile.max_spacing == 1.0, "all points")
	check_near(profile.points[7].sample.position.y, 0.2, 1e-6, "ramp height")
	check_near(profile.points[7].longitudinal_slope, 0.1, 1e-6, "ramp slope")
	check_near(profile.points[7].lateral_slope, 0.0, 1e-6, "no cross slope")
	check(profile.points[7].has_curvature and absf(profile.points[7].trajectory_curvature) < 1e-9, "straight path")
	check(profile.feature_count == 4, "ramp on/off and box on/off (%d)" % profile.feature_count)
	var step = profile.features[2]
	check(step.distance == 15.0 and step.distance_after == 14.0 and step.time == 1.5, "the step's distance and time")
	check_near(step.height_change, 0.2, 1e-6, "step height")
	for i in range(1, profile.count):
		check(profile.points[i].distance > profile.points[i - 1].distance and profile.points[i].time > profile.points[i - 1].time, "ordered")


func test_horizon_follows_the_supplied_trajectory() -> void:
	var world = Synthetic.new()
	world.add_box(10.0, 2.0, 0.2, 0.5)
	var sampler = Sampler.new()
	check(sampler.sample(world, _straight(0, 20)).feature_count == 2, "the straight path crosses the box")
	check(sampler.sample(world, _straight(0, 20, 3.0)).feature_count == 0, "a path beside it does not")
	# Left quarter circle of radius 10 starting along -Z.
	var arc: Trajectory = Trajectory.new()
	for i in 16:
		var a: float = i * 0.1
		arc.add(Vector3(-10.0 * (1.0 - cos(a)), 0.5, -10.0 * sin(a)), 10.0 * a, a)
	var profile = sampler.sample(world, arc)
	check_near(profile.points[5].trajectory_curvature, 0.1, 1e-4, "curvature of the arc, + left")


func test_horizon_unknown_invalid_stale_and_behind() -> void:
	var world = Synthetic.new()
	world.add_box(-6.0, 2.0, 0.5)
	world.overrides = [[5.0, 6.0, Sample.Status.NO_SURFACE], [9.0, 9.0, Sample.Status.INVALID_GEOMETRY], [12.0, 13.0, Sample.Status.UNCERTAIN]]
	var path: Trajectory = _straight(-8, 20)
	path.positions[8 + 15] = Vector3(NAN, 0.0, 0.0)
	var profile = Sampler.new().sample(world, path)
	check(profile.skipped_behind == 8 and profile.count == 21 and profile.feature_count == 0, "nothing behind is reported")
	check(profile.points[5].sample.status == Sample.Status.NO_SURFACE and not profile.points[5].has_slope, "gap stays unknown")
	check(profile.points[9].sample.status == Sample.Status.INVALID_GEOMETRY, "invalid geometry")
	check(profile.points[12].sample.status == Sample.Status.UNCERTAIN, "stale")
	check(profile.points[15].sample.status == Sample.Status.INVALID_QUERY, "invalid trajectory point")
	for i in [4, 7, 8, 10, 11, 14, 16]:
		var p = profile.points[i]
		check(p.sample.status == Sample.Status.VALID and p.has_slope and is_finite(p.longitudinal_slope), "neighbour %d stays good" % i)
	var near = profile.horizons[0]
	check(near.limit == 5.0 and near.count == 6 and near.valid_count == 5 and not near.complete, "5 m horizon is incomplete")
	check(Sampler.new().sample(null, path).count == 0, "no provider, empty profile")
	var short = Sampler.new().sample(Synthetic.new(), _straight(0, 10))
	check(short.horizons[0].complete and not short.horizons[2].complete, "a horizon beyond the trajectory is incomplete")


func test_horizon_is_deterministic_and_frames_are_explicit() -> void:
	var world = Synthetic.new()
	world.grade = 0.05
	world.add_ramp(5.0, 4.0, 0.8)
	var sampler = Sampler.new()
	var first: Array = _digest(sampler.sample(world, _straight(0, 20)))
	check(_digest(sampler.sample(world, _straight(0, 20))) == first, "same inputs, same profile")
	var frame = Transform3D(Basis(Vector3.UP, PI * 0.5), Vector3(1.0, 2.0, 3.0))
	var local: Vector3 = sampler.profile.position_in(3, frame)
	check((frame * local).is_equal_approx(sampler.profile.points[3].sample.position), "world -> frame -> world")
	check((frame.basis * sampler.profile.normal_in(3, frame)).is_equal_approx(sampler.profile.points[3].sample.normal), "normals rotate only")


func _digest(profile) -> Array:
	var record: Array = []
	for i in profile.count:
		var p = profile.points[i]
		record.append_array([p.distance, p.sample.status, p.sample.position, p.sample.normal, p.longitudinal_slope, p.trajectory_curvature])
	return record


func test_perception_does_not_touch_the_simulation() -> void:
	var scene: Dictionary = _scene()
	scene.layer.add_object(Shape.Kind.RAMP, 0.0, -10.0)
	scene.layer.add_object(Shape.Kind.BOX, 0.0, -20.0)
	scene.rider.steering_pose.environment_provider = scene.adapter
	for i in 5:
		scene.world.step()
	var before: PackedByteArray = _state(scene)
	for i in 10:
		Sampler.new().sample(scene.adapter, _straight(0, 30))
	check(_state(scene) == before, "bodies, gains, targets and constraint count unchanged")


func _state(scene: Dictionary) -> PackedByteArray:
	var record: Array = [scene.world.constraints.size()]
	for body in scene.world.bodies:
		record.append_array([body.position, body.orientation, body.linear_velocity, body.angular_velocity])
	for name in scene.rider.controller.actuators:
		var a = scene.rider.controller.actuators[name]
		record.append_array([a.kp, a.kd, a.target_angle, a.target_orientation])
	return var_to_bytes(record)
