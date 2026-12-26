extends SceneTree
## Measurement tool (not a test): sampling cost of the Stage 2 perception and how often a narrow box is missed.
##   godot --headless --path . --script res://Tools/rider_perception_profile.gd

const Scene = preload("res://Scenes/rider_perception_test.gd")
const Shape = preload("res://Simulation/Scene/scene_shape.gd")
const SurfaceSample = preload("res://Simulation/Rider/rider_surface_sample.gd")
const ProbePath = preload("res://Simulation/Debug/perception_probe_path.gd")

const REPEATS: int = 400
const PLACEMENTS: int = 200


var scene = null


func _initialize() -> void:
	scene = Scene.new()
	root.add_child(scene)


## Runs on the first frame, after the scene's _ready.
func _process(_delta: float) -> bool:
	print("COST per 64-point profile, ms (median / p95 of %d)" % REPEATS)
	for objects in [0, 4, 24]:
		scene.scene_layer.clear_objects()
		for i in objects:
			# Boxes along the path, so that the column tests run and not only the bounding-sphere rejection.
			scene.scene_layer.add_object(Shape.Kind.BOX, 0.0, -2.0 - 30.0 * i / maxi(objects, 1))
		ProbePath.fill(scene.probe, Vector3.ZERO, Vector3.FORWARD, 0.0, 0.5, 10.0)
		var times: PackedFloat64Array = PackedFloat64Array()
		for i in REPEATS:
			var start: int = Time.get_ticks_usec()
			scene.sampler.sample(scene.environment_adapter, scene.probe)
			times.append((Time.get_ticks_usec() - start) / 1000.0)
		times.sort()
		print("  %2d boxes: %.3f / %.3f" % [objects, times[REPEATS / 2], times[REPEATS * 95 / 100]])

	print("NARROW BOX: fraction of %d placements along a straight path that no sample point hits" % PLACEMENTS)
	for spacing in [0.25, 0.5, 1.0]:
		var line: String = "  spacing %.2f m:" % spacing
		for length in [0.1, 0.25, 0.5, 1.0]:
			var missed: int = 0
			for i in PLACEMENTS:
				scene.scene_layer.clear_objects()
				var o = scene.scene_layer.add_object(Shape.Kind.BOX, 0.0, -10.0 - spacing * (i + 0.5) / PLACEMENTS)
				o.size = Vector3(1.5, 0.12, length)
				scene.scene_layer.rebuild_object(o)
				ProbePath.fill(scene.probe, Vector3.ZERO, Vector3.FORWARD, 0.0, spacing, 10.0)
				var profile = scene.sampler.sample(scene.environment_adapter, scene.probe)
				var hit: bool = false
				for p in profile.count:
					hit = hit or profile.points[p].sample.surface == SurfaceSample.Surface.BOX
				if not hit:
					missed += 1
			line += "  L=%.2f m: %.2f" % [length, float(missed) / PLACEMENTS]
		print(line)
	return true
