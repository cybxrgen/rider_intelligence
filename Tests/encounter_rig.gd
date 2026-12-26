extends RefCounted
## Fixture for the encounter estimator (not a test file): the prototype motorcycle with tyre patches on the ground, a SceneLayer
## for obstacles, and straight or curved predictions made by the real predictor from a hand-set motion state.

const SimWorld = preload("res://Simulation/Core/sim_world.gd")
const Prototype = preload("res://Simulation/Motorcycle/motorcycle_prototype.gd")
const BikeBuilder = preload("res://Simulation/Motorcycle/motorcycle_builder.gd")
const RiderBuilder = preload("res://Simulation/Rider/rider_builder.gd")
const SceneLayer = preload("res://Simulation/Scene/scene_layer.gd")
const Shape = preload("res://Simulation/Scene/scene_shape.gd")
const Renderer = preload("res://Simulation/Presentation/simulation_renderer.gd")
const Adapter = preload("res://Simulation/Scene/scene_layer_environment_adapter.gd")
const State = preload("res://Simulation/Rider/rider_motion_state.gd")
const Predictor = preload("res://Simulation/Rider/rider_trajectory_predictor.gd")
const Estimator = preload("res://Simulation/Rider/rider_environment_encounter_estimator.gd")

var world
var bike
var rider = null
var layer
var adapter
var renderer


func _init(with_rider: bool = false) -> void:
	world = SimWorld.new()
	bike = BikeBuilder.build(Prototype.config_with_patches(), world)
	if with_rider:
		rider = RiderBuilder.build(bike)
	renderer = Renderer.new()
	renderer.world = world
	layer = SceneLayer.new()
	layer.attach(world, bike, renderer)
	adapter = Adapter.new(bike, layer)


func free_nodes() -> void:
	renderer.free()


## A solid resting on the ground with its centre at (x, z).
func add(kind: int, x: float, z: float, size: Vector3, yaw_deg: float = 0.0):
	var o = layer.add_object(kind, x, z)
	o.size = size
	o.euler_deg = Vector3(0.0, yaw_deg, 0.0)
	o.mu = layer._ground.mu
	layer.rebuild_object(o)
	return o


## Two wedges back to back with the rising toe at toe_z, `half` m up and `half` m down.
func bump(toe_z: float, height: float, x: float = 0.0, width: float = 2.0, half: float = 0.25) -> Array:
	var first = add(Shape.Kind.RAMP, x, toe_z - half * 0.5, Vector3(width, height, half))
	var second = add(Shape.Kind.RAMP, x, toe_z - half * 1.5, Vector3(width, height, half), 180.0)
	return [first, second]


## Rear contact at the origin, front 1.4 m ahead, travelling -Z.
static func prediction(speed: float, yaw_rate: float = 0.0):
	var s = State.new()
	s.valid = true
	s.rear_contact = Vector3.ZERO
	s.front_contact = Vector3(0.0, 0.0, -1.4)
	s.velocity = Vector3(0.0, 0.0, -speed)
	s.yaw_rate = yaw_rate
	s.history = 1.0
	return Predictor.new().predict(s)
