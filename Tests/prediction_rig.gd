extends RefCounted
## Fixture for the trajectory predictor (not a test file): the prototype motorcycle with tyre patches and the active rider,
## launched at speed and driven by a script of control commands. Records the measured motion after every step, so that
## predictions can be replayed from any step and compared with where the wheels actually went.

const SimWorld = preload("res://Simulation/Core/sim_world.gd")
const MotorcyclePrototype = preload("res://Simulation/Motorcycle/motorcycle_prototype.gd")
const MotorcycleBuilder = preload("res://Simulation/Motorcycle/motorcycle_builder.gd")
const RiderBuilder = preload("res://Simulation/Rider/rider_builder.gd")
const Reader = preload("res://Simulation/Rider/rider_motion_reader.gd")
const State = preload("res://Simulation/Rider/rider_motion_state.gd")
const Predictor = preload("res://Simulation/Rider/rider_trajectory_predictor.gd")

const DT: float = 1.0 / 120.0

var world
var bike
var rider
var reader: Reader = Reader.new()
## One State per completed step, plus the initial one.
var log: Array = []
var faulted: bool = false


func _init(speed: float, gear: int = 0) -> void:
	world = SimWorld.new()
	bike = MotorcycleBuilder.build(MotorcyclePrototype.config_with_patches(), world)
	rider = RiderBuilder.build(bike)
	for body in world.bodies:
		body.linear_velocity = Vector3(0.0, 0.0, -speed)
	for pair in [[bike.front_wheel, bike.config.front_wheel_radius], [bike.rear_wheel, bike.config.rear_wheel_radius]]:
		pair[0].angular_velocity = (pair[0].orientation * Vector3.RIGHT) * (-speed / pair[1])
	if gear > 0:
		bike.controls.set_gear(gear)
	record()


func record() -> void:
	var s: State = reader.read(bike, DT)
	var copy: State = State.new()
	for p in State.new().get_property_list():
		if p.usage & PROPERTY_USAGE_SCRIPT_VARIABLE:
			copy.set(p.name, s.get(p.name))
	log.append(copy)


## `command` is called with the time since the start of this call and returns [throttle, brake, steering].
func run(seconds: float, command: Callable) -> void:
	for i in roundi(seconds / DT):
		var c: Array = command.call(i * DT)
		bike.controls.set_inputs(c[0], c[1], c[2])
		if not world.step():
			faulted = true
			return
		record()


static func hold(throttle: float, brake: float, steering: float) -> Callable:
	return func(_t: float) -> Array: return [throttle, brake, steering]


## Errors of the predictions made from steps [first, last) every `stride` steps, at each horizon (s).
## Returns {"rejected": n, horizon: {"rear": M, "front": M, "confidence": [], "within": []}} with M = {"lat", "along",
## "horizontal", "heading"}. lat / along are in the axes of that wheel's PREDICTED path (+ left / + the real wheel is
## further on); heading is predicted to actual direction of travel of the contact (rad), omitted near standstill.
## within is 1 when both contacts are within the predictor's TOLERANCE.
func evaluate(predictor: Predictor, first: int, last: int, horizons: Array, stride: int = 12) -> Dictionary:
	var out: Dictionary = {"rejected": 0}
	for h in horizons:
		out[h] = {"confidence": [], "within": []}
		for wheel in ["rear", "front"]:
			out[h][wheel] = {"lat": [], "along": [], "horizontal": [], "heading": []}
	for k in range(first, mini(last, log.size()), stride):
		var p = predictor.predict(log[k])
		if not p.is_usable():
			out.rejected += 1
			continue
		for h in horizons:
			var j: int = k + roundi(h / DT)
			if j >= log.size() or h > p.horizon + 1.0e-9:
				continue
			var i: int = 1
			while i < p.rear.count - 1 and p.rear.times[i] < h:
				i += 1
			var w: float = clampf((h - p.rear.times[i - 1]) / maxf(p.rear.times[i] - p.rear.times[i - 1], 1.0e-9), 0.0, 1.0)
			var within: bool = true
			for wheel in ["rear", "front"]:
				var path = p.get(wheel)
				var field: String = wheel + "_contact"
				var forward: Vector3 = path.positions[i] - path.positions[i - 1]
				forward.y = 0.0
				forward = forward.normalized()
				var error: Vector3 = log[j].get(field) - path.positions[i - 1].lerp(path.positions[i], w)
				error.y = 0.0
				var m: Dictionary = out[h][wheel]
				m.lat.append(error.dot(Vector3.UP.cross(forward)))
				m.along.append(error.dot(forward))
				m.horizontal.append(error.length())
				var moved: Vector3 = log[mini(j + 3, log.size() - 1)].get(field) - log[j - 3].get(field)
				moved.y = 0.0
				if moved.length() > 0.02:
					m.heading.append(forward.signed_angle_to(moved, Vector3.UP))
				within = within and error.length() <= Predictor.TOLERANCE
			out[h].confidence.append(lerpf(p.confidence[i - 1], p.confidence[i], w))
			out[h].within.append(1.0 if within else 0.0)
	return out


static func rms(values: Array) -> float:
	if values.is_empty():
		return NAN
	var sum: float = 0.0
	for v in values:
		sum += v * v
	return sqrt(sum / values.size())


static func worst(values: Array) -> float:
	var result: float = 0.0
	for v in values:
		result = maxf(result, absf(v))
	return result
