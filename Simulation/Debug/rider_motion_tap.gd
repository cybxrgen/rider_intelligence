extends "res://Simulation/Core/sim_force_provider.gd"
## Debug only: a force provider that applies NO force. Registered so the motion reader runs once per fixed step; keeps the
## contact positions the machine actually takes and recent predictions, to compare the two. Reads, never writes.

const Reader = preload("res://Simulation/Rider/rider_motion_reader.gd")
const Predictor = preload("res://Simulation/Rider/rider_trajectory_predictor.gd")

## Steps between predictions (12 = 10 Hz at 120 Hz) and predictions kept: the oldest is 2 s old.
const STRIDE: int = 12
const KEPT: int = 21
const SAMPLES: int = 253

var reader: Reader = Reader.new()
var predictor: Predictor = Predictor.new()
var assembly = null
## Actual contacts, one per step, newest last: {rear, front}.
var actual: Array = []
## Copies of predictions, newest last: {step, horizon, rear, front, times, confidence}.
var predictions: Array = []
var steps: int = 0


func _init(bike = null) -> void:
	assembly = bike


func apply_forces(dt: float, _config) -> void:
	var state = reader.read(assembly, dt)
	if not state.valid:
		actual.clear()
		predictions.clear()
		return
	actual.append({"rear": state.rear_contact, "front": state.front_contact})
	if actual.size() > SAMPLES:
		actual.pop_front()
	if steps % STRIDE == 0:
		var p = predictor.predict(state)
		var n: int = p.rear.count
		predictions.append({"step": steps, "horizon": p.horizon, "rear": p.rear.positions.slice(0, n),
			"front": p.front.positions.slice(0, n), "times": p.rear.times.slice(0, n), "confidence": p.confidence.slice(0, n)})
		if predictions.size() > KEPT:
			predictions.pop_front()
	steps += 1


## The prediction to judge against what happened: the oldest usable one kept. {} if none.
func judged() -> Dictionary:
	for p in predictions:
		if p.times.size() > 1:
			return p
	return {}


## Actual samples from the step `p` was made to now.
func actual_since(p: Dictionary) -> Array:
	return actual.slice(maxi(actual.size() - (steps - p.step), 0))


## Horizontal errors {rear, front} of `p` at `horizon` seconds, or {} if it has not happened yet or was not covered.
func errors(p: Dictionary, horizon: float, dt: float) -> Dictionary:
	if p.is_empty() or horizon > p.horizon + 1.0e-9:
		return {}
	var since: Array = actual_since(p)
	var j: int = roundi(horizon / dt)
	if j >= since.size():
		return {}
	var i: int = 1
	while i < p.times.size() - 1 and p.times[i] < horizon:
		i += 1
	var w: float = clampf((horizon - p.times[i - 1]) / maxf(p.times[i] - p.times[i - 1], 1.0e-9), 0.0, 1.0)
	var out: Dictionary = {}
	for wheel in ["rear", "front"]:
		var error: Vector3 = since[j][wheel] - p[wheel][i - 1].lerp(p[wheel][i], w)
		out[wheel] = Vector2(error.x, error.z).length()
	return out
