extends RefCounted
## Result of RiderTrajectoryPredictor. `rear` and `front` are ready for RiderHorizonSampler; index i is the same instant in
## both and in the arrays below. Refilled in place. Empty trajectories whenever is_usable() is false.

const Trajectory = preload("res://Simulation/Rider/rider_trajectory.gd")

enum Validity {
	VALID,
	INVALID_STATE,   ## no motion state, or not finite
	TOO_SLOW,        ## below min_speed: no direction of travel to extrapolate
	AIRBORNE,        ## neither tyre near the ground: a turning model does not apply
	FALLEN,          ## lean beyond max_lean
	SLIDING,         ## velocity far from the heading (includes rolling backwards)
}

var validity: int = Validity.INVALID_STATE
## Wheel contact paths. Distance is each wheel's own arc length from where it is now.
var rear: Trajectory = Trajectory.new()
var front: Trajectory = Trajectory.new()
## Predicted change of the chassis heading from now (rad, + left).
var headings: PackedFloat64Array = PackedFloat64Array()
## Error scales across and along the path (m), and confidence in [0, 1]: an empirical estimate of the chance that
## both contacts are within RiderTrajectoryPredictor.TOLERANCE of the point, under a horizon ceiling. Valid only for
## manoeuvres like the measured ones; it cannot foresee one that has not started to show in the machine's motion.
var lateral_sigma: PackedFloat64Array = PackedFloat64Array()
var confidence: PackedFloat64Array = PackedFloat64Array()
var along_sigma: PackedFloat64Array = PackedFloat64Array()
## False: constant speed was assumed (no reliable acceleration).
var acceleration_used: bool = false
## The motion the paths were built from.
var speed: float = 0.0
## Path curvature of the frame (1/m, + left), held constant.
var curvature: float = 0.0
## Angle from the chassis heading to the rear velocity (rad, + left).
var sideslip: float = 0.0
## Time actually covered (s).
var horizon: float = 0.0


func _init() -> void:
	headings.resize(Trajectory.CAPACITY)
	lateral_sigma.resize(Trajectory.CAPACITY)
	confidence.resize(Trajectory.CAPACITY)
	along_sigma.resize(Trajectory.CAPACITY)


func is_usable() -> bool:
	return validity == Validity.VALID


func clear(reason: int) -> void:
	validity = reason
	rear.clear()
	front.clear()
	speed = 0.0
	curvature = 0.0
	sideslip = 0.0
	horizon = 0.0


## Confidence of the last point not later than `time`; 0 when unusable or beyond the covered horizon.
func confidence_at(time: float) -> float:
	if not is_usable() or time < 0.0 or time > horizon + 1.0e-9:
		return 0.0
	var result: float = confidence[0]
	for i in rear.count:
		if rear.times[i] > time + 1.0e-9:
			break
		result = confidence[i]
	return result
