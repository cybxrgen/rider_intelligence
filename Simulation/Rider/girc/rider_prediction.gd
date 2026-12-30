extends RefCounted
## Output of MotorcycleMotionPredictor: the forecast at the fixed HORIZONS. Holds copies only, refilled in place.
## Frames and signs as RiderDynamicState. heading is the change from now (+ left). Unavailable = NAN, confidence 0.
## Confidence is a HEURISTIC, uncalibrated score for ranking and gating, never a probability.

const HORIZONS: Array = [0.1, 0.25, 0.5, 1.0, 1.5, 2.0]
## vertical_load = -apparent_gravity.y (m/s^2, chassis frame, + into the seat) with its OWN confidence, because the vector
## is invalid as a whole. Which forecasts may be consumed, and at which horizons, is in rider_prediction_policy.gd.
const SCALARS: Array = ["vertical_load", "speed", "long_accel", "heading", "yaw_rate", "roll", "roll_rate", "pitch", "steering"]
const VECTORS: Array = ["position", "apparent_gravity", "gravity_part", "inertial_part", "residual_part"]
const SIGNALS: Array = SCALARS + VECTORS

## Environment event copied from the encounter estimator.
class Event:
	extends RefCounted
	var id: int
	var time_to_contact: float
	var speed_at_contact: float
	var height: float
	var length: float
	var confidence: float
	var observations: int
	## Accepted by the estimator, fresh, and seen at least three times. Anything else must not be acted on.
	var usable: bool
	var accepted: bool
	var known: bool
	var age: float
	var estimator_confidence: float
	var source_ids: Array = []
	var reasons: PackedStringArray = PackedStringArray()
	## One Vector2(entry, exit) per wheel still to clear the obstacle, seconds from `time`; exit is INF when unknown.
	var intervals: Array = []

var time: float = NAN
## One confidence covers a whole vector. apparent_gravity has 0 because its lateral axis has no validated forecast.
const LATERAL_LOAD_VALIDATED: bool = false
## RiderTrajectoryPrediction.Validity of the base path.
var validity: int = 0
## 0 = the recent forecasts matched; grows with the error of the 0.25 s forecast (1 = one scale unit).
var divergence: float = 0.0
var values: Dictionary = {}
var confidence: Dictionary = {}
var events: Array = []
## Environment horizon at `time`: "CLEAR" (evaluated, nothing found up to clear_time), "ENCOUNTERS", or "UNKNOWN"
## (not evaluated, incomplete, unsupported or stale). An empty event list alone never means clear.
var environment_status: String = "UNKNOWN"
## True when an environment source feeds this forecast; false means no statement about the path at all.
var environment_attached: bool = false
var environment_age: float = NAN
var clear_time: float = 0.0


func _init() -> void:
	for name in SIGNALS:
		var list: Array = []
		list.resize(HORIZONS.size())
		values[name] = list
		var score := PackedFloat64Array()
		score.resize(HORIZONS.size())
		confidence[name] = score
	clear()


func clear() -> void:
	events.clear()
	environment_status = "UNKNOWN"
	environment_attached = false
	environment_age = NAN
	clear_time = 0.0
	for k in HORIZONS.size():
		for name in SIGNALS:
			put(name, k, NAN if name in SCALARS else Vector3(NAN, NAN, NAN), 0.0)


func put(name: String, k: int, value, score: float) -> void:
	var ok: bool = value.is_finite() if value is Vector3 else is_finite(value)
	values[name][k] = value
	confidence[name][k] = score if ok else 0.0


func is_valid(name: String, k: int) -> bool:
	return confidence[name][k] > 0.0
