extends RefCounted
## One obstacle event as RiderEnvironmentEncounterEstimator describes it: front and rear wheel meeting the same solids.
## Times are ABSOLUTE simulation times (s), so successive observations compare directly. Data only.

enum Status { KNOWN, UNKNOWN }


class Wheel:
	var present: bool = false
	## Path distance (m, from the contact at observation) and world point of the obstacle edges under the tyre corridor.
	var entry_distance: float = 0.0
	var exit_distance: float = 0.0
	var entry_position: Vector3 = Vector3.ZERO
	var exit_position: Vector3 = Vector3.ZERO
	## Predicted times of the first and last touch of the tyre (edge times corrected by the footprint). -1: not within the path.
	var entry_time: float = -1.0
	var exit_time: float = -1.0
	var height: float = 0.0
	var length: float = 0.0
	var lateral_min: float = 0.0
	var lateral_max: float = 0.0
	## Predictor's lateral error scale at the entry (m): the path is a prediction, not a promise.
	var lateral_sigma: float = 0.0
	## The obstacle was already under the tyre: entry_time is the last one predicted before, or the observation time.
	var already_entered: bool = false
	## The obstacle reaches the end of the predicted path: height, length and exit describe only the part seen.
	var truncated: bool = false
	## Kept from an earlier observation; this wheel has passed.
	var held: bool = false


var id: int = 0
var source_ids: Array = []
var status: int = Status.UNKNOWN
var front: Wheel = Wheel.new()
var rear: Wheel = Wheel.new()
var height: float = 0.0
var length: float = 0.0
var observation_time: float = 0.0
## Consecutive observations whose first predicted entry agreed within the estimator's tolerance.
var observations: int = 1
## Prediction.Validity of the observation, and confidence (heuristic score) at the first entry. Ranking only.
var prediction_validity: int = 0
var confidence: float = 0.0
## Why it is UNKNOWN; empty when KNOWN.
var reasons: PackedStringArray = PackedStringArray()


## Time of the first wheel's entry, or -1.
func first_entry() -> float:
	if front.present and rear.present:
		return minf(front.entry_time, rear.entry_time)
	return front.entry_time if front.present else (rear.entry_time if rear.present else -1.0)


func age(now: float) -> float:
	return now - observation_time
