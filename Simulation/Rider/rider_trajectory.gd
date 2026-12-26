extends RefCounted
## A predicted path supplied by the caller: ordered world positions with distance along the path (m) and time from the present (s).
## Fixed capacity, refilled in place. This class does not predict.

const CAPACITY: int = 64

var count: int = 0
var positions: PackedVector3Array = PackedVector3Array()
var distances: PackedFloat64Array = PackedFloat64Array()
var times: PackedFloat64Array = PackedFloat64Array()


func _init() -> void:
	positions.resize(CAPACITY)
	distances.resize(CAPACITY)
	times.resize(CAPACITY)


func clear() -> void:
	count = 0


## False when full. Values are stored as given; the sampler judges them.
func add(position: Vector3, distance: float, time: float) -> bool:
	if count >= CAPACITY:
		return false
	positions[count] = position
	distances[count] = distance
	times[count] = time
	count += 1
	return true
