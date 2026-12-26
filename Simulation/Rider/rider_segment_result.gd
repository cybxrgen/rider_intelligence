extends RefCounted
## Answer to RiderEnvironmentProvider.query_segment(): every solid the plan-view corridor of one segment passes through.
## Caller-owned, preallocated and reused. World coordinates; s is the horizontal distance from the segment start.

const SurfaceSample = preload("res://Simulation/Rider/rider_surface_sample.gd")
const CAPACITY: int = 32


class Interval:
	var source_id: int = -1
	var surface: int = SurfaceSample.Surface.NONE
	var motion: int = SurfaceSample.Motion.NONE
	## VALID, UNCERTAIN (movable geometry at a later time) or UNSUPPORTED (bounds only, shape not described).
	var status: int = SurfaceSample.Status.UNSUPPORTED
	var confidence: float = 0.0
	var s_enter: float = 0.0
	var s_exit: float = 0.0
	## World height of the solid's surface at the entry edge, and its highest and lowest points inside the corridor.
	var entry_height: float = 0.0
	var top: float = 0.0
	var bottom: float = 0.0
	## Lateral extent inside the corridor (m from the centreline, + right of travel).
	var lateral_min: float = 0.0
	var lateral_max: float = 0.0


## Of the query as a whole. VALID: every solid was considered. NO_SURFACE: no ground is known under the corridor.
## UNSUPPORTED, INVALID_QUERY, INVALID_GEOMETRY: absence of an interval means nothing.
var status: int = SurfaceSample.Status.UNSUPPORTED
var ground_height: float = 0.0
## Movable geometry is moving somewhere: it may enter a corridor that is clear now.
var moving_geometry: bool = false
## More than CAPACITY solids: the list is incomplete.
var overflow: bool = false
var intervals: Array = []
var count: int = 0


func _init() -> void:
	for i in CAPACITY:
		intervals.append(Interval.new())


func reset() -> void:
	status = SurfaceSample.Status.UNSUPPORTED
	ground_height = 0.0
	moving_geometry = false
	overflow = false
	count = 0


## The next free record, or null (and overflow) when full.
func add() -> Interval:
	if count >= CAPACITY:
		overflow = true
		return null
	count += 1
	return intervals[count - 1]
