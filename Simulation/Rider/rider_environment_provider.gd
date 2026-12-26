extends RefCounted
## Interface between rider intelligence and whatever knows the environment. No scene-tree types. Subclasses override query().
## The base class knows nothing and says so: UNSUPPORTED, never a flat surface.
##
## query(at, time, out): the surface in the vertical column through the world point `at`, `time` seconds after the present state.
## Solids whose lowest point in the column is more than the provider's overhead clearance above `at` are overhead, not surface.

const SurfaceSample = preload("res://Simulation/Rider/rider_surface_sample.gd")
const SegmentResult = preload("res://Simulation/Rider/rider_segment_result.gd")


func query(_at: Vector3, _time: float, out: SurfaceSample) -> void:
	out.reset()


## True when some geometry is moving now, so it may appear in columns that are clear at present.
func has_moving_geometry() -> bool:
	return false


## Every solid whose footprint overlaps the rectangle from `from` to `to` (plan view), `half_width` to each side, and whose
## height range meets [y_min, y_max]. `time` as in query(). Exact intersection, not point sampling.
## The base class knows nothing: UNSUPPORTED.
func query_segment(_from: Vector3, _to: Vector3, _half_width: float, _y_min: float, _y_max: float, _time: float,
		out: SegmentResult) -> void:
	out.reset()


## Optional: a caller about to make many segment queries inside the plan-view box [low, high] lets the provider cull once.
## Geometry must not change until end_sweep().
func begin_sweep(_low: Vector3, _high: Vector3) -> void:
	pass


func end_sweep() -> void:
	pass
