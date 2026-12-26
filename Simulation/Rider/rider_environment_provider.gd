extends RefCounted
## Interface between rider intelligence and whatever knows the environment. No scene-tree types. Subclasses override query().
## The base class knows nothing and says so: UNSUPPORTED, never a flat surface.
##
## query(at, time, out): the surface in the vertical column through the world point `at`, `time` seconds after the present state.
## Solids whose lowest point in the column is more than the provider's overhead clearance above `at` are overhead, not surface.

const SurfaceSample = preload("res://Simulation/Rider/rider_surface_sample.gd")


func query(_at: Vector3, _time: float, out: SurfaceSample) -> void:
	out.reset()


## True when some geometry is moving now, so it may appear in columns that are clear at present.
func has_moving_geometry() -> bool:
	return false
