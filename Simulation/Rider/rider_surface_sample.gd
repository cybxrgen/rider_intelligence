extends RefCounted
## Answer to one environment query, in WORLD coordinates. Caller-owned and reused: a provider overwrites every field via reset().

enum Status {
	VALID,           ## a surface was found and describes it now
	NO_SURFACE,      ## the provider knows there is nothing under the query
	UNSUPPORTED,     ## something is there, or may be, that the provider cannot describe
	INVALID_QUERY,   ## non-finite or out-of-order input
	INVALID_GEOMETRY,## the environment data is unusable
	UNCERTAIN,       ## a surface was found but is stale or may not be there at the query time
}
## Geometry that produced the surface.
enum Surface { NONE, GROUND, INCLINE, RAMP, BOX }
## NONE when no surface; DYNAMIC geometry can move.
enum Motion { NONE, STATIC, DYNAMIC }

var status: int = Status.UNSUPPORTED
var surface: int = Surface.NONE
var motion: int = Motion.NONE
## Point of the surface vertically under (or over) the query, and its unit outward normal. Meaningful only if has_surface().
var position: Vector3 = Vector3.ZERO
var normal: Vector3 = Vector3.UP
## Present linear velocity of the source body (zero for static geometry).
var source_velocity: Vector3 = Vector3.ZERO
## Stable per source within one provider; -1 when there is none.
var source_id: int = -1
## 0 unknown .. 1 known static geometry. A coarse grade, not a probability.
var confidence: float = 0.0


func reset() -> void:
	status = Status.UNSUPPORTED
	surface = Surface.NONE
	motion = Motion.NONE
	position = Vector3.ZERO
	normal = Vector3.UP
	source_velocity = Vector3.ZERO
	source_id = -1
	confidence = 0.0


## True when position and normal may be read. UNCERTAIN surfaces count: check status before relying on them.
func has_surface() -> bool:
	return status == Status.VALID or status == Status.UNCERTAIN
