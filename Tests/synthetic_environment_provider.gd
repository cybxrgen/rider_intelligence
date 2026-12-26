extends "res://Simulation/Rider/rider_environment_provider.gd"
## Deterministic analytic environment for tests. The road runs along world -Z from z = 0; "s" = -z is the distance along it.

var has_ground: bool = true
var ground_height: float = 0.0
## Rise per metre of s of the whole ground.
var grade: float = 0.0
## [start s, length, height, half width, is_ramp]
var solids: Array = []
## [start s, end s, status]: stretches that answer with that status instead of a surface (UNCERTAIN keeps the surface).
var overrides: Array = []


func add_ramp(start: float, length: float, height: float, half_width: float = 1.0) -> void:
	solids.append([start, length, height, half_width, true])


func add_box(start: float, length: float, height: float, half_width: float = 1.0) -> void:
	solids.append([start, length, height, half_width, false])


func query(at: Vector3, _time: float, out: SurfaceSample) -> void:
	out.reset()
	var s: float = -at.z
	var status: int = SurfaceSample.Status.VALID
	for o in overrides:
		if s >= o[0] and s <= o[1]:
			status = o[2]
	if status != SurfaceSample.Status.VALID and status != SurfaceSample.Status.UNCERTAIN:
		out.status = status
		return
	var height: float = -INF
	if has_ground:
		height = ground_height + grade * s
		out.surface = SurfaceSample.Surface.GROUND if grade == 0.0 else SurfaceSample.Surface.INCLINE
		out.normal = Vector3(0.0, 1.0, grade).normalized()
		out.source_id = 0
	for i in solids.size():
		var o: Array = solids[i]
		if s < o[0] or s > o[0] + o[1] or absf(at.x) > o[3]:
			continue
		var top: float = o[2] * ((s - o[0]) / o[1] if o[4] else 1.0)
		if top > height:
			height = top
			out.surface = SurfaceSample.Surface.RAMP if o[4] else SurfaceSample.Surface.BOX
			out.normal = Vector3(0.0, o[1], o[2]).normalized() if o[4] else Vector3.UP
			out.source_id = i + 1
	if height == -INF:
		out.status = SurfaceSample.Status.NO_SURFACE
		return
	out.status = status
	out.motion = SurfaceSample.Motion.STATIC
	out.position = Vector3(at.x, height, at.z)
	out.confidence = 1.0 if status == SurfaceSample.Status.VALID else 0.5
