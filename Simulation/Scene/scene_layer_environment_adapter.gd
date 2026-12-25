extends "res://Simulation/Rider/rider_environment_provider.gd"
## The simulator's environment as a provider: the ground plane y = 0 and the SceneLayer's ramps and boxes, from their live bodies.
## The surface is the highest one in the vertical column through the query, found by intersecting that line with each solid
## (ramps and boxes are convex, so the line is clipped by their face planes). Balls and cones are not described: a column that
## may touch one is UNSUPPORTED. Reads only; never calls SceneLayer.pick() or a closest-point query.
## A dynamic object is where it is NOW: for time > 0 its surface is UNCERTAIN.

const Shape = preload("res://Simulation/Scene/scene_shape.gd")

const PARALLEL: float = 1.0e-9
## Speed (m/s, rad/s) above which a dynamic object counts as moving.
const MOVING_SPEED: float = 0.05
## Source id of the ground; objects get their body's instance id.
const GROUND_ID: int = 0

## A solid whose underside in the column is higher than the query point plus this is overhead (m).
var overhead_clearance: float = 1.0

## The assembly and the SceneLayer; either may be null.
var assembly = null
var layer = null

# Results of _column().
var _low: float = 0.0
var _high: float = 0.0
var _normal: Vector3 = Vector3.UP


func _init(p_assembly = null, p_layer = null) -> void:
	assembly = p_assembly
	layer = p_layer


func has_moving_geometry() -> bool:
	if layer == null:
		return false
	for o in layer.objects:
		if o.body != null and o.is_dynamic() and _moving(o.body):
			return true
	return false


func query(at: Vector3, time: float, out: SurfaceSample) -> void:
	out.reset()
	if not (at.is_finite() and is_finite(time) and time >= 0.0):
		out.status = SurfaceSample.Status.INVALID_QUERY
		return
	var height: float = -INF
	if assembly != null and assembly.ground != null:
		height = 0.0
		out.status = SurfaceSample.Status.VALID
		out.surface = SurfaceSample.Surface.GROUND
		out.motion = SurfaceSample.Motion.STATIC
		out.position = Vector3(at.x, 0.0, at.z)
		out.source_id = GROUND_ID
		out.confidence = 1.0
	else:
		out.status = SurfaceSample.Status.NO_SURFACE
	if layer == null:
		return
	var ceiling: float = at.y + overhead_clearance
	var unsupported_top: float = -INF
	for o in layer.objects:
		if o.body == null:
			continue
		var position: Vector3 = o.body.position
		var orientation: Quaternion = o.body.orientation
		# Without a usable pose or size the object could be anywhere, so no column can be trusted.
		if not (position.is_finite() and orientation.is_finite() and o.size.is_finite() and o.size.x > 0.0 and o.size.y > 0.0 and o.size.z > 0.0):
			out.reset()
			out.status = SurfaceSample.Status.INVALID_GEOMETRY
			return
		# Bounding sphere against the column: most solids are nowhere near it.
		var radius: float = Shape.bounding_radius(o.kind, o.size)
		var dx: float = at.x - position.x
		var dz: float = at.z - position.z
		if dx * dx + dz * dz > radius * radius:
			continue
		if o.kind != Shape.Kind.RAMP and o.kind != Shape.Kind.BOX:
			if position.y - radius <= ceiling:
				unsupported_top = maxf(unsupported_top, position.y + radius)
			continue
		if not _column(o.kind, o.size, position, orientation, at) or _low > ceiling or _high <= height:
			continue
		height = _high
		var dynamic: bool = o.is_dynamic()
		out.status = SurfaceSample.Status.VALID
		out.surface = SurfaceSample.Surface.RAMP if o.kind == Shape.Kind.RAMP else SurfaceSample.Surface.BOX
		out.motion = SurfaceSample.Motion.DYNAMIC if dynamic else SurfaceSample.Motion.STATIC
		out.position = Vector3(at.x, _high, at.z)
		out.normal = _normal
		out.source_velocity = o.body.linear_velocity if dynamic else Vector3.ZERO
		out.source_id = o.body.get_instance_id()
		out.confidence = 1.0
		if dynamic:
			var moving: bool = _moving(o.body)
			out.confidence = 0.2 if moving else 0.5
			if moving or time > 0.0:
				out.status = SurfaceSample.Status.UNCERTAIN
	# Something that cannot be described may stand above the surface found: do not report what is underneath as the surface.
	if unsupported_top > height:
		out.reset()
		out.status = SurfaceSample.Status.UNSUPPORTED


func _moving(body) -> bool:
	return body.linear_velocity.length() > MOVING_SPEED or body.angular_velocity.length() > MOVING_SPEED


## Clips the vertical line through `at` against the face planes of a ramp or box. Sets _low, _high (world y) and the top normal.
func _column(kind: int, size: Vector3, position: Vector3, orientation: Quaternion, at: Vector3) -> bool:
	var inverse: Quaternion = orientation.inverse()
	# Local line: origin + up * y, with y the world height.
	var origin: Vector3 = inverse * (Vector3(at.x, 0.0, at.z) - position)
	var up: Vector3 = inverse * Vector3.UP
	var half: Vector3 = size * 0.5
	_low = -INF
	_high = INF
	if not (_clip(Vector3.RIGHT, half.x, origin, up, orientation) and _clip(Vector3.LEFT, half.x, origin, up, orientation)
			and _clip(Vector3.DOWN, half.y, origin, up, orientation) and _clip(Vector3.FORWARD, half.z, origin, up, orientation)):
		return false
	if kind == Shape.Kind.BOX:
		return _clip(Vector3.UP, half.y, origin, up, orientation) and _clip(Vector3.BACK, half.z, origin, up, orientation) and _low <= _high
	# Ramp: the slope from the toe (+Z, bottom) to the top of the back wall (-Z) passes through the frame origin.
	return _clip(Vector3(0.0, size.z, size.y).normalized(), 0.0, origin, up, orientation) and _low <= _high


## Keeps the part of the line with normal . p <= offset (local). Records the normal of the face that bounds the top.
func _clip(normal: Vector3, offset: float, origin: Vector3, up: Vector3, orientation: Quaternion) -> bool:
	var rate: float = normal.dot(up)
	var room: float = offset - normal.dot(origin)
	if absf(rate) < PARALLEL:
		return room >= 0.0
	var y: float = room / rate
	if rate > 0.0:
		if y < _high:
			_high = y
			_normal = (orientation * normal).normalized()
	else:
		_low = maxf(_low, y)
	return true
