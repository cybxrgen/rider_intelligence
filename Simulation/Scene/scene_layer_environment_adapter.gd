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

# Segment queries: the solids of the current sweep (or of one query), with their faces in world space.
var _solids: Array = []
var _sweeping: bool = false
var _sweep_bad: bool = false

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


## Vertices of a box or ramp as indices into its corner list, one polygon per face.
const BOX_FACES: Array = [[0, 1, 3, 2], [4, 6, 7, 5], [0, 4, 5, 1], [2, 3, 7, 6], [0, 2, 6, 4], [1, 5, 7, 3]]
## Ramp corners: 0, 1 toe (+Z, bottom), 2, 3 back bottom, 4, 5 back top; even = -X, odd = +X.
const RAMP_FACES: Array = [[0, 1, 3, 2], [2, 3, 5, 4], [0, 4, 5, 1], [0, 2, 4], [1, 5, 3]]


func begin_sweep(low: Vector3, high: Vector3) -> void:
	_collect(low, high)
	_sweeping = true


func end_sweep() -> void:
	_sweeping = false
	_solids.clear()


## The solids whose bounding circle meets the plan-view box.
func _collect(low: Vector3, high: Vector3) -> void:
	_solids.clear()
	_sweep_bad = false
	if layer == null:
		return
	for o in layer.objects:
		if o.body == null:
			continue
		var position: Vector3 = o.body.position
		var orientation: Quaternion = o.body.orientation
		if not (position.is_finite() and orientation.is_finite() and o.size.is_finite() and o.size.x > 0.0 and o.size.y > 0.0 and o.size.z > 0.0):
			_sweep_bad = true
			continue
		var radius: float = Shape.bounding_radius(o.kind, o.size)
		if position.x + radius < low.x or position.x - radius > high.x or position.z + radius < low.z or position.z - radius > high.z:
			continue
		var solid: Dictionary = {"position": position, "radius": radius, "id": o.body.get_instance_id(), "surface": SurfaceSample.Surface.NONE,
			"dynamic": o.is_dynamic(), "moving": o.is_dynamic() and _moving(o.body), "faces": []}
		if o.kind == Shape.Kind.BOX or o.kind == Shape.Kind.RAMP:
			var box: bool = o.kind == Shape.Kind.BOX
			solid.surface = SurfaceSample.Surface.BOX if box else SurfaceSample.Surface.RAMP
			var h: Vector3 = o.size * 0.5
			var corners: Array = []
			if box:
				for i in 8:
					corners.append(Vector3(h.x if i & 1 else -h.x, h.y if i & 2 else -h.y, h.z if i & 4 else -h.z))
			else:
				for c in [Vector2(-h.y, h.z), Vector2(-h.y, -h.z), Vector2(h.y, -h.z)]:
					corners.append(Vector3(-h.x, c.x, c.y))
					corners.append(Vector3(h.x, c.x, c.y))
			for i in corners.size():
				corners[i] = position + orientation * corners[i]
			for face in (BOX_FACES if box else RAMP_FACES):
				var polygon: PackedVector3Array = PackedVector3Array()
				for i in face:
					polygon.append(corners[i])
				solid.faces.append(polygon)
		_solids.append(solid)


func query_segment(from: Vector3, to: Vector3, half_width: float, y_min: float, y_max: float, time: float, out: SegmentResult) -> void:
	out.reset()
	var chord: Vector3 = Vector3(to.x - from.x, 0.0, to.z - from.z)
	var length: float = chord.length()
	if not (from.is_finite() and to.is_finite() and is_finite(half_width) and half_width >= 0.0 and is_finite(y_min) and is_finite(y_max)
			and y_max >= y_min and is_finite(time) and time >= 0.0 and length > 1.0e-6):
		out.status = SurfaceSample.Status.INVALID_QUERY
		return
	if not _sweeping:
		var margin: Vector3 = Vector3(half_width, 0.0, half_width)
		_collect(from.min(to) - margin, from.max(to) + margin)
	out.status = SurfaceSample.Status.VALID if assembly != null and assembly.ground != null else SurfaceSample.Status.NO_SURFACE
	if _sweep_bad:
		out.status = SurfaceSample.Status.INVALID_GEOMETRY
	out.moving_geometry = has_moving_geometry()
	var forward: Vector3 = chord / length
	var right: Vector3 = forward.cross(Vector3.UP)
	for solid in _solids:
		var rel: Vector3 = solid.position - from
		var s: float = rel.dot(forward)
		var l: float = rel.dot(right)
		var radius: float = solid.radius
		if s + radius < 0.0 or s - radius > length or absf(l) - radius > half_width:
			continue
		if solid.faces.is_empty():
			# Ball or cone: only its bounding sphere is known.
			if solid.position.y - radius > y_max or solid.position.y + radius < y_min:
				continue
			var lost = out.add()
			if lost != null:
				_fill(lost, solid, SurfaceSample.Status.UNSUPPORTED, maxf(s - radius, 0.0), minf(s + radius, length),
						solid.position.y + radius, solid.position.y + radius, solid.position.y - radius,
						clampf(l - radius, -half_width, half_width), clampf(l + radius, -half_width, half_width))
			continue
		# Clip every face to the corridor. The corridor is unbounded in y, so these polygons hold all extreme points.
		var s_low: float = INF
		var s_high: float = -INF
		var bottom: float = INF
		var top: float = -INF
		var l_low: float = INF
		var l_high: float = -INF
		var points: PackedVector3Array = PackedVector3Array()
		for face in solid.faces:
			var polygon: PackedVector3Array = PackedVector3Array()
			for vertex in face:
				var d: Vector3 = vertex - from
				polygon.append(Vector3(d.dot(forward), vertex.y, d.dot(right)))
			polygon = _clip_polygon(polygon, 0, -1.0, 0.0)
			polygon = _clip_polygon(polygon, 0, 1.0, length)
			polygon = _clip_polygon(polygon, 2, -1.0, half_width)
			polygon = _clip_polygon(polygon, 2, 1.0, half_width)
			points.append_array(polygon)
		for p in points:
			s_low = minf(s_low, p.x)
			s_high = maxf(s_high, p.x)
			bottom = minf(bottom, p.y)
			top = maxf(top, p.y)
			l_low = minf(l_low, p.z)
			l_high = maxf(l_high, p.z)
		if points.is_empty() or bottom > y_max or top < y_min:
			continue
		var entry: float = -INF
		for p in points:
			if p.x <= s_low + 1.0e-4:
				entry = maxf(entry, p.y)
		var interval = out.add()
		if interval != null:
			var certain: bool = not solid.dynamic or (not solid.moving and time <= 0.0)
			_fill(interval, solid, SurfaceSample.Status.VALID if certain else SurfaceSample.Status.UNCERTAIN, s_low, s_high, entry, top, bottom, l_low, l_high)
	if not _sweeping:
		_solids.clear()


func _fill(interval, solid: Dictionary, status: int, s_enter: float, s_exit: float, entry: float, top: float, bottom: float,
		lateral_min: float, lateral_max: float) -> void:
	interval.source_id = solid.id
	interval.surface = solid.surface
	interval.motion = SurfaceSample.Motion.DYNAMIC if solid.dynamic else SurfaceSample.Motion.STATIC
	interval.status = status
	interval.confidence = 0.0 if status == SurfaceSample.Status.UNSUPPORTED else (1.0 if not solid.dynamic else (0.2 if solid.moving else 0.5))
	interval.s_enter = s_enter
	interval.s_exit = s_exit
	interval.entry_height = entry
	interval.top = top
	interval.bottom = bottom
	interval.lateral_min = lateral_min
	interval.lateral_max = lateral_max


## Sutherland-Hodgman against sign * p[axis] <= limit.
static func _clip_polygon(polygon: PackedVector3Array, axis: int, sign_: float, limit: float) -> PackedVector3Array:
	var out: PackedVector3Array = PackedVector3Array()
	var n: int = polygon.size()
	for i in n:
		var a: Vector3 = polygon[i]
		var b: Vector3 = polygon[(i + 1) % n]
		var da: float = sign_ * a[axis] - limit
		var db: float = sign_ * b[axis] - limit
		if da <= 0.0:
			out.append(a)
		if (da < 0.0 and db > 0.0) or (da > 0.0 and db < 0.0):
			out.append(a.lerp(b, da / (da - db)))
	return out
