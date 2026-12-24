extends RefCounted
## Thin geometry layer, part 1: pure shape queries. NO physics, NO state, scene-tree independent.
##
## Every scene solid is convex and has a closed-form "closest point" query; that single query is all the contact layer needs:
##   closest_world(kind, size, pos, rot, q) -> {p, n, d}
##     p  closest point of the solid's SURFACE to the world point q (when q is inside: q projected onto the nearest face)
##     n  outward unit normal of the solid at that feature (for a vertex/edge region: the direction from p to q)
##     d  signed distance of q from the solid: > 0 outside, 0 on the surface, < 0 inside (-d = penetration depth)
## The contact layer turns (p, n, d) into the geometry of an ordinary ContactConstraint (anchors + normal from A toward B).
##
## ---- Shapes (local frame = body COM frame, +Y up) ----
##  RAMP  wedge, size = (width x, height y, length z). Low edge at +Z, high edge at -Z (rides up when driving forward, -Z). The frame origin
##        is the bounding-box centre (ramps are static, so there is no COM to honour).
##  BOX   size = full extents.
##  BALL  size.x = diameter.
##  CONE  size.x = base diameter, size.y = height, axis +Y; frame origin = centre of mass (H/4 above the base), apex at +3H/4.
##  PLANE the ground y = 0, queried directly in world coordinates (pose ignored).
## RAMP and BOX are a convex polygon in (z, y) extruded along X; CONE is a polygon in (rho, y) revolved about Y; the closest point of such a
## product is exact (polygon query + clamp / revolve), so no approximation is made by the layer.

const SimMassProperties = preload("res://Simulation/Core/sim_mass_properties.gd")

enum Kind { RAMP, BOX, BALL, CONE, PLANE }
const KIND_NAMES: Array = ["Ramp", "Box", "Ball", "Cone"]
## Rim points of the cone's base circle that act as contact points (plus the apex).
const CONE_RIM_POINTS: int = 12
const EPS: float = 1.0e-9


## Convex polygon `poly` (CCW). Result {d, n, p}: signed distance of q (>0 outside), outward 2D normal of the nearest face (inside) or the
## direction edge -> q (outside), and the closest BOUNDARY point. Edge `skip_edge` (an axis of revolution, not a surface) is never selected.
static func _poly_query(poly: PackedVector2Array, q: Vector2, skip_edge: int = -1) -> Dictionary:
	var count: int = poly.size()
	var inside: bool = true
	var best_depth: float = -INF
	var best_normal: Vector2 = Vector2.UP
	var best_dist: float = INF
	var best_point: Vector2 = q
	for i in count:
		var a: Vector2 = poly[i]
		var e: Vector2 = poly[(i + 1) % count] - a
		var length: float = e.length()
		var nrm: Vector2 = Vector2(e.y, -e.x) / length
		var sd: float = nrm.dot(q - a)
		if sd > 0.0:
			inside = false
		if i == skip_edge:
			continue
		if sd > best_depth:
			best_depth = sd
			best_normal = nrm
		var t: float = clampf((q - a).dot(e) / (length * length), 0.0, 1.0)
		var c: Vector2 = a + e * t
		var dist: float = (q - c).length()
		if dist < best_dist:
			best_dist = dist
			best_point = c
	if inside:
		return {"d": best_depth, "n": best_normal, "p": q - best_normal * best_depth}
	var v: Vector2 = q - best_point
	return {"d": best_dist, "n": v / best_dist if best_dist > EPS else best_normal, "p": best_point}


## Polygon (z, y) extruded along X to half-width `hw`.
static func _prism(poly: PackedVector2Array, hw: float, q: Vector3) -> Dictionary:
	var q2: Vector2 = Vector2(q.z, q.y)
	var pq: Dictionary = _poly_query(poly, q2)
	var dx: float = absf(q.x) - hw
	if pq.d <= 0.0 and dx <= 0.0:
		var n: Vector3
		var d: float
		if pq.d >= dx:
			n = Vector3(0.0, pq.n.y, pq.n.x)
			d = pq.d
		else:
			n = Vector3(1.0 if q.x >= 0.0 else -1.0, 0.0, 0.0)
			d = dx
		return {"p": q - n * d, "n": n, "d": d}
	var c2: Vector2 = q2 if pq.d <= 0.0 else pq.p
	var c: Vector3 = Vector3(clampf(q.x, -hw, hw), c2.y, c2.x)
	var v: Vector3 = q - c
	var dist: float = v.length()
	return {"p": c, "n": v / dist if dist > EPS else Vector3.UP, "d": dist}


static func _rect_poly(hz: float, hy: float) -> PackedVector2Array:
	return PackedVector2Array([Vector2(-hz, -hy), Vector2(hz, -hy), Vector2(hz, hy), Vector2(-hz, hy)])


static func _ramp_poly(size: Vector3) -> PackedVector2Array:
	var hy: float = size.y * 0.5
	var hz: float = size.z * 0.5
	return PackedVector2Array([Vector2(hz, -hy), Vector2(-hz, hy), Vector2(-hz, -hy)])  # toe, top of the back wall, foot of the back wall


static func cone_base_y(size: Vector3) -> float:
	return -0.25 * size.y


static func cone_apex_y(size: Vector3) -> float:
	return 0.75 * size.y


static func _cone_poly(size: Vector3) -> PackedVector2Array:
	var r: float = size.x * 0.5
	return PackedVector2Array([Vector2(0.0, cone_base_y(size)), Vector2(r, cone_base_y(size)), Vector2(0.0, cone_apex_y(size))])


## Closest-point query in the solid's local frame.
static func closest_local(kind: int, size: Vector3, q: Vector3) -> Dictionary:
	match kind:
		Kind.BOX:
			return _prism(_rect_poly(size.z * 0.5, size.y * 0.5), size.x * 0.5, q)
		Kind.RAMP:
			return _prism(_ramp_poly(size), size.x * 0.5, q)
		Kind.BALL:
			var r: float = size.x * 0.5
			var len: float = q.length()
			var n: Vector3 = q / len if len > EPS else Vector3.UP
			return {"p": n * r, "n": n, "d": len - r}
		Kind.CONE:
			var radial: Vector2 = Vector2(q.x, q.z)
			var rho: float = radial.length()
			var dir: Vector2 = radial / rho if rho > EPS else Vector2(1.0, 0.0)
			var pq: Dictionary = _poly_query(_cone_poly(size), Vector2(rho, q.y), 2)
			var surface: Vector2 = pq.p
			var n3: Vector3 = Vector3(pq.n.x * dir.x, pq.n.y, pq.n.x * dir.y)
			if pq.d <= 0.0:
				return {"p": q - n3 * pq.d, "n": n3, "d": pq.d}
			var c: Vector3 = Vector3(surface.x * dir.x, surface.y, surface.x * dir.y)
			return {"p": c, "n": n3, "d": pq.d}
		_:
			return {"p": Vector3(q.x, 0.0, q.z), "n": Vector3.UP, "d": q.y}


## Closest-point query for a solid at pose (pos, rot) and a world point q. PLANE ignores the pose.
static func closest_world(kind: int, size: Vector3, pos: Vector3, rot: Quaternion, q: Vector3) -> Dictionary:
	if kind == Kind.PLANE:
		return closest_local(kind, size, q)
	var r: Dictionary = closest_local(kind, size, rot.inverse() * (q - pos))
	return {"p": pos + rot * r.p, "n": rot * r.n, "d": r.d}


## Local contact points of a solid ("points X tested against another solid's surface"). BALL has none: its single contact point depends on
## the other solid and is derived by the contact layer (centre - n R). RAMP is always static and never the point owner.
static func points_local(kind: int, size: Vector3) -> PackedVector3Array:
	var points: PackedVector3Array = PackedVector3Array()
	match kind:
		Kind.BOX:
			for k in 8:
				points.append(Vector3(size.x * (0.5 if k & 1 else -0.5), size.y * (0.5 if k & 2 else -0.5), size.z * (0.5 if k & 4 else -0.5)))
		Kind.CONE:
			points.append(Vector3(0.0, cone_apex_y(size), 0.0))
			for k in CONE_RIM_POINTS:
				var angle: float = TAU * float(k) / float(CONE_RIM_POINTS)
				points.append(Vector3(cos(angle) * size.x * 0.5, cone_base_y(size), sin(angle) * size.x * 0.5))
	return points


## Hull vertices used to rest a solid on the ground at any orientation (like points_local, plus the ramp's six vertices; BALL none).
static func hull_points(kind: int, size: Vector3) -> PackedVector3Array:
	if kind != Kind.RAMP:
		return points_local(kind, size)
	var points: PackedVector3Array = PackedVector3Array()
	for v in _ramp_poly(size):
		points.append(Vector3(-size.x * 0.5, v.y, v.x))
		points.append(Vector3(size.x * 0.5, v.y, v.x))
	return points


## Radius of a sphere about the frame origin that contains the solid (broad phase only).
static func bounding_radius(kind: int, size: Vector3) -> float:
	match kind:
		Kind.BALL:
			return size.x * 0.5
		Kind.CONE:
			return maxf(cone_apex_y(size), sqrt(pow(size.x * 0.5, 2.0) + pow(cone_base_y(size), 2.0)))
		_:
			return 0.5 * size.length()


## Mass properties of a homogeneous solid of `mass` kg (dynamic kinds only; RAMP is static and returns mass 0).
static func mass_properties(kind: int, size: Vector3, mass: float) -> SimMassProperties:
	match kind:
		Kind.BOX:
			return SimMassProperties.new(mass, SimMassProperties.box_inertia(mass, size))
		Kind.BALL:
			return SimMassProperties.new(mass, SimMassProperties.sphere_inertia(mass, size.x * 0.5))
		Kind.CONE:
			var r: float = size.x * 0.5
			var h: float = size.y
			var i_perp: float = 3.0 / 80.0 * mass * (4.0 * r * r + h * h)
			return SimMassProperties.new(mass, SimMassProperties.diagonal_inertia(Vector3(i_perp, 0.3 * mass * r * r, i_perp)))
		_:
			return SimMassProperties.new(0.0)


## Visual mesh in the solid's local frame (presentation only). Triangles are oriented automatically: Godot's front face is clockwise seen from
## outside, so each triangle is flipped when its normal points away from an interior reference point.
static func build_mesh(kind: int, size: Vector3) -> Mesh:
	match kind:
		Kind.BOX:
			var box: BoxMesh = BoxMesh.new()
			box.size = size
			return box
		Kind.BALL:
			var sphere: SphereMesh = SphereMesh.new()
			sphere.radius = size.x * 0.5
			sphere.height = size.x
			return sphere
	var verts: Array = []
	var ref: Vector3 = Vector3.ZERO
	if kind == Kind.RAMP:
		var hw: float = size.x * 0.5
		var poly: PackedVector2Array = _ramp_poly(size)
		ref = Vector3(0.0, -size.y / 6.0, -size.z / 6.0)
		for side in [-1.0, 1.0]:
			for i in 3:
				verts.append(Vector3(side * hw, poly[i].y, poly[i].x))
		for i in 3:
			var a: Vector2 = poly[i]
			var b: Vector2 = poly[(i + 1) % 3]
			verts.append_array([Vector3(-hw, a.y, a.x), Vector3(hw, a.y, a.x), Vector3(hw, b.y, b.x), Vector3(-hw, a.y, a.x), Vector3(hw, b.y, b.x), Vector3(-hw, b.y, b.x)])
	else:
		var r: float = size.x * 0.5
		var y0: float = cone_base_y(size)
		var apex: Vector3 = Vector3(0.0, cone_apex_y(size), 0.0)
		for k in 32:
			var a0: float = TAU * float(k) / 32.0
			var a1: float = TAU * float(k + 1) / 32.0
			var p0: Vector3 = Vector3(cos(a0) * r, y0, sin(a0) * r)
			var p1: Vector3 = Vector3(cos(a1) * r, y0, sin(a1) * r)
			verts.append_array([apex, p1, p0, Vector3(0.0, y0, 0.0), p0, p1])
	var st: SurfaceTool = SurfaceTool.new()
	st.begin(Mesh.PRIMITIVE_TRIANGLES)
	for t in range(0, verts.size(), 3):
		var a3: Vector3 = verts[t]
		var b3: Vector3 = verts[t + 1]
		var c3: Vector3 = verts[t + 2]
		if (b3 - a3).cross(c3 - a3).dot((a3 + b3 + c3) / 3.0 - ref) > 0.0:
			var swap: Vector3 = b3
			b3 = c3
			c3 = swap
		st.add_vertex(a3)
		st.add_vertex(b3)
		st.add_vertex(c3)
	st.generate_normals()
	return st.commit()
