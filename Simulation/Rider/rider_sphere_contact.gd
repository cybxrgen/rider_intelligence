extends "res://Simulation/Solver/contact_constraint.gd"
## One collision sphere of a rider segment (body B) against ONE collider (body A): the static ground plane or an oriented box of a
## motorcycle body. Solved by the generic ContactConstraint (unilateral normal + isotropic Coulomb friction + split-impulse penetration
## correction); this class only SUPPLIES THE GEOMETRY of the sphere-versus-collider pair and decides whether the pair takes part, exactly
## like BoxGroundContact does for a box corner. The generic solver is unchanged.
##
## ---- Geometry (recomputed from the start-of-step poses every fixed step) ----
##  Sphere centre c = x_B + R_B s (s = local offset), radius r.
##  PLANE: n = plane normal, gap g = n.(c - p0) - r; point on A = c - n (n.(c - p0)); point on B = c - n r.
##  BOX (half extents h, centre/orientation in A's frame): l = box-frame centre; q = clamp(l, -h, h); d = l - q.
##        Outside (|d| > 0): n_box = d/|d|, g = |d| - r, point on A = q.
##        Centre inside the box: the face of least penetration depth e_i = h_i - |l_i| gives n_box = sign(l_i) e_i, g = -(e_i) - r,
##        point on A = l with component i set to sign * h_i (deterministic, no tie-breaking beyond the axis order x, y, z).
##        n (world, from A toward B) = R_A R_box n_box; point on B = c - n r.
##  Active iff not suppressed, the geometry is finite and  g <= activation_distance + approach * dt  (speculative, like the box corners).
##  An inactive pair discards its carried impulses, so re-contact starts cold. Suppression (hand on the bar while gripped) is a flag.
##
## ---- Cost ----
##  An inactive pair costs one sphere-centre transform and one clamp; only active pairs add rows to the solve.

const KIND_PLANE: int = 0
const KIND_BOX: int = 1

var kind: int = KIND_PLANE
var sphere_local: Vector3 = Vector3.ZERO
var radius: float = 0.05
var box_center: Vector3 = Vector3.ZERO
var box_orientation: Quaternion = Quaternion.IDENTITY
var box_half: Vector3 = Vector3(0.1, 0.1, 0.1)
var plane_point: Vector3 = Vector3.ZERO
var plane_normal: Vector3 = Vector3.UP
var activation_distance: float = 0.03
## Names for diagnostics ("hand_r", "steering"/"ground").
var segment_name: String = ""
var collider_name: String = ""
## Switched on by RiderGripConstraint while the hand holds the bar: the pair is then inactive (no force, no impulse carried).
var suppressed: bool = false

var contact_active: bool = false
var geometry_valid: bool = false
var last_gap: float = INF
var refresh_count: int = 0


func _init(p_a: SimRigidBody, p_b: SimRigidBody, p_kind: int, p_sphere_local: Vector3, p_radius: float, p_box_center: Vector3,
		p_box_orientation: Quaternion, p_box_half: Vector3, p_plane_point: Vector3, p_plane_normal: Vector3, p_activation_distance: float,
		p_friction: float, p_anchor_a: Vector3, p_anchor_b: Vector3, p_normal_a: Vector3) -> void:
	kind = p_kind  # all data BEFORE the generic constructor validates the contact (validate() checks it)
	sphere_local = p_sphere_local
	radius = p_radius
	box_center = p_box_center
	box_orientation = p_box_orientation
	box_half = p_box_half
	plane_point = p_plane_point
	plane_normal = p_plane_normal
	activation_distance = p_activation_distance
	super(p_a, p_b, p_anchor_a, p_anchor_b, p_normal_a, p_friction)


## Plane collider. `ground` is the static ground body. Returns null (with an error) for invalid input.
static func create_plane(ground: SimRigidBody, body: SimRigidBody, sphere_local_offset: Vector3, sphere_radius: float, p_plane_point: Vector3,
		p_plane_normal: Vector3, p_friction: float, p_activation_distance: float):
	return _create(ground, body, KIND_PLANE, sphere_local_offset, sphere_radius, Vector3.ZERO, Quaternion.IDENTITY, Vector3.ONE,
		p_plane_point, p_plane_normal, p_friction, p_activation_distance)


## Box collider: the box is given in the frame of body A (`owner`), centre / orientation / FULL size. Null (with an error) when invalid.
static func create_box(owner_body: SimRigidBody, body: SimRigidBody, sphere_local_offset: Vector3, sphere_radius: float, p_box_center: Vector3,
		p_box_orientation: Quaternion, p_box_size: Vector3, p_friction: float, p_activation_distance: float):
	return _create(owner_body, body, KIND_BOX, sphere_local_offset, sphere_radius, p_box_center, p_box_orientation, p_box_size * 0.5,
		Vector3.ZERO, Vector3.UP, p_friction, p_activation_distance)


static func _create(a: SimRigidBody, b: SimRigidBody, p_kind: int, s: Vector3, r: float, bc: Vector3, bq: Quaternion, bh: Vector3,
		pp: Vector3, pn: Vector3, mu: float, act: float):
	if a == null or b == null:
		push_error("RiderSphereContact: bodies must not be null.")
		return null
	var errors: PackedStringArray = input_errors(p_kind, s, r, bc, bq, bh, pp, pn, act)
	if not errors.is_empty():
		push_error("RiderSphereContact: %s" % "; ".join(errors))
		return null
	var g: Dictionary = geometry(p_kind, a.position, a.orientation, b.position, b.orientation, s, r, bc, bq, bh, pp, pn)
	if not g.valid:
		push_error("RiderSphereContact: %s" % g.reason)
		return null
	var contact = (load("res://Simulation/Rider/rider_sphere_contact.gd")).new(a, b, p_kind, s, r, bc, bq, bh, pp, pn.normalized(), act, mu,
		a.orientation.inverse() * (g.point_a - a.position), b.orientation.inverse() * (g.point_b - b.position), a.orientation.inverse() * g.normal)
	contact.geometry_valid = true
	return contact if contact.is_valid() else null


static func input_errors(p_kind: int, s: Vector3, r: float, bc: Vector3, bq: Quaternion, bh: Vector3, pp: Vector3, pn: Vector3, act: float) -> PackedStringArray:
	var errors: PackedStringArray = PackedStringArray()
	if p_kind != KIND_PLANE and p_kind != KIND_BOX:
		errors.append("unknown collider kind %s" % p_kind)
	if not s.is_finite():
		errors.append("sphere offset must be finite")
	if not (is_finite(r) and r > 0.0):
		errors.append("sphere radius must be finite and > 0 (got %s)" % r)
	if not (is_finite(act) and act >= 0.0):
		errors.append("activation distance must be finite and >= 0 (got %s)" % act)
	if p_kind == KIND_BOX:
		if not (bc.is_finite() and bq.is_finite() and bh.is_finite()) or absf(bq.length() - 1.0) > 1.0e-5:
			errors.append("box centre, orientation (unit) and half extents must be finite")
		elif not (bh.x > 0.0 and bh.y > 0.0 and bh.z > 0.0):
			errors.append("box half extents must be > 0 (got %s)" % bh)
	elif p_kind == KIND_PLANE:
		if not (pp.is_finite() and pn.is_finite()) or absf(pn.length() - 1.0) > 1.0e-5:
			errors.append("plane point must be finite and the normal a finite unit vector")
	return errors


## Pure geometry of the sphere against the collider for the given poses. Returns {valid, reason, gap, normal (world, A -> B), point_a, point_b}.
static func geometry(p_kind: int, a_pos: Vector3, a_q: Quaternion, b_pos: Vector3, b_q: Quaternion, s: Vector3, r: float, bc: Vector3,
		bq: Quaternion, bh: Vector3, pp: Vector3, pn: Vector3) -> Dictionary:
	var result: Dictionary = {"valid": false, "reason": "", "gap": INF, "normal": Vector3.UP, "point_a": Vector3.ZERO, "point_b": Vector3.ZERO}
	if not (a_pos.is_finite() and a_q.is_finite() and b_pos.is_finite() and b_q.is_finite()):
		result.reason = "non-finite body pose"
		return result
	var c: Vector3 = b_pos + b_q * s
	var n: Vector3
	var gap: float
	var point_a: Vector3
	if p_kind == KIND_PLANE:
		var height: float = pn.dot(c - pp)
		n = pn
		gap = height - r
		point_a = c - pn * height
	else:
		var box_q: Quaternion = bq.normalized()
		var l: Vector3 = box_q.inverse() * (a_q.inverse() * (c - a_pos) - bc)
		var q: Vector3 = Vector3(clampf(l.x, -bh.x, bh.x), clampf(l.y, -bh.y, bh.y), clampf(l.z, -bh.z, bh.z))
		var d: Vector3 = l - q
		var n_box: Vector3
		var p_box: Vector3
		var dist2: float = d.length_squared()
		if dist2 > 1.0e-12:
			var dist: float = sqrt(dist2)
			n_box = d / dist
			gap = dist - r
			p_box = q
		else:
			var ex: float = bh.x - absf(l.x)
			var ey: float = bh.y - absf(l.y)
			var ez: float = bh.z - absf(l.z)
			p_box = l
			if ex <= ey and ex <= ez:
				var sx: float = -1.0 if l.x < 0.0 else 1.0
				n_box = Vector3(sx, 0.0, 0.0)
				p_box.x = sx * bh.x
				gap = -ex - r
			elif ey <= ez:
				var sy: float = -1.0 if l.y < 0.0 else 1.0
				n_box = Vector3(0.0, sy, 0.0)
				p_box.y = sy * bh.y
				gap = -ey - r
			else:
				var sz: float = -1.0 if l.z < 0.0 else 1.0
				n_box = Vector3(0.0, 0.0, sz)
				p_box.z = sz * bh.z
				gap = -ez - r
		n = a_q * (box_q * n_box)
		point_a = a_pos + a_q * (bc + box_q * p_box)
	var point_b: Vector3 = c - n * r
	if not (n.is_finite() and point_a.is_finite() and point_b.is_finite() and is_finite(gap)):
		result.reason = "non-finite contact geometry"
		return result
	result.valid = true
	result.gap = gap
	result.normal = n
	result.point_a = point_a
	result.point_b = point_b
	return result


func validate() -> PackedStringArray:
	var errors: PackedStringArray = super.validate()
	errors.append_array(input_errors(kind, sphere_local, radius, box_center, box_orientation, box_half, plane_point, plane_normal, activation_distance))
	if kind == KIND_PLANE and body_a != null and not body_a.is_static():
		errors.append("the ground body must be static")
	if body_b != null and body_b.is_static():
		errors.append("the rider segment must be dynamic")
	return errors


func current_geometry() -> Dictionary:
	return geometry(kind, body_a.position, body_a.orientation, body_b.position, body_b.orientation, sphere_local, radius, box_center,
		box_orientation, box_half, plane_point, plane_normal)


## Signed gap (m) from the current poses; NaN when the geometry is invalid. > 0 separated, < 0 penetrating.
func signed_gap() -> float:
	var g: Dictionary = current_geometry()
	return g.gap if g.valid else NAN


## Re-seats the anchors and the normal from the current pose; returns the geometry (valid = false leaves the anchors untouched).
func refresh() -> Dictionary:
	refresh_count += 1
	var g: Dictionary = current_geometry()
	geometry_valid = g.valid
	if not g.valid:
		return g
	local_anchor_a = body_a.orientation.inverse() * (g.point_a - body_a.position)
	local_anchor_b = body_b.orientation.inverse() * (g.point_b - body_b.position)
	local_normal_a = (body_a.orientation.inverse() * g.normal).normalized()
	last_gap = g.gap
	return g


## Cheap conservative rejection: true only when the pair cannot be active this step (bounding-sphere / height test with a speed margin),
## so the full geometry is evaluated only for pairs that are close. Never rejects a pair the exact test would activate.
func _quick_reject(dt: float) -> bool:
	var c: Vector3 = body_b.position + body_b.orientation * sphere_local
	var speed: float = body_b.linear_velocity.length() + body_b.angular_velocity.length() * (sphere_local.length() + radius) \
		+ body_a.linear_velocity.length() + body_a.angular_velocity.length() * 2.0
	var margin: float = activation_distance + speed * dt + 1.0e-3
	if kind == KIND_PLANE:
		return plane_normal.dot(c - plane_point) - radius > margin
	var center: Vector3 = body_a.position + body_a.orientation * box_center
	return (c - center).length() - box_half.length() - radius > margin


func prepare(dt: float, config) -> void:
	var active: bool = not suppressed and not _quick_reject(dt)
	if active:
		var g: Dictionary = refresh()
		active = g.valid
		if active:
			var approach: float = maxf(0.0, -g.normal.dot(body_b.velocity_at_point(g.point_b) - body_a.velocity_at_point(g.point_a)))
			active = g.gap <= activation_distance + approach * dt
	if not active:
		contact_active = false
		reset_warm_start()
		for row in rows:
			row.effective_mass = 0.0
			row.split_enabled = false
		return
	contact_active = true
	super.prepare(dt, config)


func solve_iteration() -> void:
	if contact_active:
		super.solve_iteration()


func solve_split_iteration() -> void:
	if contact_active:
		super.solve_split_iteration()


func finish() -> void:
	if contact_active:
		super.finish()
