extends RefCounted
## Thin geometry layer, part 2: scene objects wired to the EXISTING physics. No collision response, no solver change, no new physics:
##  * every object is an ordinary SimRigidBody (RAMP: static, mass 0; BOX / BALL / CONE: dynamic) registered in the SimWorld;
##  * every pair that can touch gets ordinary generic contacts (FeatureContact = ContactConstraint with per-step geometry from SceneShape):
##      - object POINTS against the ground plane, against ramps, against other objects and against the motorcycle's four collision boxes
##        (box corners, cone apex + 12 base-rim points, a ball's single point centre - n R);
##      - the motorcycle's collision-box CORNERS against every object (ramps included);
##      - each WHEEL against every dynamic object: one rigid point contact at the tread point facing the object's nearest feature
##        (tread profile from the wheel's TireGeometry). Decision: generic ContactConstraint, TirePatchNormalSupport untouched;
##      - each WHEEL against every RAMP: the existing tyre patch (RampTirePatch, plane re-seated), so a ramp gives real tyre traction.
##    Pair friction = sqrt(mu_a * mu_b). A pair far from each other costs one distance test per slot (broad phase inside the supplier).
## Known limits (documented, not hidden): vertex-vs-face contact only (edge-edge contact between two boxes/ramp edges and a box face is not
## detected); a ramp's side wall against a wheel is handled by the collision boxes only; wheel-vs-dynamic-object contact is rigid and has no
## tyre compliance; only objects' own points (not the wheel surface) are tested against a wheel. Objects are rebuilt (reset to their placed
## pose) with every scenario rebuild (R).

const Shape = preload("res://Simulation/Scene/scene_shape.gd")
const FeatureContact = preload("res://Simulation/Scene/feature_contact.gd")
const Broadphase = preload("res://Simulation/Scene/scene_broadphase.gd")
const RampTirePatch = preload("res://Simulation/Scene/ramp_tire_patch.gd")
const SimRigidBody = preload("res://Simulation/Core/sim_rigid_body.gd")
const SimMassProperties = preload("res://Simulation/Core/sim_mass_properties.gd")
const MotorcycleCollisionBox = preload("res://Simulation/Motorcycle/motorcycle_collision_box.gd")

const DEFAULT_MU: float = 0.6
const BROAD_MARGIN: float = 0.1
const MAX_OBJECTS: int = 24
const COLORS: Array = [Color(0.75, 0.55, 0.25), Color(0.3, 0.55, 0.85), Color(0.85, 0.35, 0.3), Color(0.45, 0.7, 0.4)]


## One thing that has a surface (or a set of contact points): the ground, a motorcycle collision box, an object, or a wheel.
class Collider:
	var body = null
	var kind: int = 0
	var size: Vector3 = Vector3.ZERO
	var offset: Vector3 = Vector3.ZERO
	var rel: Quaternion = Quaternion.IDENTITY
	var mu: float = 0.6
	var radius: float = 0.0
	var points: PackedVector3Array = PackedVector3Array()
	var tire_geometry = null
	var patch = null  # a wheel's existing TirePatchNormalSupport (source of the patch parameters)

	func center() -> Vector3:
		return body.position + body.orientation * offset

	func rot() -> Quaternion:
		return body.orientation * rel


## Geometry callback of one point slot: point k of collider x against the surface of collider y.
class PointGeometry:
	var x: Collider
	var y: Collider
	var k: int = 0

	func compute() -> Dictionary:
		var xc: Vector3 = x.center()
		var yc: Vector3 = y.center()
		if y.kind != Shape.Kind.PLANE and (xc - yc).length() > x.radius + y.radius + BROAD_MARGIN:
			return {"valid": false}
		var r: Dictionary
		var p: Vector3
		if x.kind == Shape.Kind.BALL:
			r = Shape.closest_world(y.kind, y.size, yc, y.rot(), xc)
			p = xc - r.n * (x.size.x * 0.5)
		else:
			p = xc + x.rot() * x.points[k]
			r = Shape.closest_world(y.kind, y.size, yc, y.rot(), p)
		return {"valid": true, "pa": r.p, "pb": p, "n": r.n, "mu": sqrt(x.mu * y.mu)}


## Geometry callback of one wheel slot: the tread point of wheel x facing the nearest feature of collider y.
class WheelGeometry:
	var x: Collider
	var y: Collider

	func compute() -> Dictionary:
		var hub: Vector3 = x.body.position
		var yc: Vector3 = y.center()
		if (hub - yc).length() > x.radius + y.radius + BROAD_MARGIN:
			return {"valid": false}
		var r: Dictionary = Shape.closest_world(y.kind, y.size, yc, y.rot(), hub)
		var u: Vector3 = x.body.orientation * Vector3.RIGHT
		var v: Vector3 = r.p - hub
		var s: float = clampf(v.dot(u), -0.5 * x.tire_geometry.width, 0.5 * x.tire_geometry.width)
		var perp: Vector3 = v - u * v.dot(u)
		if perp.length() < 1.0e-9:
			perp = -r.n - u * (-r.n).dot(u)
		var tread: float = x.tire_geometry.profile_radius(x.radius, s)
		if is_nan(tread) or perp.length() < 1.0e-9:
			return {"valid": false}
		return {"valid": true, "pa": r.p, "pb": hub + u * s + perp.normalized() * tread, "n": r.n, "mu": sqrt(x.mu * y.mu)}


## The slots of one (x, y) pair of solids, enabled together by the broad phase.
class PairRecord:
	var x: Collider
	var y: Collider
	var wheel: bool = false
	var slots: Array = []


## A placed object: the editable specification plus its live body.
class SceneObject:
	var kind: int = 0
	var size: Vector3 = Vector3.ONE
	var mass: float = 1.0
	var x: float = 0.0
	var z: float = 0.0
	var lift: float = 0.0  # extra height above the resting height (m)
	var euler_deg: Vector3 = Vector3.ZERO  # pitch (X), yaw (Y), roll (Z)
	var mu: float = 0.6
	var color: Color = Color.WHITE
	var body = null
	var proxy = null
	var collider: Collider = null

	func is_dynamic() -> bool:
		return kind != Shape.Kind.RAMP

	func label() -> String:
		return Shape.KIND_NAMES[kind]


var world = null
var assembly = null
var renderer = null
var objects: Array = []

var _ground: Collider = null
var _moto_boxes: Array = []
var _wheels: Array = []
var _counter: int = 0
var _pairs: Array = []
var _broadphase = null


static func default_object(kind: int) -> SceneObject:
	var o: SceneObject = SceneObject.new()
	o.kind = kind
	match kind:
		Shape.Kind.RAMP:
			o.size = Vector3(1.2, 0.5, 3.0)
			o.mass = 0.0
		Shape.Kind.BOX:
			o.size = Vector3(0.6, 0.6, 0.6)
			o.mass = 20.0
		Shape.Kind.BALL:
			o.size = Vector3(0.5, 0.5, 0.5)
			o.mass = 5.0
		_:
			o.size = Vector3(0.4, 0.7, 0.4)
			o.mass = 3.0
	return o


## (Re)connects the layer to a freshly built world + assembly and re-creates every object at its placed pose.
func attach(p_world, p_assembly, p_renderer) -> void:
	world = p_world
	assembly = p_assembly
	renderer = p_renderer
	_ground = null
	_moto_boxes.clear()
	_wheels.clear()
	_pairs.clear()
	if world == null or assembly == null or assembly.ground == null:
		return
	var ground_mu: float = 0.8
	var front = assembly.front_wheel_contact
	if front != null and "surface_friction" in front and front.surface_friction > 0.0:
		ground_mu = front.surface_friction
	_broadphase = Broadphase.new()
	_broadphase.update = Callable(self, "_update_broadphase")
	world.add_force_provider(_broadphase)
	_ground = Collider.new()
	_ground.body = assembly.ground
	_ground.kind = Shape.Kind.PLANE
	_ground.mu = ground_mu
	for name in MotorcycleCollisionBox.STRUCTURAL_BODIES:
		var box = assembly.collision_boxes.get(name)
		var body = assembly.get(name)
		if box == null or body == null:
			continue
		var c: Collider = Collider.new()
		c.body = body
		c.kind = Shape.Kind.BOX
		c.size = box.size
		c.offset = box.center
		c.rel = box.orientation
		c.mu = box.friction
		c.radius = 0.5 * box.size.length()
		c.points = Shape.points_local(Shape.Kind.BOX, box.size)
		_moto_boxes.append(c)
	for contact in [assembly.front_wheel_contact, assembly.rear_wheel_contact]:
		if contact == null or not ("geometry" in contact) or contact.tire == null:
			continue
		var w: Collider = Collider.new()
		w.body = contact.body_b
		w.kind = Shape.Kind.BALL  # unused for wheels (only the tread query is used)
		w.mu = ground_mu
		w.radius = contact.wheel_radius
		w.tire_geometry = contact.geometry
		w.patch = contact
		_wheels.append(w)
	for o in objects:
		o.body = null
		o.proxy = null
		o.collider = null
	for o in objects.duplicate():
		_instantiate(o)


func add_object(kind: int, ground_x: float, ground_z: float) -> SceneObject:
	if objects.size() >= MAX_OBJECTS:
		return null
	var o: SceneObject = default_object(kind)
	o.x = ground_x
	o.z = ground_z
	o.color = COLORS[_counter % COLORS.size()]
	_counter += 1
	objects.append(o)
	if world != null:
		_instantiate(o)
	return o


func remove_object(o: SceneObject) -> void:
	_destroy(o)
	objects.erase(o)


## Applies edited specification values: the object is re-created at its placed pose (like R does for the whole scene).
func rebuild_object(o: SceneObject) -> void:
	_destroy(o)
	_instantiate(o)


func clear_objects() -> void:
	for o in objects.duplicate():
		remove_object(o)


func orientation_of(o: SceneObject) -> Quaternion:
	return Quaternion.from_euler(Vector3(deg_to_rad(o.euler_deg.x), deg_to_rad(o.euler_deg.y), deg_to_rad(o.euler_deg.z)))


## Height of the body origin that lets the lowest point of the object touch y = 0 at orientation q.
func rest_height(o: SceneObject, q: Quaternion) -> float:
	if o.kind == Shape.Kind.BALL:
		return o.size.x * 0.5
	var low: float = INF
	for p in Shape.hull_points(o.kind, o.size):
		low = minf(low, (q * p).y)
	return -low


func world_position(o: SceneObject) -> Vector3:
	return Vector3(o.x, rest_height(o, orientation_of(o)) + o.lift, o.z)


func _destroy(o: SceneObject) -> void:
	if o.body != null and world != null:
		world.remove_body(o.body)  # also removes every constraint that references it (SimWorld.remove_body)
	if o.collider != null:
		for i in range(_pairs.size() - 1, -1, -1):
			if _pairs[i].x == o.collider or _pairs[i].y == o.collider:
				_pairs.remove_at(i)
	if o.proxy != null:
		if renderer != null:
			renderer.proxies.erase(o.proxy)
		o.proxy.queue_free()
	o.body = null
	o.proxy = null
	o.collider = null


func _instantiate(o: SceneObject) -> void:
	if world == null or _ground == null:
		return
	var q: Quaternion = orientation_of(o)
	var mass_props: SimMassProperties = Shape.mass_properties(o.kind, o.size, o.mass) if o.is_dynamic() else SimMassProperties.new(0.0)
	var body: SimRigidBody = SimRigidBody.new(mass_props, world_position(o), q)
	body.body_name = "scene_%s_%d" % [o.label().to_lower(), _counter]
	if world.add_body(body) == null:
		push_error("SceneLayer: the world refused the %s (check mass and size)." % o.label())
		objects.erase(o)
		return
	o.body = body
	var c: Collider = Collider.new()
	c.body = body
	c.kind = o.kind
	c.size = o.size
	c.mu = o.mu
	c.radius = Shape.bounding_radius(o.kind, o.size)
	c.points = Shape.points_local(o.kind, o.size)
	o.collider = c
	renderer.add_mesh(body, Shape.build_mesh(o.kind, o.size), o.color)
	o.proxy = renderer.proxies.back()
	_wire(o)


func _wire(o: SceneObject) -> void:
	var c: Collider = o.collider
	if not o.is_dynamic():
		for mb in _moto_boxes:
			_point_pair(mb, c)
		for other in objects:
			if other != o and other.collider != null and other.is_dynamic():
				_point_pair(other.collider, c)
		for w in _wheels:
			_ramp_patch(w, o)
		return
	_point_pair(c, _ground)
	for mb in _moto_boxes:
		_point_pair(c, mb)
		_point_pair(mb, c)
	for w in _wheels:
		_wheel_pair(w, c)
	for other in objects:
		if other == o or other.collider == null:
			continue
		_point_pair(c, other.collider)
		if other.is_dynamic() and not (o.kind == Shape.Kind.BALL and other.kind == Shape.Kind.BALL):
			_point_pair(other.collider, c)


## Slots for every point of x against the surface of y (A = y, B = x). Skipped when no valid pair exists (same body, both static).
func _point_pair(x: Collider, y: Collider) -> void:
	if x.body == y.body or x.body.is_static():
		return
	var rec: PairRecord = PairRecord.new()
	rec.x = x
	rec.y = y
	_pairs.append(rec)
	var count: int = 1 if x.kind == Shape.Kind.BALL else x.points.size()
	for k in count:
		var geo: PointGeometry = PointGeometry.new()
		geo.x = x
		geo.y = y
		geo.k = k
		rec.slots.append(_add_slot(y.body, x.body, geo))


func _wheel_pair(w: Collider, y: Collider) -> void:
	var geo: WheelGeometry = WheelGeometry.new()
	geo.x = w
	geo.y = y
	var rec: PairRecord = PairRecord.new()
	rec.x = w
	rec.y = y
	rec.wheel = true
	_pairs.append(rec)
	rec.slots.append(_add_slot(y.body, w.body, geo))


func _add_slot(body_a, body_b, geometry):
	var slot = FeatureContact.new(body_a, body_b, Callable(geometry, "compute"))
	slot.owner_ref = geometry
	if world.add_constraint(slot) == null:
		push_error("SceneLayer: the world refused a contact slot.")
		return null
	return slot


## The wheel's existing tyre patch parameters against a static ramp, as a RampTirePatch.
func _ramp_patch(w: Collider, o: SceneObject) -> void:
	var base = w.patch
	var patch = RampTirePatch.new(o.body, w.body, base.geometry, base.wheel_radius, o.body.position, Vector3.UP, base.stiffness_density,
			base.damping_density, base.max_compression, base.lateral_count, base.circumferential_count)
	patch.tire = base.tire.duplicate_spec()
	patch.surface_friction = o.mu
	patch.ramp_size = o.size
	var errors: PackedStringArray = patch.validate()
	if not errors.is_empty():
		push_error("SceneLayer: ramp tyre patch rejected: %s" % "; ".join(errors))
		return
	patch.plane_normal = patch.plane_normal.normalized()
	if world.add_constraint(patch) != null:
		var rec: PairRecord = PairRecord.new()
		rec.x = w
		rec.y = o.collider
		rec.wheel = true
		rec.slots.append(patch)
		_pairs.append(rec)


## Broad phase, once per fixed step (start-of-step state): a pair whose bounding spheres (grown by the distance the two can close this step)
## cannot touch is disabled, so the solver skips its slots. A disabled slot first drops its warm start / tyre state.
func _update_broadphase(dt: float) -> void:
	for rec in _pairs:
		var x: Collider = rec.x
		var y: Collider = rec.y
		var xc: Vector3 = x.body.position if rec.wheel else x.center()
		var margin: float = BROAD_MARGIN + dt * 2.0 * (x.body.linear_velocity.length() + y.body.linear_velocity.length()
				+ x.radius * x.body.angular_velocity.length() + y.radius * y.body.angular_velocity.length())
		var near: bool
		if y.kind == Shape.Kind.PLANE:
			near = xc.y - x.radius <= margin
		else:
			near = (xc - y.center()).length() <= x.radius + y.radius + margin
		for slot in rec.slots:
			if slot.enabled and not near:
				slot.enabled = false
				slot.reset_warm_start()
				if slot is FeatureContact:
					slot.contact_active = false
				else:
					slot._clear_state()
			elif near:
				slot.enabled = true


## Nearest object whose bounding sphere the ray (origin, unit direction) hits, or null.
func pick(origin: Vector3, dir: Vector3) -> SceneObject:
	var best: SceneObject = null
	var best_t: float = INF
	for o in objects:
		if o.body == null:
			continue
		var centre: Vector3 = o.body.position
		var oc: Vector3 = centre - origin
		var t: float = oc.dot(dir)
		var radius: float = o.collider.radius
		var miss2: float = oc.length_squared() - t * t
		if t > 0.0 and miss2 <= radius * radius and t < best_t:
			best_t = t
			best = o
	return best


## Number of layer contacts that are currently active (diagnostic).
func active_contact_count() -> int:
	var n: int = 0
	if world == null:
		return n
	for c in world.constraints:
		if c is FeatureContact and c.contact_active:
			n += 1
	return n
