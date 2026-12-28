extends RefCounted
## Apparent gravity in the chassis frame at points carried by the motorcycle:
##   a_p = a0 + alpha x r + omega x (omega x r) + 2 omega x v_rel + a_rel
##   g_app = g - a_p
## a0, alpha, omega, g come from RiderDynamicState; r is the point from the chassis COM; v_rel and a_rel are the point's
## motion AS SEEN IN THE CHASSIS FRAME (zero for a fixed point). All vectors in chassis axes.
##
## Components: longitudinal = forward part (braking: positive, the rider is thrown forwards), lateral = + to the right,
## vertical = towards the chassis floor (1 g upright at rest). In a coordinated turn the bike is leaned, so lateral is
## about zero and vertical is g / cos(lean): a cornering load shows as VERTICAL load plus world-frame turn rate.
##
## Support demand: force the supports (seat, pegs, grips) must give the rider to hold this motion, sum m (a - g), and its
## moment about the chassis COM. It omits each segment's own rate of spin angular momentum.
## Coverage: support_force / support_moment are valid (support_valid) only when the points cover expected_mass completely,
## every relative acceleration is measured and the rider points are from this sample. Otherwise they are NAN.
## update_rider_points() sets expected_mass; a caller adding its own points must set it.

class Point:
	extends RefCounted
	var name: String = ""
	var mass: float = 0.0
	var r: Vector3
	var v_rel: Vector3
	var a_rel: Vector3
	## False when a moving point's relative acceleration could not be measured (a fixed point keeps true: it is zero).
	var a_rel_known: bool = true
	var apparent_gravity: Vector3

var valid: bool = false
var confidence: float = 0.0
var time: float = NAN
## At the chassis COM.
var apparent_gravity: Vector3
var magnitude: float
var direction: Vector3
var longitudinal: float
var lateral: float
var vertical: float
## d(magnitude)/dt and d(vector)/dt; rate_valid is false on the first sample.
var magnitude_rate: float
var vector_rate: Vector3
var rate_valid: bool = false
## Contributions to g_app at the rider's mass centre (they add up, together with g).
var translational: Vector3
var tangential: Vector3
var centripetal: Vector3
var coriolis: Vector3
var relative: Vector3
var support_force: Vector3
var support_moment: Vector3
var support_valid: bool = false
## Mass the point set should represent (kg); 0 = unknown, support then invalid.
var expected_mass: float = 0.0
## Mass of the points / expected_mass, 0 when unknown.
var coverage: float = 0.0
## False when some point's relative acceleration is unknown: those points omit it, `relative` is NAN, confidence halves.
var relative_complete: bool = true
var points: Array = []

var _last_time: float = NAN
var _last_g: Vector3


func add_point(name: String, mass: float, r: Vector3) -> Point:
	var p := Point.new()
	p.name = name
	p.mass = mass
	p.r = r
	points.append(p)
	return p


func point(name: String) -> Point:
	for p in points:
		if p.name == name:
			return p
	return null


static func point_acceleration(a0: Vector3, alpha: Vector3, omega: Vector3, r: Vector3,
		v_rel: Vector3 = Vector3.ZERO, a_rel: Vector3 = Vector3.ZERO) -> Vector3:
	return a0 + alpha.cross(r) + omega.cross(omega.cross(r)) + 2.0 * omega.cross(v_rel) + a_rel


## Updates from a RiderDynamicState. Invalid (all NAN) while any acceleration input is unavailable.
func estimate(s) -> bool:
	valid = s.is_valid("linear_accel") and s.is_valid("angular_accel") and s.is_valid("angular_velocity") and s.is_valid("gravity")
	if not valid:
		_clear()
		return false
	confidence = minf(s.confidence["linear_accel"], s.confidence["angular_accel"])
	time = s.time
	var w: Vector3 = s.angular_velocity
	apparent_gravity = s.gravity - s.linear_accel
	magnitude = apparent_gravity.length()
	direction = apparent_gravity / magnitude if magnitude > 1.0e-6 else Vector3.ZERO
	longitudinal = -apparent_gravity.z
	lateral = apparent_gravity.x
	vertical = -apparent_gravity.y
	var dt: float = time - _last_time
	if dt > 0.0:
		magnitude_rate = (magnitude - _last_g.length()) / dt
		vector_rate = (apparent_gravity - _last_g) / dt
		rate_valid = true
	elif dt != 0.0:
		rate_valid = false
	_last_time = time
	_last_g = apparent_gravity

	var mass: float = 0.0
	var centre: Vector3 = Vector3.ZERO
	var v: Vector3 = Vector3.ZERO
	var a: Vector3 = Vector3.ZERO
	support_force = Vector3.ZERO
	support_moment = Vector3.ZERO
	relative_complete = true
	for p in points:
		relative_complete = relative_complete and p.a_rel_known
		p.apparent_gravity = s.gravity - point_acceleration(s.linear_accel, s.angular_accel, w, p.r, p.v_rel, p.a_rel)
		mass += p.mass
		centre += p.r * p.mass
		v += p.v_rel * p.mass
		a += p.a_rel * p.mass
		var demand: Vector3 = -p.apparent_gravity * p.mass
		support_force += demand
		support_moment += p.r.cross(demand)
	if mass > 0.0:
		centre /= mass
		v /= mass
		a /= mass
	translational = -s.linear_accel
	tangential = -s.angular_accel.cross(centre)
	centripetal = -w.cross(w.cross(centre))
	coriolis = -2.0 * w.cross(v)
	relative = -a
	if not relative_complete:
		relative = Vector3(NAN, NAN, NAN)
		confidence *= 0.5
	coverage = mass / expected_mass if expected_mass > 0.0 else 0.0
	support_valid = not points.is_empty() and absf(coverage - 1.0) < 1.0e-4 and relative_complete \
		and (is_nan(_points_time) or _points_time == time)
	if not support_valid:
		support_force = Vector3(NAN, NAN, NAN)
		support_moment = Vector3(NAN, NAN, NAN)
	return true


## Fills the points from the rider's bodies: position and velocity relative to the chassis, a_rel from the difference of
## v_rel between calls. Call once per sample, before estimate().
func update_rider_points(bike, rider) -> void:
	if rider == null or rider.bodies.is_empty():
		points.clear()
		expected_mass = 0.0
		_points_time = NAN
		return
	var chassis = bike.chassis
	var inv: Quaternion = chassis.orientation.inverse()
	var w: Vector3 = chassis.angular_velocity
	var now: float = bike.world.simulation_time
	if points.size() != rider.bodies.size():
		points.clear()
		for body_name in rider.spec.BODY_NAMES:
			add_point(body_name, rider.bodies[body_name].mass, Vector3.ZERO)
		_points_time = NAN
	expected_mass = rider.total_mass()
	var dt: float = now - _points_time
	if dt == 0.0:
		return
	for p in points:
		var body = rider.bodies[p.name]
		var arm: Vector3 = body.position - chassis.position
		var v_rel: Vector3 = inv * (body.linear_velocity - chassis.linear_velocity - w.cross(arm))
		p.a_rel_known = dt > 0.0 and dt <= 0.05
		p.a_rel = (v_rel - p.v_rel) / dt if p.a_rel_known else Vector3.ZERO
		p.v_rel = v_rel
		p.r = inv * arm
	_points_time = now


var _points_time: float = NAN


func _clear() -> void:
	var nan := Vector3(NAN, NAN, NAN)
	confidence = 0.0
	support_valid = false
	coverage = 0.0
	apparent_gravity = nan
	direction = nan
	magnitude = NAN
	longitudinal = NAN
	lateral = NAN
	vertical = NAN
	magnitude_rate = NAN
	vector_rate = nan
	rate_valid = false
	support_force = nan
	support_moment = nan
	translational = nan
	tangential = nan
	centripetal = nan
	coriolis = nan
	relative = nan
	for p in points:
		p.apparent_gravity = nan
	_last_time = NAN
