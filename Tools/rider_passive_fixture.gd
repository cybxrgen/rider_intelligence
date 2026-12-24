extends RefCounted
## M3 Stage 3B0 experiment fixture: a RiderBuilder rider on a mechanically supported motorcycle, plus read-only measurements.
## Harness only; no production code depends on it.
##
## Support: after the normal motorcycle and rider construction, every motorcycle constraint and force provider is removed, as are all
## motorcycle bodies except chassis, steering and ground; chassis and steering become static. They carry the rider's grips and contacts
## and move only when set_support_motion() prescribes it (kinematic: pose and velocity written together, before the step).
##
## Modes: "passive" (A, no controller), "active" (B, existing PD), "muscle" (C, only the existing elbow_r muscle actuator enabled).

const SimWorld = preload("res://Simulation/Core/sim_world.gd")
const SimMassProperties = preload("res://Simulation/Core/sim_mass_properties.gd")
const Prototype = preload("res://Simulation/Motorcycle/motorcycle_prototype.gd")
const BikeBuilder = preload("res://Simulation/Motorcycle/motorcycle_builder.gd")
const RiderBuilder = preload("res://Simulation/Rider/rider_builder.gd")
const RiderSpec = preload("res://Simulation/Rider/rider_spec.gd")
const ActuatorConfig = preload("res://Simulation/Rider/rider_actuator_config.gd")

var world
var bike
var rider
var mode: String
var _rest: Dictionary = {}  # support body -> Transform3D at build
var _pivot: Vector3 = Vector3.ZERO
var _motion: Callable = Callable()


static func create(p_mode: String = "passive", actuator_config = null):
	var f = (load("res://Tools/rider_passive_fixture.gd")).new()
	f.mode = p_mode
	f.world = SimWorld.new()
	f.bike = BikeBuilder.build(Prototype.config_with_patches(), f.world)
	var spec = RiderSpec.new()
	spec.active_control = p_mode != "passive"
	if actuator_config == null:
		actuator_config = ActuatorConfig.new()
	actuator_config.experimental_muscle_elbow_r = p_mode == "muscle"
	spec.actuator_config = actuator_config
	f.rider = RiderBuilder.build(f.bike, spec)
	if f.rider == null:
		return null
	if p_mode == "muscle":
		for joint_name in f.rider.controller.actuators:
			f.rider.controller.actuators[joint_name].enabled = joint_name == "elbow_r"
	f._support()
	return f


func _support() -> void:
	var rider_constraints: Array = rider.joints.values() + rider.grips.values() + rider.foot_grips.values() + rider.contacts
	for c in world.constraints.duplicate():
		if not rider_constraints.has(c):
			world.remove_constraint(c)
	for p in world.force_providers.duplicate():
		if p != rider.controller:
			world.remove_force_provider(p)
	var keep: Array = rider.bodies.values() + [bike.chassis, bike.steering, bike.ground]
	for b in world.bodies.duplicate():
		if not keep.has(b):
			world.remove_body(b)
	for b in [bike.chassis, bike.steering]:
		b.set_mass_properties(SimMassProperties.new(0.0))
		b.linear_velocity = Vector3.ZERO
		b.angular_velocity = Vector3.ZERO
		_rest[b] = b.get_transform()
	_pivot = Vector3(0.0, 0.0, bike.chassis.position.z)


## `motion` is a Callable(t: float) -> Transform3D: the rigid displacement of the support in the world, about the ground pivot.
func set_support_motion(motion: Callable) -> void:
	_motion = motion


func step() -> bool:
	if _motion.is_valid():
		var dt: float = world.config.fixed_timestep
		var now: Transform3D = _motion.call(world.simulation_time)
		var next: Transform3D = _motion.call(world.simulation_time + dt)
		for b in _rest:
			var rel: Transform3D = _rest[b]
			rel.origin -= _pivot
			var a: Transform3D = now * rel
			var c: Transform3D = next * rel
			var q0: Quaternion = a.basis.get_rotation_quaternion()
			var q: Quaternion = c.basis.get_rotation_quaternion() * q0.inverse()
			b.position = a.origin + _pivot
			b.orientation = q0
			b.linear_velocity = (c.origin - a.origin) / dt
			b.angular_velocity = q.get_axis() * q.get_angle() / dt if q.get_angle() > 1.0e-7 else Vector3.ZERO
	return world.step()


func impulse(body_name: String, value: Vector3) -> void:
	rider.bodies[body_name].apply_impulse(value)


# --- Measurements (read-only) ---

func kinetic() -> float:
	var e: float = 0.0
	for b in rider.bodies.values():
		e += b.kinetic_energy()
	return e


func potential() -> float:
	var e: float = 0.0
	for b in rider.bodies.values():
		e -= b.mass * world.config.gravity.dot(b.position)
	return e


func momentum() -> Array:
	var p: Vector3 = Vector3.ZERO
	var l: Vector3 = Vector3.ZERO
	for b in rider.bodies.values():
		p += b.linear_momentum()
		l += b.position.cross(b.linear_momentum()) + b.angular_momentum_about_com()
	return [p, l]


## joint name -> {angle (hinge) or swing/twist (ball), rate, anchor, axis_error, limit_violation, force, limit_torque}
func joint_report() -> Dictionary:
	var dt: float = world.config.fixed_timestep
	var out: Dictionary = {}
	for n in rider.joints:
		var j = rider.joints[n]
		var r: Dictionary = {"anchor": j.linear_error().length(), "rate": (j.body_b.angular_velocity - j.body_a.angular_velocity).length(),
			"force": Vector3(j.rows[0].accumulated_impulse, j.rows[1].accumulated_impulse, j.rows[2].accumulated_impulse).length() / dt}
		if "cone_half_angle" in j:
			r.angle = j.swing_angle()
			r.twist = j.twist_angle()
			r.axis_error = 0.0
			r.violation = maxf(maxf(r.angle - j.cone_half_angle, absf(r.twist) - j.twist_half_angle), 0.0)
			r.limit_torque = (absf(j.rows[3].accumulated_impulse) + absf(j.rows[4].accumulated_impulse) + absf(j.rows[5].accumulated_impulse)) / dt
		else:
			r.angle = j.angle()
			r.twist = 0.0
			r.axis_error = j.world_axis_a().angle_to(j.body_b.orientation * j.local_axis_b)
			r.violation = maxf(maxf(j.lower_limit - r.angle, r.angle - j.upper_limit), 0.0)
			r.limit_torque = (absf(j.rows[6].accumulated_impulse) + absf(j.rows[7].accumulated_impulse)) / dt
		out[n] = r
	return out


func grip_forces() -> Dictionary:
	var out: Dictionary = {}
	for side in ["right", "left"]:
		out["hand_" + side] = rider.grips[side].last_force if rider.grips[side].gripped else 0.0
		out["foot_" + side] = rider.foot_grips[side].last_force if rider.foot_grips[side].gripped else 0.0
	return out


## collider name -> [active count, summed normal force N, summed friction force N]; also "penetration" (m).
func contact_report() -> Dictionary:
	var dt: float = world.config.fixed_timestep
	var out: Dictionary = {"penetration": 0.0}
	for c in rider.contacts:
		if c.suppressed or not c.contact_active:
			continue
		var row: Array = out.get(c.collider_name, [0, 0.0, 0.0])
		row[0] += 1
		row[1] += c.normal_impulse() / dt
		row[2] += c.friction_impulse_magnitude() / dt
		out[c.collider_name] = row
		out.penetration = maxf(out.penetration, -c.last_gap)
	return out


## Sum of actuator output magnitudes (N m) over enabled actuators; zero without a controller.
func actuator_output() -> float:
	var total: float = 0.0
	if rider.controller != null and rider.controller.enabled:
		for a in rider.controller.actuators.values():
			if a.enabled:
				total += a.output_magnitude()
	return total


## Segment positions in the support (chassis) frame.
func local_positions() -> Dictionary:
	var inv: Transform3D = bike.chassis.get_transform().affine_inverse()
	var out: Dictionary = {}
	for n in rider.bodies:
		out[n] = inv * rider.bodies[n].position
	return out


## Full dynamic state as doubles, for exact trajectory comparison.
func state_vector() -> PackedFloat64Array:
	var s: PackedFloat64Array = PackedFloat64Array()
	for n in RiderSpec.BODY_NAMES:
		var b = rider.bodies[n]
		for v in [b.position, b.linear_velocity, b.angular_velocity]:
			s.append_array(PackedFloat64Array([v.x, v.y, v.z]))
		var q: Quaternion = b.orientation
		s.append_array(PackedFloat64Array([q.x, q.y, q.z, q.w]))
	return s


static func difference(a: PackedFloat64Array, b: PackedFloat64Array) -> float:
	var worst: float = 0.0
	for i in a.size():
		worst = maxf(worst, absf(a[i] - b[i]))
	return worst
