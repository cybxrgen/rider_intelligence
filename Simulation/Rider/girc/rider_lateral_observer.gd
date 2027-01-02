extends RefCounted
## Stage 4A: READ-ONLY description of the rider's lateral state at one physics step. Writes nothing to the simulation and
## feeds no controller. Definitions, frames and validity rules: Documentation/PHYSICS_CONVENTIONS.md, "Lateral observables".
##
## Seat frame = the chassis collision box (there is no separate seat body): origin at the centre of its TOP FACE, +x right,
## +y up out of the face, +z rearwards; it moves rigidly with the chassis. The support region is that face.
## Unavailable values are NAN (never a silent zero). Construct right after RiderBuilder.build(): the built pose is the
## seated reference.

const RiderSpec = preload("res://Simulation/Rider/rider_spec.gd")
const Predictor = preload("res://Simulation/Rider/girc/motorcycle_motion_predictor.gd")

const GROUPS: Dictionary = {"pelvis": "pelvis", "torso": "trunk", "head": "trunk", "upper_arm": "arms", "forearm": "arms",
	"hand": "arms", "thigh": "legs", "shank": "legs", "foot": "legs"}
## Friction is reported as at the Coulomb limit above this fraction of mu * N (solver rounding).
const CONE_LIMIT: float = 0.999

var valid: bool = false
## Seat box in chassis axes: centre of the top face and half extents (x, z). NAN when the motorcycle has no chassis box.
var seat_origin: Vector3 = Vector3(NAN, NAN, NAN)
var half_width: float = NAN
var half_length: float = NAN
var reference_pelvis: Vector3
var reference_com: Vector3
var _reference_groups: Dictionary = {}
var _torso_right_local: Vector3
var _last_time: float = NAN
var _last_roll_rate: float = NAN
var _last_velocity: Vector3
var _last_sample: Dictionary = {}


func _init(rider = null) -> void:
	if rider == null or not rider.bodies.has("pelvis") or rider.motorcycle.config.chassis_box == null:
		return
	var chassis = rider.motorcycle.chassis
	var box = rider.motorcycle.config.chassis_box
	seat_origin = box.center + box.orientation * Vector3(0.0, box.size.y * 0.5, 0.0)
	half_width = box.size.x * 0.5
	half_length = box.size.z * 0.5
	reference_pelvis = seat_coordinates(chassis.position, chassis.orientation, seat_origin, rider.bodies.pelvis.position)
	reference_com = _com(rider, chassis)
	_reference_groups = _group_moments(rider, chassis)
	_torso_right_local = rider.bodies.torso.orientation.inverse() * (chassis.orientation * Vector3.RIGHT)
	valid = true


# ---- Pure geometry (tested on their own) --------------------------------------------------------------------------

static func seat_coordinates(chassis_position: Vector3, chassis_orientation: Quaternion, origin: Vector3, point: Vector3) -> Vector3:
	return chassis_orientation.inverse() * (point - chassis_position) - origin


## Velocity of a point relative to the moving seat, in seat axes: removes the chassis translation AND rotation.
static func seat_velocity(chassis_position: Vector3, chassis_orientation: Quaternion, chassis_velocity: Vector3,
		chassis_omega: Vector3, point: Vector3, point_velocity: Vector3) -> Vector3:
	return chassis_orientation.inverse() * (point_velocity - chassis_velocity - chassis_omega.cross(point - chassis_position))


## Roll of a body's rightward axis against the horizontal, + left (rad). No Euler angles, independent of heading and of
## rotation about that axis. NAN when the axis is nearly vertical.
static func horizon_roll(right_world: Vector3) -> float:
	var flat: float = Vector2(right_world.x, right_world.z).length()
	return atan2(right_world.y, flat) if flat > 0.1 else NAN


## Roll of a rightward axis given in chassis axes, about the chassis forward axis, + left (rad). NAN when it points along it.
static func chassis_roll(right_chassis: Vector3) -> float:
	return atan2(right_chassis.y, right_chassis.x) if Vector2(right_chassis.x, right_chassis.y).length() > 0.1 else NAN


# ---- Sample -------------------------------------------------------------------------------------------------------

## One flat record of the present step. `source` (optional) is the RiderPoseSource, for the legacy lift state.
## Repeated calls at the same simulation time return the same record.
func sample(bike, rider, source = null) -> Dictionary:
	var world = bike.world
	var now: float = world.simulation_time
	if now == _last_time:
		return _last_sample
	var dt: float = now - _last_time
	var chassis = bike.chassis
	var q: Quaternion = chassis.orientation
	var inv: Quaternion = q.inverse()
	var up: Vector3 = inv * Vector3.UP
	var forward: Vector3 = q * Vector3.FORWARD
	var consecutive: bool = dt > 0.0 and dt < 1.5 * world.config.fixed_timestep
	var rates: Vector2 = Predictor.attitude_rates(q, inv * chassis.angular_velocity)
	var flat_forward := Vector3(forward.x, 0.0, forward.z).normalized()
	var acceleration: Vector3 = (chassis.linear_velocity - _last_velocity) / dt if consecutive else Vector3(NAN, NAN, NAN)
	var r: Dictionary = {"time": now, "tick": world.step_count,
		"bike_roll": atan2(up.x, up.y), "bike_roll_rate": rates.x,
		"bike_roll_accel": (rates.x - _last_roll_rate) / dt if consecutive else NAN,
		"bike_horizon_roll": horizon_roll(q * Vector3.RIGHT),
		"speed": chassis.linear_velocity.dot(forward), "steering": bike.steering_joint.angle(),
		"steering_rate": bike.steering_joint.angle_rate(),
		"lat_accel_left": acceleration.dot(Vector3.UP.cross(flat_forward)) if consecutive else NAN,
		"accel_forward": acceleration.dot(flat_forward) if consecutive else NAN,
		"app_gravity_right": (inv * (world.config.gravity - acceleration)).x if consecutive else NAN,
		"front_lever": bike.controls.front_lever if bike.controls != null else NAN,
		"rear_lever": bike.controls.rear_lever if bike.controls != null else NAN,
		# Motorcycle settings that shape a turn.
		"max_lean_setting": bike.controls.spec.max_lean_angle if bike.controls != null else NAN,
		"lean_rate_setting": bike.controls.spec.lean_rate_limit if bike.controls != null else NAN,
		"tyre_model": "none" if bike.front_tire == null else bike.front_tire.get_script().resource_path.get_file().get_basename()}
	_last_time = now
	_last_roll_rate = rates.x
	_last_velocity = chassis.linear_velocity
	if valid and rider != null and not rider.bodies.is_empty():
		_torso(r, rider, chassis)
		_pelvis(r, rider, chassis)
		_contacts(r, rider, chassis, world)
		_mass(r, rider, chassis)
		_legacy(r, rider, source)
	_last_sample = r
	return r


func _torso(r: Dictionary, rider, chassis) -> void:
	var inv: Quaternion = chassis.orientation.inverse()
	var torso = rider.bodies.torso
	var right: Vector3 = torso.orientation * _torso_right_local
	r.torso_horizon_roll = horizon_roll(right)
	r.torso_chassis_roll = chassis_roll(inv * right)
	var omega: Vector3 = inv * torso.angular_velocity
	var relative: Vector3 = inv * (torso.angular_velocity - chassis.angular_velocity)
	r.torso_omega_x = omega.x
	r.torso_omega_y = omega.y
	r.torso_omega_z = omega.z
	r.torso_relative_roll_rate = relative.z


func _pelvis(r: Dictionary, rider, chassis) -> void:
	var pelvis = rider.bodies.pelvis
	var at: Vector3 = seat_coordinates(chassis.position, chassis.orientation, seat_origin, pelvis.position)
	var v: Vector3 = seat_velocity(chassis.position, chassis.orientation, chassis.linear_velocity, chassis.angular_velocity,
		pelvis.position, pelvis.linear_velocity)
	r.pelvis_x = at.x
	r.pelvis_y = at.y
	r.pelvis_z = at.z
	r.pelvis_dx = at.x - reference_pelvis.x
	r.pelvis_dy = at.y - reference_pelvis.y
	r.pelvis_dz = at.z - reference_pelvis.z
	r.pelvis_vx = v.x
	r.pelvis_vy = v.y
	r.pelvis_vz = v.z
	# Margins of the pelvis COM to the edges of the top face; negative = beyond that edge.
	r.margin_left = at.x + half_width
	r.margin_right = half_width - at.x
	r.margin_front = at.z + half_length
	r.margin_rear = half_length - at.z
	r.pelvis_over_seat = r.margin_left >= 0.0 and r.margin_right >= 0.0 and r.margin_front >= 0.0 and r.margin_rear >= 0.0


## Per pelvis sphere and per body group, from the contact system. A pair can be "active" (within the solver's activation
## distance) and carry no load; only a normal impulse is support.
func _contacts(r: Dictionary, rider, chassis, world) -> void:
	var solved: bool = world.step_count > 0
	var dt: float = world.config.fixed_timestep
	var inv: Quaternion = chassis.orientation.inverse()
	var seat_n := 0.0
	var seat_friction := Vector3.ZERO
	var seat_force := Vector3.ZERO
	var limit := 0.0
	var slip := 0.0
	var active := 0
	var loaded := 0
	var over := 0
	var other := 0.0
	var peg := {"r": 0.0, "l": 0.0}
	var ground := 0.0
	var index: Dictionary = {}
	for contact in rider.contacts:
		var on_seat: bool = contact.collider_name == "chassis"
		if on_seat and contact.segment_name == "pelvis":
			var sphere: String = "right" if contact.sphere_local.x > 0.0 else "left"
			index[sphere] = true
			var centre: Vector3 = seat_coordinates(chassis.position, chassis.orientation, seat_origin,
				contact.body_b.position + contact.body_b.orientation * contact.sphere_local)
			r["sphere_%s_x" % sphere] = centre.x
			r["sphere_%s_gap" % sphere] = contact.signed_gap()
			var inside: bool = absf(centre.x) <= half_width and absf(centre.z) <= half_length
			r["sphere_%s_over_face" % sphere] = inside
			over += 1 if inside else 0
			var on: bool = solved and contact.contact_active
			var n: float = contact.normal_impulse() / dt if on else 0.0
			r["sphere_%s_normal_n" % sphere] = n if solved else NAN
			if on:
				active += 1
				var friction: Vector3 = contact.friction_impulse_world() / dt
				var normal: Vector3 = contact.world_normal()
				var sliding: Vector3 = inv * contact.tangential_velocity()
				if n > 0.0:
					loaded += 1
					seat_n += n
					seat_friction += inv * friction
					seat_force += inv * (normal * n + friction)
					limit += contact.friction * n
					slip += sliding.x * n
		elif contact.contact_active and solved and not contact.suppressed:
			var load_n: float = contact.normal_impulse() / dt
			if on_seat:
				other += load_n
			elif contact.collider_name == "ground":
				ground += load_n
			elif contact.collider_name.begins_with("peg"):
				peg["l" if contact.segment_name.ends_with("_l") else "r"] += load_n
	r.seat_spheres_over_face = over
	r.seat_pairs_active = active if solved else NAN
	r.seat_normal_n = seat_n if solved else NAN
	r.seat_friction_x_n = seat_friction.x if solved else NAN
	r.seat_friction_z_n = seat_friction.z if solved else NAN
	r.seat_force_x_n = seat_force.x if solved else NAN
	r.seat_force_y_n = seat_force.y if solved else NAN
	r.seat_friction_use = Vector2(seat_friction.x, seat_friction.z).length() / limit if limit > 0.0 else NAN
	r.seat_slip_vx = slip / seat_n if seat_n > 0.0 else NAN
	r.other_body_on_seat_n = other if solved else NAN
	r.ground_load_n = ground if solved else NAN
	for side in [["right", "r"], ["left", "l"]]:
		var foot = rider.foot_grips[side[0]]
		var hand = rider.grips[side[0]]
		r["foot_%s_attached" % side[0]] = foot.gripped
		r["foot_%s_force_n" % side[0]] = (foot.last_force if foot.gripped else 0.0) if solved else NAN
		r["peg_%s_contact_n" % side[0]] = peg[side[1]] if solved else NAN
		r["hand_%s_attached" % side[0]] = hand.gripped
		r["hand_%s_force_n" % side[0]] = (hand.last_force if hand.gripped else 0.0) if solved else NAN
	# What supports the rider on the seat box. Provisional labels over the measurements above.
	var state := "UNKNOWN"
	if solved:
		if loaded > 0:
			state = "PELVIS_LOADED"
		elif other > 0.0:
			state = "OTHER_BODY_ON_SEAT"
		elif active > 0:
			state = "PROXIMITY_ONLY"
		else:
			state = "NO_SEAT_CONTACT"
	r.support_state = state
	r.friction_state = "NONE" if limit <= 0.0 else ("AT_LIMIT" if r.seat_friction_use >= CONE_LIMIT else "INSIDE_CONE")


func _mass(r: Dictionary, rider, chassis) -> void:
	var com: Vector3 = _com(rider, chassis)
	r.com_x = com.x
	r.com_y = com.y
	r.com_z = com.z
	r.com_dx = com.x - reference_com.x
	r.com_dy = com.y - reference_com.y
	r.com_dz = com.z - reference_com.z
	var moments: Dictionary = _group_moments(rider, chassis)
	# Each group's share of com_dx; the four add up to com_dx.
	for group in moments:
		r["com_dx_" + group] = moments[group] - _reference_groups[group]


func _legacy(r: Dictionary, rider, source) -> void:
	var legacy = rider.steering_pose
	var running: bool = legacy != null and (source == null or source.mode != source.Mode.GIRC_LIVE) \
		and rider.controller.target_generator.is_valid()
	r.legacy_lift = legacy.lift if running else NAN
	r.legacy_target_pelvis_x = legacy.target_pelvis.origin.x if running and legacy.has_target_pelvis else NAN
	r.legacy_hang_latched = str(legacy._hang_latched) if running else ""


static func _com(rider, chassis) -> Vector3:
	var moment := Vector3.ZERO
	var total := 0.0
	for body in rider.bodies.values():
		moment += body.mass * body.position
		total += body.mass
	return chassis.orientation.inverse() * (moment / total - chassis.position)


## Per group: sum m x (chassis frame) / rider mass.
static func _group_moments(rider, chassis) -> Dictionary:
	var out: Dictionary = {"pelvis": 0.0, "trunk": 0.0, "arms": 0.0, "legs": 0.0}
	var total := 0.0
	var inv: Quaternion = chassis.orientation.inverse()
	for name in rider.bodies:
		var body = rider.bodies[name]
		total += body.mass
		out[GROUPS[RiderSpec.segment_of(name)]] += body.mass * (inv * (body.position - chassis.position)).x
	for group in out:
		out[group] /= total
	return out
