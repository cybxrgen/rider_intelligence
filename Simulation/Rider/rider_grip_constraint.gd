extends "res://Simulation/Solver/ball_joint_constraint.gd"
## A hand holding the handlebar with a LIMITED grip strength (body A = steering assembly, body B = hand).
## While gripped, three anchor rows keep the grip point on the hand. With max_torque > 0 (the hands) three angular rows also hold the
## hand's orientation relative to the bar as built, their impulse vector capped at max_torque * dt; with max_torque = 0 (the feet) the
## body can rotate about the grip point. The total impulse vector of the three rows is capped at
##     |lambda| <= grip_max_force * dt
## in every solver iteration: after the rows are solved the accumulated impulse vector is scaled back onto the cap sphere and the
## difference is applied to the bodies (exact magnitude limit, not a per-axis box).
## Release: when either cap is reached, or the hand has turned more than `release_angle`, for `release_time` seconds in a row, or the anchors are `release_distance` apart, the hand lets go:
## the constraint is disabled with its impulses discarded, and the hand-handlebar contacts that were suppressed while gripping resume.
## regrip() closes it again only when the anchors are close (no snapping across the gap). Nothing else (muscles, fingers) is modelled.

const RiderRotationMath = preload("res://Simulation/Rider/rider_rotation_math.gd")

var max_force: float = 400.0
var release_time: float = 0.04
var release_distance: float = 0.10
var gripped: bool = true
## Orientation lock: torque limit (N m, 0 = no lock), release angle (rad) and body B's orientation in body A's frame at construction.
var max_torque: float = 0.0
var release_angle: float = 0.6
var local_rotation: Quaternion = Quaternion.IDENTITY
var last_torque: float = 0.0
## Hand-handlebar RiderSphereContacts that are switched off while this grip holds.
var suppressed_contacts: Array = []
## Diagnostics of the last solved step.
var last_force: float = 0.0
var last_saturated: bool = false
var release_reason: String = ""

var _dt: float = 1.0 / 120.0
var _saturated_time: float = 0.0


func _init(p_body_a: SimRigidBody, p_body_b: SimRigidBody, p_local_anchor_a: Vector3, p_local_anchor_b: Vector3,
		p_max_force: float, p_release_time: float, p_release_distance: float, p_max_torque: float = 0.0) -> void:
	super(p_body_a, p_body_b, p_local_anchor_a, p_local_anchor_b)
	max_torque = p_max_torque
	if max_torque > 0.0:
		local_rotation = (p_body_a.orientation.inverse() * p_body_b.orientation).normalized()
		for i in 3:
			add_row()
	max_force = p_max_force
	release_time = p_release_time
	release_distance = p_release_distance


## Builds the grip from WORLD data (the point on the bar and on the hand coincide at the current pose). Null (with an error) when invalid.
static func from_world(p_bar: SimRigidBody, p_hand: SimRigidBody, world_bar_point: Vector3, world_hand_point: Vector3,
		p_max_force: float, p_release_time: float, p_release_distance: float, p_max_torque: float = 0.0):
	if p_bar == null or p_hand == null:
		push_error("RiderGripConstraint.from_world: bodies must not be null.")
		return null
	var grip = (load("res://Simulation/Rider/rider_grip_constraint.gd")).new(p_bar, p_hand,
		p_bar.orientation.inverse() * (world_bar_point - p_bar.position), p_hand.orientation.inverse() * (world_hand_point - p_hand.position),
		p_max_force, p_release_time, p_release_distance, p_max_torque)
	return grip if grip.is_valid() else null


func validate() -> PackedStringArray:
	var errors: PackedStringArray = super.validate()
	if body_a == null or body_b == null:
		errors.append("grip bodies must not be null")
	if not (is_finite(max_force) and max_force > 0.0):
		errors.append("grip max_force must be finite and > 0 (got %s)" % max_force)
	if not (is_finite(release_time) and release_time >= 0.0):
		errors.append("grip release_time must be finite and >= 0 (got %s)" % release_time)
	if not (is_finite(release_distance) and release_distance > 0.0):
		errors.append("grip release_distance must be finite and > 0 (got %s)" % release_distance)
	if not (is_finite(max_torque) and max_torque >= 0.0):
		errors.append("grip max_torque must be finite and >= 0 (got %s)" % max_torque)
	if not (is_finite(release_angle) and release_angle > 0.0):
		errors.append("grip release_angle must be finite and > 0 (got %s)" % release_angle)
	return errors


## World rotation vector taking the held orientation to body B's current one (zero without a lock).
func angular_error() -> Vector3:
	if max_torque <= 0.0:
		return Vector3.ZERO
	return RiderRotationMath.rotation_vector(body_b.orientation * (body_a.orientation * local_rotation).inverse())


## Lets go now (idempotent). `reason` is kept in release_reason.
func release(reason: String = "released") -> void:
	if not gripped:
		return
	gripped = false
	enabled = false
	release_reason = reason
	last_force = 0.0
	last_torque = 0.0
	last_saturated = false
	_saturated_time = 0.0
	reset_warm_start()
	for contact in suppressed_contacts:
		contact.suppressed = false


## Grips again if the hand is within `max_distance` of the grip point. Returns whether the grip is closed.
func regrip(max_distance: float = 0.03) -> bool:
	if gripped:
		return true
	if not (is_finite(max_distance) and linear_error().length() <= max_distance and angular_error().length() <= 0.5 * release_angle):
		return false
	gripped = true
	enabled = true
	release_reason = ""
	_saturated_time = 0.0
	reset_warm_start()
	for contact in suppressed_contacts:
		contact.suppressed = true
		contact.reset_warm_start()
	return true


func prepare(dt: float, config) -> void:
	_dt = dt
	super.prepare(dt, config)


func _update_rows(dt: float, config) -> void:
	super._update_rows(dt, config)
	if max_torque <= 0.0:
		return
	var error: Vector3 = angular_error()
	var axes: Array = [Vector3.RIGHT, Vector3.UP, Vector3.BACK]
	for i in 3:
		var e: Vector3 = axes[i]
		var row = rows[3 + i]
		row.angular_a = -e
		row.angular_b = e
		row.split_enabled = true
		row.split_bias = config.baumgarte_factor / dt * error.dot(e)
		row.split_min_impulse = -INF
		row.split_max_impulse = INF


func solve_iteration() -> void:
	super.solve_iteration()
	_cap_rows(0, max_force * _dt)
	if max_torque > 0.0:
		_cap_rows(3, max_torque * _dt)


## Scales the impulse vector of rows first..first+2 back onto the sphere of radius `cap`.
func _cap_rows(first: int, cap: float) -> void:
	var impulse := Vector3(rows[first].accumulated_impulse, rows[first + 1].accumulated_impulse, rows[first + 2].accumulated_impulse)
	var magnitude: float = impulse.length()
	if magnitude > cap and magnitude > 0.0:
		var capped: Vector3 = impulse * (cap / magnitude)
		for i in 3:
			var row = rows[first + i]
			row.apply_impulse(capped[i] - row.accumulated_impulse)
			row.accumulated_impulse = capped[i]


func finish() -> void:
	var impulse: Vector3 = accumulated_impulse_on_b()
	var cap: float = max_force * _dt
	last_force = impulse.length() / _dt
	last_saturated = impulse.length() >= cap * 0.999
	if max_torque > 0.0:
		var angular := Vector3(rows[3].accumulated_impulse, rows[4].accumulated_impulse, rows[5].accumulated_impulse)
		last_torque = angular.length() / _dt
		last_saturated = last_saturated or angular.length() >= max_torque * _dt * 0.999 or angular_error().length() > release_angle
	_saturated_time = _saturated_time + _dt if last_saturated else 0.0
	if _saturated_time >= release_time and last_saturated:
		release("force limit exceeded")
	elif linear_error().length() > release_distance:
		release("hand pulled away from the grip")
