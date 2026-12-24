extends "res://Simulation/Solver/ball_joint_constraint.gd"
## A hand holding the handlebar with a LIMITED grip strength (body A = steering assembly, body B = hand).
## While gripped it is a ball joint (the generic three anchor rows: the grip point stays on the hand; the hand can rotate about it, the wrist
## cone limit bounds that), but the total impulse vector of the three rows is capped at
##     |lambda| <= grip_max_force * dt
## in every solver iteration: after the rows are solved the accumulated impulse vector is scaled back onto the cap sphere and the
## difference is applied to the bodies (exact magnitude limit, not a per-axis box).
## Release: when the cap is reached for `release_time` seconds in a row, or the anchors are `release_distance` apart, the hand lets go:
## the constraint is disabled with its impulses discarded, and the hand-handlebar contacts that were suppressed while gripping resume.
## regrip() closes it again only when the anchors are close (no snapping across the gap). Nothing else (muscles, fingers) is modelled.

var max_force: float = 400.0
var release_time: float = 0.04
var release_distance: float = 0.10
var gripped: bool = true
## Hand-handlebar RiderSphereContacts that are switched off while this grip holds.
var suppressed_contacts: Array = []
## Diagnostics of the last solved step.
var last_force: float = 0.0
var last_saturated: bool = false
var release_reason: String = ""

var _dt: float = 1.0 / 120.0
var _saturated_time: float = 0.0


func _init(p_body_a: SimRigidBody, p_body_b: SimRigidBody, p_local_anchor_a: Vector3, p_local_anchor_b: Vector3,
		p_max_force: float, p_release_time: float, p_release_distance: float) -> void:
	super(p_body_a, p_body_b, p_local_anchor_a, p_local_anchor_b)
	max_force = p_max_force
	release_time = p_release_time
	release_distance = p_release_distance


## Builds the grip from WORLD data (the point on the bar and on the hand coincide at the current pose). Null (with an error) when invalid.
static func from_world(p_bar: SimRigidBody, p_hand: SimRigidBody, world_bar_point: Vector3, world_hand_point: Vector3,
		p_max_force: float, p_release_time: float, p_release_distance: float):
	if p_bar == null or p_hand == null:
		push_error("RiderGripConstraint.from_world: bodies must not be null.")
		return null
	var grip = (load("res://Simulation/Rider/rider_grip_constraint.gd")).new(p_bar, p_hand,
		p_bar.orientation.inverse() * (world_bar_point - p_bar.position), p_hand.orientation.inverse() * (world_hand_point - p_hand.position),
		p_max_force, p_release_time, p_release_distance)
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
	return errors


## Lets go now (idempotent). `reason` is kept in release_reason.
func release(reason: String = "released") -> void:
	if not gripped:
		return
	gripped = false
	enabled = false
	release_reason = reason
	last_force = 0.0
	last_saturated = false
	_saturated_time = 0.0
	reset_warm_start()
	for contact in suppressed_contacts:
		contact.suppressed = false


## Grips again if the hand is within `max_distance` of the grip point. Returns whether the grip is closed.
func regrip(max_distance: float = 0.03) -> bool:
	if gripped:
		return true
	if not (is_finite(max_distance) and linear_error().length() <= max_distance):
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


func solve_iteration() -> void:
	super.solve_iteration()
	var impulse: Vector3 = accumulated_impulse_on_b()
	var cap: float = max_force * _dt
	var magnitude: float = impulse.length()
	if magnitude > cap and magnitude > 0.0:
		var capped: Vector3 = impulse * (cap / magnitude)
		for i in 3:
			rows[i].apply_impulse(capped[i] - rows[i].accumulated_impulse)
			rows[i].accumulated_impulse = capped[i]


func finish() -> void:
	var impulse: Vector3 = accumulated_impulse_on_b()
	var cap: float = max_force * _dt
	last_force = impulse.length() / _dt
	last_saturated = impulse.length() >= cap * 0.999
	_saturated_time = _saturated_time + _dt if last_saturated else 0.0
	if _saturated_time >= release_time and last_saturated:
		release("force limit exceeded")
	elif linear_error().length() > release_distance:
		release("hand pulled away from the grip")
