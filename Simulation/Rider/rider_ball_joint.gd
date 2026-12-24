extends "res://Simulation/Solver/ball_joint_constraint.gd"
## Ball joint with a swing (cone) limit, for the rider's hips, shoulders, neck, lumbar spine, wrists and ankles.
## Rows 0..2 are the generic BallJointConstraint anchor rows (unchanged); row 3 is one unilateral angular limit row:
##   theta = angle between  a = R_a * local_axis_a  and  b = R_b * local_axis_b  (the child's axis as seen from the parent and in the child),
##   0 at construction (RiderJoints builds both axes from the same world direction); limit  theta <= cone_half_angle.
##   slack s = cone_half_angle - theta >= 0,  u = (a x b) / |a x b|  (rotating B about +u increases theta)
##   Cdot = ds/dt = u.w_a - u.w_b   ->  Jw_a = +u, Jw_b = -u,  impulse bounds [0, +INF)  (it can only push theta back down)
##   physical bias = s/dt while s >= 0 (speculative, like the hinge limit), 0 once violated; split channel active only while violated:
##   split_bias = (beta/dt) s (negative), bounds [0, +INF). Same pattern as HingeJointConstraint's limit rows; solver and rows unchanged.
## Rows 4 and 5 limit the TWIST about the child's axis to +-twist_half_angle (swing-twist split: the parent's reference direction is carried by the
## swing rotation a -> b and compared with the child's reference direction; Cdot = b.(w_b - w_a), unilateral rows like the hinge limits).
## The cone row is inactive when a and b are (anti)parallel (|a x b| ~ 0: the direction u is undefined; only reachable for theta ~ 0, where the
## limit is far, or theta ~ PI, beyond every allowed cone). 

const ROW_LIMIT: int = 3
const ROW_TWIST_UPPER: int = 4
const ROW_TWIST_LOWER: int = 5
const MIN_CROSS: float = 1.0e-6
## The limit rows correct a violation this many times faster than the anchor rows (beta is capped at 1): the rider's joints sit between very
## different masses and a limit must stay hard while a light hand carries load.
const LIMIT_CORRECTION_GAIN: float = 5.0
const MAX_HALF_ANGLE: float = 3.0

var local_axis_a: Vector3 = Vector3.UP
var local_axis_b: Vector3 = Vector3.UP
var cone_half_angle: float = 1.0
var local_reference_a: Vector3 = Vector3.RIGHT
var local_reference_b: Vector3 = Vector3.RIGHT
var twist_half_angle: float = 1.0
var limit_enabled: bool = true


func _init(p_body_a: SimRigidBody, p_body_b: SimRigidBody, p_local_anchor_a: Vector3, p_local_anchor_b: Vector3,
		p_local_axis_a: Vector3, p_local_axis_b: Vector3, p_cone_half_angle: float, p_local_reference_a: Vector3 = Vector3.RIGHT,
		p_local_reference_b: Vector3 = Vector3.RIGHT, p_twist_half_angle: float = 1.0) -> void:
	super(p_body_a, p_body_b, p_local_anchor_a, p_local_anchor_b)
	local_axis_a = p_local_axis_a.normalized() if p_local_axis_a.length() > 0.0 else p_local_axis_a
	local_axis_b = p_local_axis_b.normalized() if p_local_axis_b.length() > 0.0 else p_local_axis_b
	cone_half_angle = p_cone_half_angle
	local_reference_a = p_local_reference_a
	local_reference_b = p_local_reference_b
	twist_half_angle = p_twist_half_angle
	add_row()  # cone limit (3)
	add_row()  # twist upper (4)
	add_row()  # twist lower (5)


## Builds the joint from WORLD data at the bodies' current poses: `world_anchor` is the joint centre and `world_axis` the direction of the
## child's axis (the swing is measured against it, so the current pose is theta = 0). Returns null (with an error) for invalid input.
static func from_world(p_body_a: SimRigidBody, p_body_b: SimRigidBody, world_anchor: Vector3, world_axis: Vector3, p_cone_half_angle: float, p_twist_half_angle: float = 1.0):
	if p_body_a == null or p_body_b == null:
		push_error("RiderBallJoint.from_world: bodies must not be null.")
		return null
	var inv_a: Quaternion = p_body_a.orientation.inverse()
	var inv_b: Quaternion = p_body_b.orientation.inverse()
	var axis_unit: Vector3 = world_axis.normalized()
	var reference: Vector3 = Vector3.RIGHT - axis_unit * axis_unit.dot(Vector3.RIGHT)
	if reference.length() < 0.2:
		reference = Vector3.UP - axis_unit * axis_unit.dot(Vector3.UP)
	reference = reference.normalized()
	var joint = (load("res://Simulation/Rider/rider_ball_joint.gd")).new(p_body_a, p_body_b,
		inv_a * (world_anchor - p_body_a.position), inv_b * (world_anchor - p_body_b.position),
		inv_a * world_axis, inv_b * world_axis, p_cone_half_angle, inv_a * reference, inv_b * reference, p_twist_half_angle)
	return joint if joint.is_valid() else null


func validate() -> PackedStringArray:
	var errors: PackedStringArray = super.validate()
	if not (local_axis_a.is_finite() and local_axis_b.is_finite()) or absf(local_axis_a.length() - 1.0) > 1.0e-5 or absf(local_axis_b.length() - 1.0) > 1.0e-5:
		errors.append("rider ball joint axes must be finite unit vectors")
	if not (local_reference_a.is_finite() and local_reference_b.is_finite()) or absf(local_reference_a.length() - 1.0) > 1.0e-5 or absf(local_reference_b.length() - 1.0) > 1.0e-5:
		errors.append("rider ball joint reference directions must be finite unit vectors")
	if not (is_finite(twist_half_angle) and twist_half_angle > 0.0 and twist_half_angle < MAX_HALF_ANGLE):
		errors.append("rider ball joint twist half-angle must be finite and within (0, %s) rad (got %s)" % [MAX_HALF_ANGLE, twist_half_angle])
	if not (is_finite(cone_half_angle) and cone_half_angle > 0.0 and cone_half_angle < MAX_HALF_ANGLE):
		errors.append("rider ball joint cone half-angle must be finite and within (0, %s) rad (got %s)" % [MAX_HALF_ANGLE, cone_half_angle])
	return errors


## Current swing angle (rad) between the two axes; 0 at construction.
func swing_angle() -> float:
	var a: Vector3 = body_a.orientation * local_axis_a
	var b: Vector3 = body_b.orientation * local_axis_b
	return atan2(a.cross(b).length(), a.dot(b))


## Twist angle (rad, about +b) of the child relative to the parent after removing the swing; 0 at construction.
func twist_angle() -> float:
	var a: Vector3 = body_a.orientation * local_axis_a
	var b: Vector3 = body_b.orientation * local_axis_b
	var ra: Vector3 = body_a.orientation * local_reference_a
	var rb: Vector3 = body_b.orientation * local_reference_b
	var cross: Vector3 = a.cross(b)
	var s: float = cross.length()
	if s > MIN_CROSS:
		ra = Quaternion(cross / s, atan2(s, a.dot(b))) * ra
	return atan2(b.dot(ra.cross(rb)), ra.dot(rb))


## Swing and twist (rad) that a RELATIVE rotation `q_rel` (child frame -> parent frame, i.e. q_a^-1 q_b) would have: Vector2(swing, twist), the
## same formulas as swing_angle() / twist_angle() evaluated in the parent frame. Pure (reads only the joint's frame data); used to keep an
## actuator's target inside the limits.
func swing_twist_of_relative(q_rel: Quaternion) -> Vector2:
	var a: Vector3 = local_axis_a
	var b: Vector3 = q_rel * local_axis_b
	var ra: Vector3 = local_reference_a
	var rb: Vector3 = q_rel * local_reference_b
	var cross: Vector3 = a.cross(b)
	var s: float = cross.length()
	var swing: float = atan2(s, a.dot(b))
	if s > MIN_CROSS:
		ra = Quaternion(cross / s, swing) * ra
	return Vector2(swing, atan2(b.dot(ra.cross(rb)), ra.dot(rb)))


func _update_rows(dt: float, config) -> void:
	super._update_rows(dt, config)
	var beta_over_dt: float = minf(1.0, config.baumgarte_factor * LIMIT_CORRECTION_GAIN) / dt
	var a: Vector3 = body_a.orientation * local_axis_a
	var b: Vector3 = body_b.orientation * local_axis_b
	var cross: Vector3 = a.cross(b)
	var s: float = cross.length()
	var cone_row = rows[ROW_LIMIT]
	if not limit_enabled or not (s > MIN_CROSS) or not is_finite(s):
		_deactivate(cone_row)
	else:
		# Rotating B about +u increases the swing, so the slack rate is u.w_a - u.w_b.
		var u: Vector3 = cross / s
		_set_limit(cone_row, u, cone_half_angle - atan2(s, a.dot(b)), dt, beta_over_dt)
	var upper = rows[ROW_TWIST_UPPER]
	var lower = rows[ROW_TWIST_LOWER]
	if not limit_enabled or not b.is_finite():
		_deactivate(upper)
		_deactivate(lower)
	else:
		var twist: float = twist_angle()
		_set_limit(upper, b, twist_half_angle - twist, dt, beta_over_dt)
		_set_limit(lower, -b, twist_half_angle + twist, dt, beta_over_dt)


## Unilateral angular limit row: slack rate = direction.w_a - direction.w_b (impulse bounds [0, INF)), speculative bias slack/dt while the
## limit holds, split correction only while violated (same pattern as the hinge limit rows).
static func _set_limit(row, direction: Vector3, slack: float, dt: float, beta_over_dt: float) -> void:
	row.linear_a = Vector3.ZERO
	row.linear_b = Vector3.ZERO
	row.angular_a = direction
	row.angular_b = -direction
	row.softness = 0.0
	row.min_impulse = 0.0
	row.max_impulse = INF
	row.bias = slack / dt if slack >= 0.0 else 0.0
	if slack < 0.0:
		row.split_enabled = true
		row.split_bias = beta_over_dt * slack
		row.split_min_impulse = 0.0
		row.split_max_impulse = INF
	else:
		row.split_enabled = false


static func _deactivate(row) -> void:
	row.linear_a = Vector3.ZERO
	row.linear_b = Vector3.ZERO
	row.angular_a = Vector3.ZERO
	row.angular_b = Vector3.ZERO
	row.bias = 0.0
	row.softness = 0.0
	row.min_impulse = 0.0
	row.max_impulse = 0.0
	row.split_enabled = false
