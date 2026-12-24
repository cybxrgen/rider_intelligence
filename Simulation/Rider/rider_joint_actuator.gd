extends "res://Simulation/Rider/rider_actuator.gd"
## Torque-limited joint-space PD actuator of ONE rider joint (M3 Stage 2): a HingeJointConstraint (elbow, knee) or a RiderBallJoint.
## Scene-tree independent. It only reads the two bodies and the joint and ADDS equal and opposite torques to the bodies' torque accumulators
## (SimRigidBody.apply_torque); it never writes a pose or a velocity and adds no constraint row. RiderController calls apply() from its single
## SimForceProvider.apply_forces(), i.e. once per fixed step after gravity and before the velocity integration and the constraint solve.
##
## ---- Coordinates (all relative to the NEUTRAL pose RiderBuilder generated) ----
##  hinge  angle  = HingeJointConstraint.angle() (continuous, 0 at the neutral pose, positive = more flexion for the elbows / knees).
##  ball   rotation of the child relative to the parent in the PARENT frame, measured from the neutral pose, as a unit quaternion q_t:
##         desired child orientation in the world   q_b* = q_a * q_t * R0,   R0 = neutral relative rotation, rebuilt from the joint's own
##         frame data (axes + reference directions, the same data that define swing / twist = 0), so identity = neutral at ANY time.
## ---- Error ----
##  ball   q_e = q_b* * q_b^-1 (world rotation taking the current child orientation to the desired one); q_e is negated when w < 0 (shortest
##         path, no sign discontinuity); r = rotation vector of q_e = axis * 2 atan2(|v|, w) (no Euler angles, no singularity; r ~ 2 v for tiny
##         errors). Velocity error  w_e = q_a * w_t - (w_b - w_a)  with w_t the target relative angular velocity in the parent frame.
##  hinge  e = target_angle - angle,   w_e = target_velocity - angle_rate.
## ---- Control law (PD with an inertia-aware stability clamp) ----
##  Raw law (hinge: scalars)       tau0 = kp r + kd w_e
##  The torque is applied explicitly (semi-implicit Euler), which is unstable when kd dt s > ~2 or kp dt^2 s > ~4, with s = n . (M^-1 n),
##  M^-1 = I_a^-1 + I_b^-1 (the two bodies' WORLD inverse inertias about their COMs) and n = tau0 / |tau0| the direction of the correction. The hand,
##  forearm and foot have tiny inertia. (Measured: a less conservative estimate, the inertia about the joint pivot, let the coupled rider
##  oscillate and saturate; the COM-based bound is the one that is stable.) Each step the gains are therefore limited to what the CURRENT inertia can integrate:
##      kd_eff = min(kd, c DAMPING_STABILITY / (dt s)),    kp_eff = min(kp, c STIFFNESS_STABILITY / (dt^2 s)),   c = stability_scale (default 1),    tau = kp_eff r + kd_eff w_e
##  Static stiffness is exactly kp for every body that can take it (a quasi-static joint under load keeps tau = kp r); only gains a light body
##  cannot integrate are cut (reported by `gain_limited`, `effective_kp`, `effective_kd`). Reflected constraint inertia (grips, contacts) is
##  ignored, which only makes the limit conservative. Output  |tau| <= max_torque  (the vector is scaled, its direction kept; a hinge torque
##  is clamped). Torque on the child = +tau, on the parent = -tau (a hinge: tau * the parent's world axis).
## ---- Limits ----
##  Targets are kept `limit_margin` inside the hinge range / swing cone / twist range (limit_target_*), so the actuator does not push against the
##  joint's own limit rows, which stay untouched.
## ---- Safety ----
##  Disabled actuators add nothing. A non-finite state produces zero torque for that step and counts in `fault_count`.
##  CONFIGURATION is re-checked every step through is_config_valid(), which reads the one rule set of RiderActuatorConfig (value_ok): kp, kd finite
##  and >= 0, max_torque finite and > 0, stability_scale finite and >= 1, limit_margin finite and in [0, 0.5). The fields are public and may be
##  edited at run time; an actuator whose configuration has become invalid applies NOTHING (no torque, no NaN, no uncontrolled value), counts the step
##  in `fault_count` and leaves every other actuator untouched. The check is cached against the five values (five float comparisons per step) and
##  repeated when any of them changes (a NaN always differs, so it is checked every step).
## ---- Contract ----
##  Implements RiderActuator (the capabilities the pose controller consumes: identity, coordinate type, targets, apply, enable, diagnostics). The
##  hinge / ball specific math (this file) is not visible through it.

const SimRigidBody = preload("res://Simulation/Core/sim_rigid_body.gd")
const RiderActuatorConfig = preload("res://Simulation/Rider/rider_actuator_config.gd")
const RiderRotationMath = preload("res://Simulation/Rider/rider_rotation_math.gd")

const RiderJointMotor = preload("res://Simulation/Rider/rider_joint_motor.gd")

enum Kind { HINGE, BALL }

## Stability margins of the inertia clamp (see "Control law"): kd dt s <= DAMPING_STABILITY, kp dt^2 s <= STIFFNESS_STABILITY.
## The explicit limits are 2 and 4; these keep a factor of 2 and 4 of margin.
const DAMPING_STABILITY: float = 1.0
const STIFFNESS_STABILITY: float = 1.0

## Joint-PD specifics (the contract fields joint_name, enabled, targets and diagnostics live in RiderActuator).
var kind: Kind = Kind.BALL
## Implicit drive (see rider_joint_motor.gd), set by RiderController. Null = the explicit, inertia-clamped torque described above.
var motor = null
var joint
var body_parent: SimRigidBody
var body_child: SimRigidBody

## N m / rad, N m s / rad, N m (see RiderActuatorConfig).
var kp: float = 0.0
var kd: float = 0.0
var max_torque: float = 0.0
## Distance (rad) kept between a target and the joint's limits.
var limit_margin: float = 0.05
## Factor on the inertia clamp (>= 1, RiderActuatorConfig.stability_scale).
var stability_scale: float = 1.0

## Gains actually used by the last step after the inertia clamp, and whether the clamp cut either of them.
var effective_kp: float = 0.0
var effective_kd: float = 0.0
var gain_limited: bool = false

var _rest: Quaternion = Quaternion.IDENTITY
# The five configuration values last checked and the verdict (see is_config_valid()).
var _seen_kp: float = NAN
var _seen_kd: float = NAN
var _seen_max_torque: float = NAN
var _seen_scale: float = NAN
var _seen_margin: float = NAN
var _config_ok: bool = false


## Builds the actuator of `p_joint` (a HingeJointConstraint or a RiderBallJoint; body_a = parent, body_b = child). `values` holds
## kp, kd, max_torque (RiderActuatorConfig.gains_for). Returns null (with an error) for an unsupported joint or invalid values.
static func create(p_name: String, p_joint, values: Dictionary, p_limit_margin: float = 0.05):
	if p_joint == null or p_joint.body_a == null or p_joint.body_b == null:
		push_error("RiderJointActuator.create('%s'): a joint with two bodies is required." % p_name)
		return null
	var actuator = (load("res://Simulation/Rider/rider_joint_actuator.gd")).new()
	actuator.joint_name = p_name
	actuator.joint = p_joint
	actuator.body_parent = p_joint.body_a
	actuator.body_child = p_joint.body_b
	if p_joint.has_method("angle") and p_joint.has_method("angle_rate"):
		actuator.kind = Kind.HINGE
	elif p_joint.has_method("swing_twist_of_relative"):
		actuator.kind = Kind.BALL
		actuator._rest = _rest_rotation(p_joint)
	else:
		push_error("RiderJointActuator.create('%s'): unsupported joint type." % p_name)
		return null
	actuator.kp = float(values.get("kp", 0.0))
	actuator.kd = float(values.get("kd", 0.0))
	actuator.max_torque = float(values.get("max_torque", 0.0))
	actuator.limit_margin = p_limit_margin
	actuator.stability_scale = float(values.get("stability_scale", 1.0))
	var errors: PackedStringArray = actuator.validate()
	if not errors.is_empty():
		push_error("RiderJointActuator.create('%s'): %s" % [p_name, "; ".join(errors)])
		return null
	return actuator


## Neutral relative rotation (child frame -> parent frame) from the ball joint's own frame data: the child's (axis, reference) map onto the
## parent's at the construction pose, so this equals q_a^-1 q_b at build time.
static func _rest_rotation(ball) -> Quaternion:
	var frame_a: Basis = _frame(ball.local_axis_a, ball.local_reference_a)
	var frame_b: Basis = _frame(ball.local_axis_b, ball.local_reference_b)
	return (frame_a * frame_b.transposed()).orthonormalized().get_rotation_quaternion()


static func _frame(axis: Vector3, reference: Vector3) -> Basis:
	var x: Vector3 = (reference - axis * axis.dot(reference)).normalized()
	return Basis(x, axis, x.cross(axis))


func coordinate_type() -> int:
	return kind


func output_limit() -> float:
	return max_torque


## One message per violated rule of RiderActuatorConfig (the single rule set); empty = valid. Allocates: never call it inside a fixed step.
func validate() -> PackedStringArray:
	var errors: PackedStringArray = PackedStringArray()
	for pair in [["kp", kp], ["kd", kd], ["max_torque", max_torque], ["stability_scale", stability_scale], ["limit_margin", limit_margin]]:
		var message: String = RiderActuatorConfig.problem(pair[0], pair[1])
		if message != "":
			errors.append("actuator '%s': %s" % [joint_name, message])
	return errors


## Allocation-free: true when every tunable obeys RiderActuatorConfig.value_ok (cached against the five values, see "Safety").
func is_config_valid() -> bool:
	if kp == _seen_kp and kd == _seen_kd and max_torque == _seen_max_torque and stability_scale == _seen_scale and limit_margin == _seen_margin:
		return _config_ok
	_seen_kp = kp
	_seen_kd = kd
	_seen_max_torque = max_torque
	_seen_scale = stability_scale
	_seen_margin = limit_margin
	_config_ok = RiderActuatorConfig.value_ok("kp", kp) and RiderActuatorConfig.value_ok("kd", kd) \
		and RiderActuatorConfig.value_ok("max_torque", max_torque) and RiderActuatorConfig.value_ok("stability_scale", stability_scale) \
		and RiderActuatorConfig.value_ok("limit_margin", limit_margin)
	return _config_ok


## Former name of the cheap check; it used to test only finiteness and let negative gains through. Kept for callers: now the full rule set.
func is_config_finite() -> bool:
	return is_config_valid()


## Neutral relative rotation R0 (ball joints).
func rest_rotation() -> Quaternion:
	return _rest


# --- Targets (set_target_angle / set_target_orientation are inherited from RiderActuator and use the two limiters below) ---

## A hinge angle inside [lower + margin, upper - margin] (the margin never exceeds a quarter of the range). Unlimited joints: unchanged.
func limit_target_angle(angle: float) -> float:
	if kind != Kind.HINGE or not joint.limit_enabled:
		return angle
	var margin: float = minf(limit_margin, 0.25 * (joint.upper_limit - joint.lower_limit))
	return clampf(angle, joint.lower_limit + margin, joint.upper_limit - margin)


## The orientation itself when its swing and twist (about the neutral pose) are within the cone / twist range less the margin, otherwise the
## largest scaling of its rotation (spherical interpolation from the identity) that is (bisection, 12 steps; construction-time cost only).
func limit_target_orientation(orientation: Quaternion) -> Quaternion:
	if kind != Kind.BALL or not joint.limit_enabled:
		return orientation
	var q: Quaternion = -orientation if orientation.w < 0.0 else orientation
	if _within_limits(q):
		return q
	var low: float = 0.0
	var high: float = 1.0
	for i in 12:
		var mid: float = 0.5 * (low + high)
		if _within_limits(Quaternion.IDENTITY.slerp(q, mid)):
			low = mid
		else:
			high = mid
	return Quaternion.IDENTITY.slerp(q, low)


func _within_limits(q_target: Quaternion) -> bool:
	var st: Vector2 = joint.swing_twist_of_relative(q_target * _rest)
	var cone: float = maxf(joint.cone_half_angle - limit_margin, 0.5 * joint.cone_half_angle)
	var twist: float = maxf(joint.twist_half_angle - limit_margin, 0.5 * joint.twist_half_angle)
	return st.x <= cone and absf(st.y) <= twist


# --- Per-step ---

## Refreshes the actual / error diagnostics without applying anything. Returns false for a non-finite state.
func measure() -> bool:
	if kind == Kind.HINGE:
		var angle: float = joint.angle()
		var rate: float = joint.angle_rate()
		var e: float = target_angle - angle
		var w_e: float = target_velocity - rate
		if not (is_finite(angle) and is_finite(rate)):
			return false
		actual_angle = angle
		error_angle = e
		error_magnitude = absf(e)
		velocity_error_vector = joint.world_axis_a() * w_e
		velocity_error_magnitude = absf(w_e)
		error_vector = joint.world_axis_a() * e
		return true
	var qa: Quaternion = body_parent.orientation
	var qb: Quaternion = body_child.orientation
	var rest_inv: Quaternion = _rest.inverse()
	actual_orientation = qa.inverse() * qb * rest_inv
	var q_e: Quaternion = (qa * target_orientation * _rest) * qb.inverse()
	if not (q_e.is_finite() and actual_orientation.is_finite()):
		return false
	error_vector = rotation_vector(q_e)
	error_magnitude = error_vector.length()
	error_angle = error_magnitude
	actual_angle = rotation_vector(actual_orientation).length()
	velocity_error_vector = (qa * target_angular_velocity) - (body_child.angular_velocity - body_parent.angular_velocity)
	velocity_error_magnitude = velocity_error_vector.length()
	return true


## Computes and applies this step's torque (call once per fixed step from the force provider). Returns true when a torque was applied.
func apply(dt: float) -> bool:
	# With a motor the outputs are those of the last solved step (the motor writes them after the solve).
	if motor == null or not enabled:
		clear_output()
	if not enabled or not (dt > 0.0 and is_finite(dt)):
		return false
	if not is_config_valid():
		fault_count += 1
		clear_output()
		return false
	if not measure():
		fault_count += 1
		clear_output()
		return false
	if motor != null:
		var axes: Array = [joint.world_axis_a()] if kind == Kind.HINGE else [Vector3.RIGHT, Vector3.UP, Vector3.BACK]
		var rate: Vector3 = joint.world_axis_a() * target_velocity if kind == Kind.HINGE else body_parent.orientation * target_angular_velocity
		effective_kp = kp
		effective_kd = kd
		gain_limited = false
		motor.arm(axes, error_vector, rate, kp, kd, max_torque, dt)
		return true
	var tau: Vector3
	if kind == Kind.HINGE:
		var axis: Vector3 = joint.world_axis_a()
		var w_e: float = velocity_error_vector.dot(axis)
		var s: float = _pair_inverse_inertia(axis)
		_limit_gains(dt, s)
		var scalar: float = effective_kp * error_angle + effective_kd * w_e
		if not is_finite(scalar):
			fault_count += 1
			return false
		if absf(scalar) > max_torque:
			saturated = true
			scalar = clampf(scalar, -max_torque, max_torque)
		torque_magnitude = scalar
		tau = axis * scalar
	else:
		var raw: Vector3 = kp * error_vector + kd * velocity_error_vector
		var raw_length: float = raw.length()
		var s: float = 0.0
		if raw_length > 1.0e-12:
			s = _pair_inverse_inertia(raw / raw_length)
		_limit_gains(dt, s)
		tau = effective_kp * error_vector + effective_kd * velocity_error_vector
		if not tau.is_finite():
			fault_count += 1
			return false
		var magnitude: float = tau.length()
		if magnitude > max_torque:
			saturated = true
			tau *= max_torque / magnitude
			magnitude = max_torque
		torque_magnitude = magnitude
	torque = tau
	body_child.apply_torque(tau)
	body_parent.apply_torque(-tau)
	return true


## n . (M^-1 n) for the unit direction n (see "Control law").
func _pair_inverse_inertia(n: Vector3) -> float:
	return n.dot((body_parent.inverse_inertia_world * n) + (body_child.inverse_inertia_world * n))


## kp / kd limited to what a pair with inverse inertia `s` along the correction can integrate in one step (see "Control law").
func _limit_gains(dt: float, s: float) -> void:
	effective_kp = kp
	effective_kd = kd
	gain_limited = false
	if s > 0.0:
		var kd_max: float = stability_scale * DAMPING_STABILITY / (dt * s)
		var kp_max: float = stability_scale * STIFFNESS_STABILITY / (dt * dt * s)
		if kd > kd_max:
			effective_kd = kd_max
			gain_limited = true
		if kp > kp_max:
			effective_kp = kp_max
			gain_limited = true


## Rotation vector of a unit quaternion along the shortest path: now RiderRotationMath.rotation_vector (kept here for existing callers).
static func rotation_vector(q: Quaternion) -> Vector3:
	return RiderRotationMath.rotation_vector(q)


## One dictionary per call (diagnostic queries only, never in the fixed step): the contract's fields plus the joint-PD ones.
func diagnostic() -> Dictionary:
	var result: Dictionary = super.diagnostic()
	result["gain_limited"] = gain_limited
	result["effective_kp"] = effective_kp
	result["effective_kd"] = effective_kd
	result["config_valid"] = is_config_valid()
	return result
