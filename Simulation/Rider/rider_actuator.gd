extends RefCounted
## The actuator contract of the active rider (M3 Stage 2.1): the smallest set of capabilities RiderPoseController and RiderController need from
## "whatever drives ONE rider joint coordinate". RiderJointActuator (torque-limited joint-space PD) implements it; a future Stage 3
## muscle-based actuator can implement the same contract and consume the same desired joint targets and report the same diagnostics, without
## the pose controller changing. No muscle, recruitment or anatomical model exists in this package.
##
## GDScript has no interfaces, so this is a small base class with safe defaults (an actuator that overrides nothing does nothing and reports
## invalid) rather than an inheritance hierarchy: implementations override the methods below and keep their own configuration and state.
##
## ---- What the contract covers ----
##  Identity            joint_name (the joint of the RiderAssembly it drives), coordinate_type() / is_hinge() (the kind of target it accepts).
##  Targets             set_target_angle() (hinge: rad, rad/s) or set_target_orientation() (ball: unit quaternion of the child relative to the parent in
##                      the PARENT frame, identity = neutral; angular velocity in the parent frame), both keeping the value inside the joint's
##                      limits unless `limit` is false; limit_target_angle() / limit_target_orientation() (pure queries used by the pose controller).
##                      The stored targets are the public fields target_angle / target_velocity / target_orientation / target_angular_velocity.
##  Control output      apply(dt): once per fixed step, adds this actuator's effect to the bodies' force / torque accumulators and returns whether it did;
##                      clear_output() zeroes the reported output; enabled switches it off; output_limit() bounds |output| (N m for a joint; state-dependent for muscles), request_limit() bounds what may be asked.
##  Diagnostics         measure() refreshes actual_* / error_* without applying anything; the plain fields below are refreshed by measure() / apply();
##                      diagnostic() returns one Dictionary per call (queries only, never inside a fixed step).
##  Validation          is_config_valid() (allocation-free, called every step) and validate() (messages), both from ONE rule set.
##  Output kind         output_kind() says what the actuator physically applies (OutputKind.JOINT_TORQUE: equal and opposite torques on the two bodies, the
##                      joint PD; OutputKind.ENDPOINT_FORCES: forces at attachment points, the Stage 3A muscle pair) and output_magnitude() gives the
##                      size of its effect as a generalized joint torque (N m) for aggregates; for force-driven actuators `torque` stays zero (no torque
##                      is applied) and the generalized torque is an estimate from forces and moment arms, reported by the implementation's own fields.
##  Step index          world_step: the world's step_count, written by RiderController before every apply(). An actuator with persistent internal state
##                      (the muscle activation) uses it to commit that state only after a world step completed (SimWorld rolls back bodies on a numerical
##                      fault but cannot roll back provider state). -1 = unknown (every apply() is then a completed step).
## ---- What it deliberately does not cover ----
##  Gains, stability clamps, torque vectors, bodies: those belong to the implementation (RiderJointActuator).

enum Coordinate { HINGE, BALL }
enum OutputKind { JOINT_TORQUE, ENDPOINT_FORCES }

var joint_name: String = ""
var enabled: bool = true
## World step_count at the time of the current apply() (see "Step index" above); -1 = unknown.
var world_step: int = -1

## Hinge target (rad on the joint's angle(), rad/s).
var target_angle: float = 0.0
var target_velocity: float = 0.0
## Ball target: rotation relative to the parent, in the parent frame, from the neutral pose; angular velocity in the parent frame (rad/s).
var target_orientation: Quaternion = Quaternion.IDENTITY
var target_angular_velocity: Vector3 = Vector3.ZERO

# --- Diagnostics (plain fields; no allocation, no strings) ---
## Measured joint coordinate: hinge angle (rad); for a ball joint the rotation angle of `actual_orientation` (rad).
var actual_angle: float = 0.0
var actual_orientation: Quaternion = Quaternion.IDENTITY
## |position error| in rad and the signed hinge error / world rotation vector of a ball joint.
var error_magnitude: float = 0.0
var error_angle: float = 0.0
var error_vector: Vector3 = Vector3.ZERO
## |relative angular velocity error| (rad/s).
var velocity_error_magnitude: float = 0.0
var velocity_error_vector: Vector3 = Vector3.ZERO
## Output on the child body (world, N m); the parent receives the negative. torque_magnitude is |torque| (hinge: signed, along the parent's axis).
var torque: Vector3 = Vector3.ZERO
var torque_magnitude: float = 0.0
## True when the last output was cut by the output limit.
var saturated: bool = false
## True when set_target_* / the pose controller moved the requested target inside the joint's limits.
var target_limited: bool = false
## Steps in which the actuator produced nothing because its state or configuration was invalid.
var fault_count: int = 0


## HINGE or BALL: which of set_target_angle() / set_target_orientation() this actuator accepts.
func coordinate_type() -> int:
	return Coordinate.BALL


func is_hinge() -> bool:
	return coordinate_type() == Coordinate.HINGE


## Largest generalized torque (N m) a controller may REQUEST. Default: the output limit (a joint PD requests and applies the same quantity).
func request_limit() -> float:
	return output_limit()


## Discards persistent runtime state that body poses do not describe (not targets, configuration or lifetime counters). Default: there is none.
func reset_runtime_state() -> void:
	pass


## Bound on output_magnitude() (N m for a joint actuator). State-dependent for a force-driven actuator.
func output_limit() -> float:
	return 0.0


## What this actuator physically applies (see "Output kind"). The joint PD applies torques.
func output_kind() -> int:
	return OutputKind.JOINT_TORQUE


## Size of the last output as a (generalized) joint torque in N m, for the controller's aggregates. Allocation-free.
func output_magnitude() -> float:
	return absf(torque_magnitude)


## Hinge: stores the angle (kept inside the joint's range when `limit`) and its rate. Returns the stored value. Non-finite input changes nothing.
func set_target_angle(angle: float, velocity: float = 0.0, limit: bool = true) -> float:
	if not is_hinge() or not (is_finite(angle) and is_finite(velocity)):
		return target_angle
	if limit:
		target_angle = limit_target_angle(angle)
		target_limited = absf(target_angle - angle) > 1.0e-9
	else:
		target_angle = angle
	target_velocity = velocity
	return target_angle


## Ball: stores the orientation (moved inside the swing / twist limits when `limit`) and its angular velocity. Returns the stored value.
func set_target_orientation(orientation: Quaternion, angular_velocity: Vector3 = Vector3.ZERO, limit: bool = true) -> Quaternion:
	if is_hinge() or not (orientation.is_finite() and angular_velocity.is_finite()) or orientation.length_squared() < 1.0e-12:
		return target_orientation
	if limit:
		var unit_q: Quaternion = orientation.normalized()
		var limited: Quaternion = limit_target_orientation(unit_q)
		target_limited = absf(limited.dot(unit_q)) < 1.0 - 1.0e-9
		target_orientation = limited
	else:
		target_orientation = orientation
	target_angular_velocity = angular_velocity
	return target_orientation


## A hinge angle inside the joint's range (less its margin). The default knows no limits.
func limit_target_angle(angle: float) -> float:
	return angle


## A ball orientation inside the joint's swing / twist range (less its margin). The default knows no limits.
func limit_target_orientation(orientation: Quaternion) -> Quaternion:
	return orientation


## Refreshes the actual / error diagnostics without applying anything. Returns false for a non-finite state.
func measure() -> bool:
	return false


## Computes and applies this step's output (once per fixed step). Returns true when something was applied.
func apply(_dt: float) -> bool:
	return false


## Zeroes the output diagnostics (a stopped controller reports no output).
func clear_output() -> void:
	torque = Vector3.ZERO
	torque_magnitude = 0.0
	saturated = false


## Allocation-free check of the CURRENT configuration (called by the controller every step). The default reports invalid.
func is_config_valid() -> bool:
	return false


## One message per violated rule; empty = valid.
func validate() -> PackedStringArray:
	return PackedStringArray(["actuator '%s' does not implement the RiderActuator contract" % joint_name])


## One dictionary per call (diagnostic queries only, never in the fixed step).
func diagnostic() -> Dictionary:
	return {"joint": joint_name, "kind": "hinge" if is_hinge() else "ball", "enabled": enabled,
		"target": target_angle if is_hinge() else target_orientation, "actual": actual_angle if is_hinge() else actual_orientation,
		"error": error_magnitude, "velocity_error": velocity_error_magnitude, "torque": torque_magnitude, "max_torque": output_limit(),
		"saturated": saturated, "target_limited": target_limited, "faults": fault_count}
