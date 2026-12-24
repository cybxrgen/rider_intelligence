extends RefCounted
## Desired articulated posture of the rider (M3 Stage 2): per-joint targets in JOINT-RELATIVE coordinates, with smooth time-based transitions.
## Scene-tree independent; knows nothing about the world, the solver or torques.
##
## ---- Targets ----
## A posture is a Dictionary  joint name -> float (hinge: angle in rad, 0 = neutral, positive = more flexion)  or  Quaternion (ball joint: rotation of
## the child relative to the parent, in the parent frame, identity = neutral). Neutral = RiderBuilder's generated seated pose, so the initial
## target equals the real pose and there is no initial error. Because every target is relative to the parent segment (the pelvis to the seat
## through the physical contacts), the posture moves with the motorcycle: no world-space target exists anywhere.
## ---- Transitions ----
## A new goal starts a minimum-jerk transition from the CURRENT target (never from the previous goal), so changing the goal while a transition runs
## cannot produce a jump:  s(u) = 10 u^3 - 15 u^4 + 6 u^5,  u = t / T.  Hinge: value = from + (to - from) s.  Ball: spherical interpolation
## (shortest path, quaternion double cover handled), angular velocity (parent frame) = axis * angle * s'(u) / T. Default duration
## T = max(interpolation_time, 1.875 * delta / max_target_speed) (1.875 = the peak of s'), per joint from the RiderActuatorConfig. Target velocity
## starts and ends at zero.
## ---- Two ways to move a target (M3 Stage 2.1) ----
## Every joint is in exactly one CONTROL MODE (Mode): HOLD (the target stays where it is), TRANSITION (a discrete minimum-jerk move to a goal) or
## CONTINUOUS (an external generator re-submits the desired value, normally every fixed step).
##   Discrete    transition_to_pose(posture, duration) / transition_joint(joint, value, duration). Begins the minimum-jerk move described above from
##               the CURRENT target. Retargeting while it runs is smooth (the new move starts from the current target, no position jump). Submitting
##               the goal a joint is ALREADY moving to is a no-op (it does not restart the profile), so a caller that resubmits every step does not
##               stall the transition. A joint that was CONTINUOUS leaves that mode (the explicit discrete command takes control) and moves from
##               its current target. (set_posture / set_joint_target are the former names of these two and behave identically.)
##   Continuous  set_continuous_target(joint, value, velocity, take_control) / set_continuous_targets(posture, velocities). Records the desired
##               value (kept inside the joint limits) and its optional velocity (hinge: rad/s float, ball: rad/s Vector3 in the parent frame); the
##               NEXT advance() makes it the actuator target. There is no profile, so repeated calls never restart anything and a continuously
##               changing target is followed with no filter lag. Continuity: when the desired value is farther from the current target than
##               max_target_speed * dt allows, the target slews towards it at max_target_speed (never a jump), with that slew velocity; otherwise it
##               equals the desired value and the target velocity is the supplied one, or the finite difference of the successive targets when none
##               was supplied. The value is limited by the actuator's limiter on every call (one swing / twist evaluation per ball joint).
##   Interaction A continuous update NEVER silently interrupts a running discrete transition of that joint: it is refused (returns false, the
##               transition untouched) unless `take_control` is true, which cancels that joint's transition at its current target (no jump) and makes
##               the joint CONTINUOUS. Other joints are never affected. release_continuous(joint) returns a continuous joint to HOLD at its current
##               target. snap_posture() puts every named joint in HOLD.
## ---- Output ----
## advance(dt) writes the target and its velocity into the actuators this controller was built with, through the RiderActuator contract
## (set_target_angle(angle, velocity) / set_target_orientation(q, omega); the actuator keeps them inside the joint limits). The controller depends
## only on that contract (rider_actuator.gd), never on RiderJointActuator: a Stage 3 muscle-based actuator can take its place unchanged.

const RiderActuatorConfig = preload("res://Simulation/Rider/rider_actuator_config.gd")
const RiderRotationMath = preload("res://Simulation/Rider/rider_rotation_math.gd")

enum Mode { HOLD, TRANSITION, CONTINUOUS }

## Peak of the minimum-jerk velocity profile s'(u) (30 u^2 (1-u)^2 at u = 1/2 is 1.875).
const PEAK_SPEED_FACTOR: float = 1.875
const MIN_DELTA: float = 1.0e-9
## Two goals closer than this (rad, or 1 - |dot| of unit quaternions) are the same goal (a resubmission does not restart a transition).
const SAME_GOAL_TOLERANCE: float = 1.0e-9

## When false advance() does nothing: the targets (and any running transition) freeze where they are.
var enabled: bool = true

var _names: Array = []
var _index: Dictionary = {}
var _actuators: Array = []
var _is_hinge: Array = []
var _speed_cap: Array = []
var _default_time: Array = []
# Current (interpolated) target, goal, and transition state, all indexed like _names.
var _cur_angle: Array = []
var _cur_quat: Array = []
var _goal_angle: Array = []
var _goal_quat: Array = []
var _from_angle: Array = []
var _from_quat: Array = []
var _delta_angle: Array = []
var _rotvec: Array = []
var _elapsed: Array = []
var _duration: Array = []
# Control mode and the continuous command of every joint (indexed like _names).
var _mode: Array = []
var _cmd_angle: Array = []
var _cmd_quat: Array = []
var _cmd_vel: Array = []
var _cmd_omega: Array = []
var _cmd_has_velocity: Array = []


## `actuators`: the RiderActuators (any implementation of the contract) to drive, registration order kept; `config` a RiderActuatorConfig (null = defaults).
## A max_target_speed / interpolation_time that is not valid (RiderActuatorConfig.value_ok; the config validates them, this guards a config handed
## in unchecked) is replaced by the region's default with an error, so a transition can never get an infinite or negative duration.
func _init(actuators: Array = [], config = null) -> void:
	if config == null:
		config = RiderActuatorConfig.new()
	for actuator in actuators:
		var gains: Dictionary = config.gains_for(actuator.joint_name)
		var fallback: Dictionary = RiderActuatorConfig.DEFAULTS.get(RiderActuatorConfig.region_of(actuator.joint_name), {})
		var speed = gains.get("max_target_speed", fallback.get("max_target_speed", 1.0))
		var time = gains.get("interpolation_time", fallback.get("interpolation_time", 0.5))
		if not RiderActuatorConfig.value_ok("max_target_speed", speed):
			push_error("RiderPoseController: invalid max_target_speed %s for '%s'; using the default." % [speed, actuator.joint_name])
			speed = fallback.get("max_target_speed", 1.0)
		if not RiderActuatorConfig.value_ok("interpolation_time", time):
			push_error("RiderPoseController: invalid interpolation_time %s for '%s'; using the default." % [time, actuator.joint_name])
			time = fallback.get("interpolation_time", 0.5)
		_index[actuator.joint_name] = _names.size()
		_names.append(actuator.joint_name)
		_actuators.append(actuator)
		_is_hinge.append(actuator.is_hinge())
		_speed_cap.append(float(speed))
		_default_time.append(float(time))
		_cur_angle.append(0.0)
		_cur_quat.append(Quaternion.IDENTITY)
		_goal_angle.append(0.0)
		_goal_quat.append(Quaternion.IDENTITY)
		_from_angle.append(0.0)
		_from_quat.append(Quaternion.IDENTITY)
		_delta_angle.append(0.0)
		_rotvec.append(Vector3.ZERO)
		_elapsed.append(0.0)
		_duration.append(0.0)
		_mode.append(Mode.HOLD)
		_cmd_angle.append(0.0)
		_cmd_quat.append(Quaternion.IDENTITY)
		_cmd_vel.append(0.0)
		_cmd_omega.append(Vector3.ZERO)
		_cmd_has_velocity.append(false)
	snap_posture(neutral_posture())


func joint_count() -> int:
	return _names.size()


func has_joint(joint_name: String) -> bool:
	return _index.has(joint_name)


func joint_names() -> Array:
	return _names.duplicate()


## The neutral seated posture: 0 / identity for every controlled joint.
func neutral_posture() -> Dictionary:
	var posture: Dictionary = {}
	for i in _names.size():
		posture[_names[i]] = 0.0 if _is_hinge[i] else Quaternion.IDENTITY
	return posture


## Copy of `base` (null = neutral) with `overrides` applied (joint name -> float / Quaternion).
func make_posture(overrides: Dictionary, base = null) -> Dictionary:
	var posture: Dictionary = (base if base != null else neutral_posture()).duplicate()
	for joint_name in overrides:
		posture[joint_name] = overrides[joint_name]
	return posture


## Current (interpolated) target of every joint.
func current_posture() -> Dictionary:
	var posture: Dictionary = {}
	for i in _names.size():
		posture[_names[i]] = _cur_angle[i] if _is_hinge[i] else _cur_quat[i]
	return posture


func goal_posture() -> Dictionary:
	var posture: Dictionary = {}
	for i in _names.size():
		posture[_names[i]] = _goal_angle[i] if _is_hinge[i] else _goal_quat[i]
	return posture


func current_target(joint_name: String):
	var i: int = _index.get(joint_name, -1)
	if i < 0:
		return null
	return _cur_angle[i] if _is_hinge[i] else _cur_quat[i]


func goal_target(joint_name: String):
	var i: int = _index.get(joint_name, -1)
	if i < 0:
		return null
	return _goal_angle[i] if _is_hinge[i] else _goal_quat[i]


func is_transitioning(joint_name: String = "") -> bool:
	if joint_name != "":
		var i: int = _index.get(joint_name, -1)
		return i >= 0 and _duration[i] > 0.0
	for i in _names.size():
		if _duration[i] > 0.0:
			return true
	return false


## Mode (Mode.HOLD / TRANSITION / CONTINUOUS) of a joint; -1 for an unknown joint.
func control_mode(joint_name: String) -> int:
	var i: int = _index.get(joint_name, -1)
	return _mode[i] if i >= 0 else -1


## True when an external generator currently owns the joint's target (see "Two ways to move a target").
func is_continuous(joint_name: String) -> bool:
	return control_mode(joint_name) == Mode.CONTINUOUS


## Immediate posture (initialisation / reset). NOT a transition: the targets jump to `posture` at once (the actuators then see a step), so use
## it only when the joints already are there. Unknown joints and wrong value types are ignored.
func snap_posture(posture: Dictionary) -> void:
	for joint_name in posture:
		var i: int = _index.get(joint_name, -1)
		if i < 0 or not _value_ok(i, posture[joint_name]):
			continue
		_duration[i] = 0.0
		_elapsed[i] = 0.0
		_mode[i] = Mode.HOLD
		if _is_hinge[i]:
			var angle: float = _actuators[i].limit_target_angle(float(posture[joint_name]))
			_cur_angle[i] = angle
			_goal_angle[i] = angle
		else:
			var q: Quaternion = _actuators[i].limit_target_orientation(RiderRotationMath.unit_positive(posture[joint_name]))
			_cur_quat[i] = q
			_goal_quat[i] = q
	_write_targets(0.0)


## DISCRETE: starts a smooth minimum-jerk transition of one joint to `value` (the goal is kept inside the joint's limits). duration < 0 = the
## default of the joint's configuration; an explicit duration is still lengthened when max_target_speed requires it. A joint that was CONTINUOUS
## leaves that mode. Resubmitting the goal the joint is already moving to changes nothing. Returns false for an unknown joint or a wrong /
## non-finite value (nothing changes then).
func transition_joint(joint_name: String, value, duration: float = -1.0) -> bool:
	var i: int = _index.get(joint_name, -1)
	if i < 0 or not _value_ok(i, value) or not is_finite(duration):
		return false
	_begin(i, value, duration)
	return true


## DISCRETE: starts a smooth transition of every joint named in `posture` (the others keep their goal and mode). Returns the number of joints accepted.
func transition_to_pose(posture: Dictionary, duration: float = -1.0) -> int:
	var accepted: int = 0
	for joint_name in posture:
		if transition_joint(joint_name, posture[joint_name], duration):
			accepted += 1
	return accepted


## Former name of transition_joint() (identical behaviour).
func set_joint_target(joint_name: String, value, duration: float = -1.0) -> bool:
	return transition_joint(joint_name, value, duration)


## Former name of transition_to_pose() (identical behaviour).
func set_posture(posture: Dictionary, duration: float = -1.0) -> int:
	return transition_to_pose(posture, duration)


## CONTINUOUS: records the desired value of one joint (float / Quaternion as for transitions) and optionally its velocity (hinge: float rad/s, ball:
## Vector3 rad/s in the parent frame; null = estimate it from the successive targets). Takes effect at the next advance(); safe to call every
## fixed step. A joint running a discrete transition refuses the update (returns false, nothing changes) unless `take_control`, which cancels
## that transition at the current target and makes the joint continuous. Returns false for an unknown joint, a wrong / non-finite value or velocity.
func set_continuous_target(joint_name: String, value, velocity = null, take_control: bool = false) -> bool:
	var i: int = _index.get(joint_name, -1)
	if i < 0 or not _value_ok(i, value):
		return false
	var has_velocity: bool = velocity != null
	if has_velocity:
		if _is_hinge[i]:
			if not ((velocity is float or velocity is int) and is_finite(velocity)):
				return false
		elif not (velocity is Vector3 and velocity.is_finite()):
			return false
	if _mode[i] == Mode.TRANSITION:
		if not take_control:
			return false
		_duration[i] = 0.0
		_elapsed[i] = 0.0
	if _is_hinge[i]:
		var goal: float = _actuators[i].limit_target_angle(float(value))
		_actuators[i].target_limited = absf(goal - float(value)) > 1.0e-9
		_cmd_angle[i] = goal
		_goal_angle[i] = goal
		_cmd_vel[i] = float(velocity) if has_velocity else 0.0
	else:
		var unit_q: Quaternion = RiderRotationMath.unit_positive(value)
		var goal_q: Quaternion = _actuators[i].limit_target_orientation(unit_q)
		_actuators[i].target_limited = absf(goal_q.dot(unit_q)) < 1.0 - 1.0e-9
		if _cur_quat[i].dot(goal_q) < 0.0:
			goal_q = -goal_q
		_cmd_quat[i] = goal_q
		_goal_quat[i] = goal_q
		_cmd_omega[i] = velocity if has_velocity else Vector3.ZERO
	_cmd_has_velocity[i] = has_velocity
	_mode[i] = Mode.CONTINUOUS
	return true


## CONTINUOUS for every joint named in `posture`; `velocities` (joint name -> float / Vector3, may be empty or partial) holds the optional
## desired velocities. Returns the number of joints accepted (refused joints are the ones set_continuous_target() refuses; the others still update).
func set_continuous_targets(posture: Dictionary, velocities: Dictionary = {}, take_control: bool = false) -> int:
	var accepted: int = 0
	for joint_name in posture:
		if set_continuous_target(joint_name, posture[joint_name], velocities.get(joint_name, null), take_control):
			accepted += 1
	return accepted


## Returns a continuous joint to HOLD at its current target (velocity zero from the next advance()). False for an unknown or non-continuous joint.
func release_continuous(joint_name: String) -> bool:
	var i: int = _index.get(joint_name, -1)
	if i < 0 or _mode[i] != Mode.CONTINUOUS:
		return false
	_mode[i] = Mode.HOLD
	if _is_hinge[i]:
		_goal_angle[i] = _cur_angle[i]
	else:
		_goal_quat[i] = _cur_quat[i]
	return true


## Advances every running transition and continuous target by dt and writes the targets into the actuators. Allocation-free.
func advance(dt: float) -> void:
	if not enabled:
		return
	_write_targets(dt)


func _begin(i: int, value, duration: float) -> void:
	var delta: float
	if _is_hinge[i]:
		var goal: float = _actuators[i].limit_target_angle(float(value))
		if _mode[i] == Mode.TRANSITION and absf(goal - _goal_angle[i]) < SAME_GOAL_TOLERANCE:
			return  # already moving to this goal: do not restart the profile
		_actuators[i].target_limited = absf(goal - float(value)) > 1.0e-9
		_from_angle[i] = _cur_angle[i]
		_goal_angle[i] = goal
		delta = absf(goal - _cur_angle[i])
		_delta_angle[i] = goal - _cur_angle[i]
	else:
		var unit_q: Quaternion = RiderRotationMath.unit_positive(value)
		var goal_q: Quaternion = _actuators[i].limit_target_orientation(unit_q)
		var from_q: Quaternion = _cur_quat[i]
		if from_q.dot(goal_q) < 0.0:
			goal_q = -goal_q
		if _mode[i] == Mode.TRANSITION and 1.0 - absf(goal_q.dot(_goal_quat[i])) < SAME_GOAL_TOLERANCE * SAME_GOAL_TOLERANCE:
			return
		_actuators[i].target_limited = absf(goal_q.dot(unit_q)) < 1.0 - 1.0e-9
		_from_quat[i] = from_q
		_goal_quat[i] = goal_q
		_rotvec[i] = RiderRotationMath.rotation_vector(goal_q * from_q.inverse())
		delta = _rotvec[i].length()
	_elapsed[i] = 0.0
	if delta < MIN_DELTA:
		_duration[i] = 0.0
		_mode[i] = Mode.HOLD
		return
	_duration[i] = maxf(duration if duration > 0.0 else _default_time[i], PEAK_SPEED_FACTOR * delta / _speed_cap[i])
	_mode[i] = Mode.TRANSITION


func _write_targets(dt: float) -> void:
	for i in _names.size():
		var actuator = _actuators[i]
		var velocity: float = 0.0
		var omega: Vector3 = Vector3.ZERO
		var duration: float = _duration[i]
		if _mode[i] == Mode.CONTINUOUS and dt > 0.0:
			var step_limit: float = _speed_cap[i] * dt
			if _is_hinge[i]:
				var diff: float = _cmd_angle[i] - _cur_angle[i]
				if absf(diff) <= step_limit:
					velocity = _cmd_vel[i] if _cmd_has_velocity[i] else diff / dt
					_cur_angle[i] = _cmd_angle[i]
				else:
					velocity = step_limit / dt * signf(diff)
					_cur_angle[i] += signf(diff) * step_limit
			else:
				var from_q: Quaternion = _cur_quat[i]
				var rotation: Vector3 = RiderRotationMath.rotation_vector(_cmd_quat[i] * from_q.inverse())
				var angle: float = rotation.length()
				if angle <= step_limit:
					omega = _cmd_omega[i] if _cmd_has_velocity[i] else rotation / dt
					_cur_quat[i] = _cmd_quat[i]
				else:
					omega = rotation * (_speed_cap[i] / angle)
					_cur_quat[i] = (Quaternion(rotation / angle, step_limit) * from_q).normalized()
		elif duration > 0.0:
			var elapsed: float = _elapsed[i] + dt
			if elapsed >= duration:
				_duration[i] = 0.0
				_elapsed[i] = 0.0
				_mode[i] = Mode.HOLD
				if _is_hinge[i]:
					_cur_angle[i] = _goal_angle[i]
				else:
					_cur_quat[i] = _goal_quat[i]
			else:
				_elapsed[i] = elapsed
				var u: float = elapsed / duration
				var s: float = u * u * u * (10.0 + u * (-15.0 + 6.0 * u))
				var ds: float = 30.0 * u * u * (1.0 - u) * (1.0 - u) / duration
				if _is_hinge[i]:
					_cur_angle[i] = _from_angle[i] + _delta_angle[i] * s
					velocity = _delta_angle[i] * ds
				else:
					_cur_quat[i] = _from_quat[i].slerp(_goal_quat[i], s)
					omega = _rotvec[i] * ds
		if _is_hinge[i]:
			actuator.set_target_angle(_cur_angle[i], velocity, false)
		else:
			actuator.set_target_orientation(_cur_quat[i], omega, false)


func _value_ok(i: int, value) -> bool:
	if _is_hinge[i]:
		return (value is float or value is int) and is_finite(value)
	return value is Quaternion and value.is_finite() and value.length_squared() > 1.0e-12
