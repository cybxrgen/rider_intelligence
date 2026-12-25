extends "res://Simulation/Core/sim_force_provider.gd"
## Active rider controller (M3 Stage 2): coordinates the RiderPoseController and the RiderJointActuators and drives them from ONE SimForceProvider
## registered once in the rider's SimWorld. Scene-tree independent.
##
## ---- Execution ----
## SimWorld calls apply_forces(dt) once per fixed step after gravity and before the velocity integration and the constraint solve, from the
## start-of-step state:  (1) the optional `target_generator` (a Callable(controller, dt) that may set posture goals from the motorcycle state),
## (2) RiderPoseController.advance(dt) writes the interpolated targets into the actuators, (3) every enabled actuator applies its equal and opposite
## torques. Nothing here writes a pose or a velocity; the existing joint limits, grips and contacts are untouched and keep acting in the solve.
## ---- Ownership ----
## Owns the actuators (one per joint of the RiderAssembly, by joint name) and the pose controller. The assembly owns the controller
## (RiderAssembly.controller); RiderAssembly.remove() calls release(). The individual actuators are NOT force providers.
## ---- Reference frame ----
## `motorcycle` (the MotorcycleAssembly) is kept as the reference frame for future target generators; chassis_orientation() and
## chassis_angular_velocity() read it. Targets are joint-relative, so nothing assumes an upright or stationary bike.
## ---- Actuator contract and construction (M3 Stage 2.1) ----
## The controller and the pose controller work through the RiderActuator contract (rider_actuator.gd). The ONE place that knows the concrete
## implementation is _create_actuator() below (today RiderJointActuator, a torque-limited joint PD); a Stage 3 muscle-based actuator would be created
## there and nowhere else.
## ---- Validation ----
## validate() (re-run by SimWorld.preflight() every step) asks every actuator's validate(), i.e. the single rule set of RiderActuatorConfig, so
## invalid but finite values (negative gains, zero max_torque, ...) are reported by joint name and the world refuses to step. Independently, an
## actuator whose configuration became invalid applies nothing (see RiderJointActuator "Safety"), so the other actuators are unaffected when
## apply_forces() is driven directly.
## ---- Enabling ----
## set_enabled(false) stops the provider (SimWorld skips it): no torque at all, the passive constraints continue. Per-joint: actuator.enabled.

const RiderActuatorConfig = preload("res://Simulation/Rider/rider_actuator_config.gd")
const RiderJointActuator = preload("res://Simulation/Rider/rider_joint_actuator.gd")  # used by _create_actuator() only
const RiderJointMotor = preload("res://Simulation/Rider/rider_joint_motor.gd")
const RiderMuscleActuator = preload("res://Simulation/Rider/rider_muscle_actuator.gd")  # used by _create_actuator() only (experimental, opt-in)
const RiderPoseController = preload("res://Simulation/Rider/rider_pose_controller.gd")

var assembly
var motorcycle
var world
var config
var pose: RiderPoseController
## joint name -> RiderActuator (RiderJointActuator; with the experimental option `elbow_r` is a RiderMuscleActuator).
var actuators: Dictionary = {}
## Optional Callable(controller: RiderController, dt: float), called at the start of every active step (e.g. to set posture goals from the chassis state).
var target_generator: Callable = Callable()

## Per-step aggregates over the enabled actuators (updated inside apply_forces, no allocation).
var saturated_count: int = 0
var max_error: float = 0.0
var max_torque_ratio: float = 0.0
var sum_abs_torque: float = 0.0
var step_count: int = 0

var _ordered: Array = []
var _bodies: Array = []
var _registered: bool = false
## joint name -> [built kp, built kd] of the joints whose gains may be scheduled.
var _schedule_base: Dictionary = {}


## Builds the actuators for every joint of `p_assembly` (a RiderAssembly) and the pose controller at the neutral posture. `p_config` null = defaults.
## Not registered yet (attach()). Returns null (with an error) on invalid input.
static func create(p_assembly, p_config = null):
	if p_assembly == null or p_assembly.world == null or p_assembly.joints.is_empty():
		push_error("RiderController.create: a built RiderAssembly is required.")
		return null
	if p_config == null:
		p_config = RiderActuatorConfig.new()
	var errors: PackedStringArray = p_config.validate()
	if not errors.is_empty():
		push_error("RiderController.create: invalid actuator configuration: %s" % "; ".join(errors))
		return null
	var controller = (load("res://Simulation/Rider/rider_controller.gd")).new()
	controller.assembly = p_assembly
	controller.motorcycle = p_assembly.motorcycle
	controller.world = p_assembly.world
	controller.config = p_config
	for joint_name in p_assembly.joints:
		var actuator = _create_actuator(joint_name, p_assembly.joints[joint_name], p_config)
		if actuator == null:
			return null
		controller.actuators[joint_name] = actuator
		controller._ordered.append(actuator)
	for body_name in p_assembly.bodies:
		controller._bodies.append(p_assembly.bodies[body_name])
	controller.pose = RiderPoseController.new(controller._ordered, p_config)
	return controller


## The single construction point of actuators: the RiderActuator for `p_joint` with the gains of `p_config`; null (with an error) when it cannot be built.
## The only joint that can be muscle-driven is `elbow_r`, and only when `p_config.experimental_muscle_elbow_r` is true (default false): every other
## actuator, and all 14 by default, are RiderJointActuator.
static func _create_actuator(joint_name: String, p_joint, p_config):
	if (joint_name == "elbow_r" and p_config.experimental_muscle_elbow_r) or (joint_name == "elbow_l" and p_config.experimental_muscle_elbow_l):
		return RiderMuscleActuator.create(joint_name, p_joint, p_config.gains_for(joint_name), p_config.limit_margin, p_config.muscle_elbow_r_config())
	return RiderJointActuator.create(joint_name, p_joint, p_config.gains_for(joint_name), p_config.limit_margin)


## Registers the controller in its world exactly once (idempotent). Returns false when the world refuses it.
## Swaps one elbow between the muscle and the PD actuator while running. The current target is carried over; muscle activation starts at zero.
func set_elbow_muscle(joint_name: String, on: bool) -> bool:
	if not (joint_name in ["elbow_l", "elbow_r"]) or not actuators.has(joint_name):
		return false
	var key: String = "experimental_muscle_" + joint_name
	var previous: bool = config.get(key)
	config.set(key, on)
	var fresh = _create_actuator(joint_name, assembly.joints[joint_name], config)
	if fresh == null:
		config.set(key, previous)
		return false
	var old = actuators[joint_name]
	fresh.target_angle = old.target_angle
	fresh.target_velocity = old.target_velocity
	old.clear_output()
	_remove_motor(old)
	if is_attached():
		_add_motor(fresh)
	var index: int = _ordered.find(old)
	_ordered[index] = fresh
	pose._actuators[index] = fresh
	actuators[joint_name] = fresh
	return true


func attach() -> bool:
	if world == null:
		return false
	if _registered and world.force_providers.has(self):
		return true
	if world.add_force_provider(self) == null:
		return false
	_registered = true
	for actuator in _ordered:
		_add_motor(actuator)
	return true


## Gives a joint-PD actuator its implicit drive (RiderActuatorConfig.implicit_drive). Muscle actuators keep their own output.
func _add_motor(actuator) -> void:
	if not config.implicit_drive or not (actuator is RiderJointActuator) or actuator.motor != null:
		return
	var rows: int = 1 if actuator.is_hinge() else 3
	actuator.motor = world.add_constraint(RiderJointMotor.new(actuator, actuator.body_parent, actuator.body_child, rows))


func _remove_motor(actuator) -> void:
	if actuator is RiderJointActuator and actuator.motor != null:
		world.remove_constraint(actuator.motor)
		actuator.motor = null


## Removes the registration (idempotent). The actuators and the pose controller stay usable.
func detach() -> void:
	if world != null:
		world.remove_force_provider(self)
		for actuator in _ordered:
			_remove_motor(actuator)
	_registered = false


## Detaches and drops every reference (actuators, pose controller, assembly, motorcycle, generator): the controller is unusable afterwards.
func release() -> void:
	detach()
	for actuator in _ordered:
		actuator.clear_output()
	actuators.clear()
	_ordered.clear()
	_bodies.clear()
	pose = null
	assembly = null
	motorcycle = null
	world = null
	target_generator = Callable()


func is_attached() -> bool:
	return _registered and world != null and world.force_providers.has(self)


## Starts / stops the active control. Stopping zeroes the reported torques; the passive joint constraints are not affected.
func set_enabled(value: bool) -> void:
	enabled = value
	if not value:
		for actuator in _ordered:
			actuator.clear_output()
		saturated_count = 0
		max_torque_ratio = 0.0
		sum_abs_torque = 0.0


## Resets the persistent actuator state (muscle activation) and the per-step aggregates, e.g. after body states were restored. Targets and the pose
## controller are not touched.
func reset_runtime_state() -> void:
	for actuator in _ordered:
		actuator.reset_runtime_state()
	saturated_count = 0
	max_error = 0.0
	max_torque_ratio = 0.0
	sum_abs_torque = 0.0


func get_actuator(joint_name: String):
	return actuators.get(joint_name, null)


func actuator_count() -> int:
	return _ordered.size()


func enabled_actuator_count() -> int:
	var count: int = 0
	for actuator in _ordered:
		if actuator.enabled:
			count += 1
	return count


## Records the joint's present gains as the base every later schedule is computed from. Only the first call counts.
func register_gain_schedule(joint_name: String) -> bool:
	var actuator = actuators.get(joint_name, null)
	if actuator == null:
		return false
	if not _schedule_base.has(joint_name):
		_schedule_base[joint_name] = [actuator.kp, actuator.kd]
	return true


## The only way scheduled gains reach an actuator: base gain times scale. Writes nothing and returns false when the joint
## is not registered or a result is refused by the actuator configuration rules. Torque limits are not touched.
func apply_gain_schedule(joint_name: String, kp_scale: float, kd_scale: float) -> bool:
	var base = _schedule_base.get(joint_name, null)
	var actuator = actuators.get(joint_name, null)
	if base == null or actuator == null:
		return false
	var kp: float = base[0] * kp_scale
	var kd: float = base[1] * kd_scale
	if not (RiderActuatorConfig.value_ok("kp", kp) and RiderActuatorConfig.value_ok("kd", kd)):
		return false
	actuator.kp = kp
	actuator.kd = kd
	return true


# --- SimForceProvider ---

func involved_bodies() -> Array:
	return _bodies


func validate() -> PackedStringArray:
	var errors: PackedStringArray = PackedStringArray()
	if world == null or pose == null or _ordered.is_empty():
		errors.append("rider controller has been released or has no actuators")
		return errors
	for actuator in _ordered:
		if not actuator.is_config_valid():
			errors.append_array(actuator.validate())
	return errors


func apply_forces(dt: float, _config) -> void:
	if target_generator.is_valid():
		target_generator.call(self, dt)
	pose.advance(dt)
	var saturated: int = 0
	var worst_error: float = 0.0
	var worst_ratio: float = 0.0
	var total: float = 0.0
	var step_index: int = world.step_count
	for actuator in _ordered:
		actuator.world_step = step_index
		if actuator.apply(dt):
			if actuator.saturated:
				saturated += 1
			worst_error = maxf(worst_error, actuator.error_magnitude)
			var magnitude: float = actuator.output_magnitude()
			var limit: float = actuator.output_limit()
			if limit > 0.0:
				worst_ratio = maxf(worst_ratio, magnitude / limit)
			total += magnitude
	saturated_count = saturated
	max_error = worst_error
	max_torque_ratio = worst_ratio
	sum_abs_torque = total
	step_count += 1


# --- Reference frame (read-only) ---

func chassis_orientation() -> Quaternion:
	return motorcycle.chassis.orientation if motorcycle != null else Quaternion.IDENTITY


func chassis_angular_velocity() -> Vector3:
	return motorcycle.chassis.angular_velocity if motorcycle != null else Vector3.ZERO


# --- Diagnostics (queries; they allocate, never call them inside a step) ---

## Refreshes every actuator's actual / error fields (valid between steps, also when disabled).
func refresh() -> void:
	for actuator in _ordered:
		actuator.measure()


## Largest joint position / orientation error (rad) over all actuators, measured now.
func posture_error() -> float:
	var worst: float = 0.0
	for actuator in _ordered:
		if actuator.measure():
			worst = maxf(worst, actuator.error_magnitude)
	return worst


## Root-mean-square joint error (rad), measured now.
func posture_error_rms() -> float:
	var sum: float = 0.0
	var count: int = 0
	for actuator in _ordered:
		if actuator.measure():
			sum += actuator.error_magnitude * actuator.error_magnitude
			count += 1
	return sqrt(sum / count) if count > 0 else 0.0


func joint_diagnostic(joint_name: String) -> Dictionary:
	var actuator = actuators.get(joint_name, null)
	if actuator == null:
		return {}
	actuator.measure()
	var result: Dictionary = actuator.diagnostic()
	if not enabled:
		result["torque"] = 0.0
		result["saturated"] = false
	return result


func diagnostics() -> Dictionary:
	refresh()
	var joints: Dictionary = {}
	for actuator in _ordered:
		joints[actuator.joint_name] = actuator.diagnostic()
	return {"controller_enabled": enabled, "attached": is_attached(), "actuator_count": actuator_count(), "enabled_actuators": enabled_actuator_count(),
		"saturated": saturated_count if enabled else 0, "max_error": max_error, "max_torque_ratio": max_torque_ratio if enabled else 0.0,
		"steps": step_count, "joints": joints}


## One HUD line (call once per frame at most).
func status_line() -> String:
	return "ACTIVE RIDER: %s, %d/%d actuators, max joint error %.3f rad, %d saturated, torque peak %.0f %% of limit" % [
		"on" if enabled else "off", enabled_actuator_count(), actuator_count(), max_error, saturated_count, max_torque_ratio * 100.0]
