extends RefCounted
## The ONE target generator installed on a RiderController when GIRC is available. Exactly one mode owns the output:
##   LEGACY       the legacy RiderSteeringPose publishes (identical call).
##   GIRC_SHADOW  the legacy pose publishes; the GIRC generator also computes, and publishes nothing.
##   GIRC_LIVE    only the GIRC generator publishes, through RiderPoseController.set_continuous_target().
## Opt-in: nothing installs it except a scene, test or tool that asks. Default mode is LEGACY.

const Generator = preload("res://Simulation/Rider/girc/girc_pose_generator.gd")
const Observer = preload("res://Simulation/Rider/girc/girc_shadow_observer.gd")
const LateralObserver = preload("res://Simulation/Rider/girc/rider_lateral_observer.gd")
const LegacyObserver = preload("res://Simulation/Rider/rider_state_observer.gd")
const LegacyPlanner = preload("res://Simulation/Rider/rider_task_planner.gd")
const Scheduler = preload("res://Simulation/Rider/rider_actuator_scheduler.gd")
const Planner = preload("res://Simulation/Rider/girc/rider_task_planner.gd")
const TaskSet = preload("res://Simulation/Rider/girc/rider_task_set.gd")
const Intent = preload("res://Simulation/Rider/girc/rider_control_intent.gd")
const Anticipator = preload("res://Simulation/Rider/girc/rider_longitudinal_anticipator.gd")
const Effort = preload("res://Simulation/Rider/girc/rider_steering_effort_controller.gd")
const Mapper = preload("res://Simulation/Rider/girc/rider_arm_effort_mapper.gd")
const Estimator = preload("res://Simulation/Rider/girc/motorcycle_state_estimator.gd")

## Steering effort is applied only in SteeringMode.LIVE with Mode.GIRC_LIVE; otherwise it is computed and recorded.
enum SteeringMode { DISABLED, SHADOW, LIVE }
const STEERING_NAMES: Array = ["DISABLED", "SHADOW", "LIVE"]

enum Mode { LEGACY, GIRC_SHADOW, GIRC_LIVE }
const MODE_NAMES: Array = ["LEGACY", "GIRC_SHADOW", "GIRC_LIVE"]

var mode: int = Mode.LEGACY
var legacy = null
var observer: Observer = Observer.new()
var generator: Generator = Generator.new()
## When false the generator receives no driver intent.
var use_intent: bool = true
var steering_mode: int = SteeringMode.DISABLED
var effort: Effort = Effort.new()
var mapper: Mapper = Mapper.new()
## Test fixture: the GIRC generator gets no tasks, so the baseline posture stays neutral.
var neutral_posture: bool = false

## Longitudinal validation. REACTIVE: measured loading only, lateral posture and steering cue off.
## PREDICTIVE: the same plus anticipation from control intent. OFF leaves the planner's tasks untouched.
enum Longitudinal { OFF, REACTIVE, PREDICTIVE }
const LONGITUDINAL_NAMES: Array = ["OFF", "REACTIVE", "PREDICTIVE"]
var longitudinal: int = Longitudinal.OFF
var intent_snapshot: Intent = Intent.new()
var anticipator: Anticipator = Anticipator.new()
var _combined: Dictionary = {}
var _dt: float = 1.0 / 120.0
## Test hook for the isolated rider: Callable() -> [RiderDynamicState, RiderTaskSet] used instead of the observer.
var scripted: Callable = Callable()
## Test hook: true makes the snapshot unavailable.
var block_snapshot: bool = false
var _rider = null
## When true, every step appends one row (targets of the owning mode, GIRC targets, actual joints, actuator response).
var recording: bool = false
var rows: Array = []
## Stage 4A: read-only lateral observables, added to each recorded row with the prefix "lat_".
var lateral = null


## Call right after RiderBuilder.build(). Returns null when the rider has no legacy steering pose.
static func install(rider):
	if rider == null or rider.steering_pose == null:
		return null
	var source = (load("res://Simulation/Rider/girc/rider_pose_source.gd")).new()
	source._rider = rider
	source.legacy = rider.steering_pose
	source.generator.setup(rider)
	source.lateral = LateralObserver.new(rider)  # captures the built pose as the seated reference
	rider.controller.target_generator = source.update
	return source


func set_mode(new_mode: int) -> void:
	if new_mode == mode or new_mode < Mode.LEGACY or new_mode > Mode.GIRC_LIVE:
		return
	var controller = _rider.controller
	generator.reset()
	mapper.reset()
	effort.reset(effort.lean_target)
	if mode == Mode.GIRC_LIVE:
		# The legacy filters did not run while live: start them afresh, keep its tuning and captured neutral.
		legacy.observer = LegacyObserver.new()
		legacy.planner = LegacyPlanner.new()
	mode = new_mode
	if mode == Mode.GIRC_LIVE:
		# Undo the legacy gain schedule: live runs on the built gains.
		for joint_name in Scheduler.JOINTS:
			controller.apply_gain_schedule(joint_name, 1.0, 1.0)


func set_longitudinal(new_value: int) -> void:
	if new_value == longitudinal or new_value < Longitudinal.OFF or new_value > Longitudinal.PREDICTIVE:
		return
	anticipator.reset()
	_combined = {}
	longitudinal = new_value
	generator.longitudinal_response = new_value != Longitudinal.OFF


## The one place where anticipation joins the planner's measured objectives: a COPY of the tasks with the lateral
## objective removed and, when PREDICTIVE, max(measured, anticipated) for the longitudinal ones.
func _longitudinal_tasks(state, tasks, dt: float):
	if longitudinal == Longitudinal.PREDICTIVE:
		var mass: float = 0.0
		for body in _rider.bodies.values():
			mass += body.mass
		var bike = _rider.motorcycle
		for body in [bike.chassis, bike.steering, bike.fork_slider, bike.swingarm, bike.front_wheel, bike.rear_wheel]:
			mass += body.mass
		anticipator.compute(intent_snapshot, state, bike, mass, dt)
	_combined = {}
	if tasks == null:
		return null
	var out = TaskSet.new()
	out.timestamp = tasks.timestamp
	out.state_validity = tasks.state_validity
	out.overall_confidence = tasks.overall_confidence
	out.balance = tasks.balance.duplicate()
	out.bracing = tasks.bracing.duplicate()
	out.posture = tasks.posture
	out.event_readiness = tasks.event_readiness
	var com: Vector3 = out.balance.get("desired_com_displacement", Vector3(NAN, NAN, NAN))
	if not (tasks.state_validity and is_finite(com.z)):
		return out
	# Measured braking is gated by speed as before (a stopped machine carries no deceleration); measured drive is not.
	var rolling: float = smoothstep(0.5, 2.0, state.forward_speed) if state.is_valid("forward_speed") else 0.0
	var gate: float = rolling if com.z > 0.0 else 1.0
	var reactive_z: float = com.z * gate
	com.z = reactive_z
	var trunk: float = out.bracing.get("trunk_demand", 0.0) * gate
	var leg: float = out.bracing.get("leg_support_demand", 0.0) * gate
	out.bracing["trunk_demand"] = trunk
	out.bracing["leg_support_demand"] = leg
	out.balance["longitudinal_gated"] = true
	_combined = {"reactive_z": reactive_z, "reactive_brace": trunk}
	if longitudinal == Longitudinal.PREDICTIVE:
		var extra_brake: float = maxf(anticipator.braking - maxf(reactive_z, 0.0) / Planner.MAX_REARWARD, 0.0)
		var extra_drive: float = maxf(anticipator.driving - maxf(-reactive_z, 0.0) / (0.5 * Planner.MAX_REARWARD), 0.0)
		com.z += Planner.MAX_REARWARD * (extra_brake - 0.5 * extra_drive)
		var arms: float = 0.5 * (float(_rider.grips["right"].gripped) + float(_rider.grips["left"].gripped))
		var share: float = 1.3 - 0.3 * arms
		out.bracing["trunk_demand"] = maxf(trunk, clampf(maxf(anticipator.braking, 0.6 * anticipator.driving) * share, 0.0, 1.0))
		out.bracing["leg_support_demand"] = maxf(leg, clampf(anticipator.braking * share, 0.0, 1.0))
	com.x = 0.0
	out.balance["desired_com_displacement"] = com
	_combined["combined_z"] = com.z
	_combined["combined_brace"] = out.bracing.get("trunk_demand", 0.0)
	return out


func set_steering_mode(new_mode: int) -> void:
	if new_mode == steering_mode or new_mode < SteeringMode.DISABLED or new_mode > SteeringMode.LIVE:
		return
	# Start the desired response from the measured lean; the mapper keeps its offset so withdrawal is rate limited.
	var up: Vector3 = _rider.motorcycle.chassis.orientation.inverse() * Vector3.UP
	effort.reset(atan2(up.x, up.y))
	if _rider.motorcycle.controls != null:
		var spec = _rider.motorcycle.controls.spec
		effort.max_lean = spec.max_lean_angle
		if spec.lean_rate_limit > 0.0:
			effort.lean_rate = spec.lean_rate_limit
	var bike = _rider.motorcycle
	effort.wheelbase = bike.front_wheel.position.distance_to(bike.rear_wheel.position)
	# Entering LIVE ramps from zero: a shadow offset must not be applied in one step.
	if new_mode == SteeringMode.LIVE:
		mapper.reset()
	steering_mode = new_mode


func _compute_steering(controller, state, dt: float) -> void:
	var bike = controller.motorcycle
	var intent: float = bike.controls.steering if bike.controls != null else 0.0
	var tau: float = 0.0
	if steering_mode != SteeringMode.DISABLED:
		tau = effort.compute(state, controller.world.simulation_time, intent, dt)
	var saturated: bool = false
	for joint_name in Generator.ARM_JOINTS:
		saturated = saturated or controller.actuators[joint_name].saturated
	mapper.compute(tau, _rider.grips["right"].gripped, _rider.grips["left"].gripped, saturated, dt)


func update(controller, dt: float) -> void:
	_dt = dt
	if mode != Mode.GIRC_LIVE:
		legacy.update(controller, dt)
	if mode == Mode.LEGACY and steering_mode == SteeringMode.DISABLED:
		if recording:
			_record(controller)
		return
	var world = controller.world
	var bike = controller.motorcycle
	var tasks = null
	var state = null
	if scripted.is_valid():
		var pair: Array = scripted.call()
		state = pair[0]
		tasks = pair[1]
	elif not block_snapshot and world.step_count > 0:
		tasks = observer.observe(bike, _rider)
		state = observer.state
	var intent: Dictionary = {}
	if use_intent and bike.controls != null:
		intent = {"steering": bike.controls.steering}
	if longitudinal != Longitudinal.OFF:
		intent_snapshot.read(bike, world.simulation_time)
		tasks = _longitudinal_tasks(state, tasks, dt)
		intent = {}
	generator.compute(state, null if neutral_posture else tasks, world.simulation_time, intent, dt)
	if steering_mode != SteeringMode.DISABLED or mapper.offset != 0.0:
		_compute_steering(controller, state, dt)
	if mode == Mode.GIRC_LIVE:
		_publish(controller.pose)
	if recording:
		_record(controller)


func _publish(pose) -> void:
	# The one composition point: posture baseline, then the steering adjustment of the arm joints.
	var joints: Dictionary = generator.target.joints
	if mapper.offset != 0.0 and steering_mode != SteeringMode.SHADOW:
		joints = joints.duplicate()
		joints.merge(generator.arm_solution(mapper.offset), true)
	for joint_name in joints:
		pose.set_continuous_target(joint_name, joints[joint_name], null, true)
	# Keeps the existing target-pose skeleton view (O key) correct.
	legacy.target_pelvis = generator.target.pelvis
	legacy.has_target_pelvis = true


## Rider mass-weighted COM in the chassis frame.
func rider_com_chassis() -> Vector3:
	var moment := Vector3.ZERO
	var total := 0.0
	for body in _rider.bodies.values():
		moment += body.mass * body.position
		total += body.mass
	var chassis = _rider.motorcycle.chassis
	return chassis.orientation.inverse() * (moment / total - chassis.position)


## One row of the start-of-step state. "published" is the pose controller's desired target before this step's
## advance (the previous step's command), so published / actual / error / torque belong to the same completed step.
## Allocates: diagnostics only.
func _record(controller) -> void:
	var bike = controller.motorcycle
	var chassis = bike.chassis
	var up: Vector3 = chassis.orientation.inverse() * Vector3.UP
	var com: Vector3 = rider_com_chassis()
	var world_com: Vector3 = chassis.position + chassis.orientation * com
	var row := {"time": controller.world.simulation_time, "mode": MODE_NAMES[mode],
		"speed": chassis.linear_velocity.dot(chassis.orientation * Vector3.FORWARD),
		"roll": atan2(up.x, up.y), "roll_rate": chassis.angular_velocity.dot(chassis.orientation * Vector3.BACK),
		"pitch": asin(clampf((chassis.orientation * Vector3.FORWARD).y, -1.0, 1.0)),
		"yaw_rate": chassis.angular_velocity.y, "steering": bike.steering_joint.angle(),
		"com_x": com.x, "com_y": com.y, "com_z": com.z,
		"world_com_x": world_com.x, "world_com_y": world_com.y, "world_com_z": world_com.z,
		"status": generator.status, "lateral_authority": generator.lateral_authority,
		"planned_com_x": generator.planned_com_shift.x, "planned_com_z": generator.planned_com_shift.z}
	var pivot: Vector3 = bike.steering_joint.world_anchor_a()
	var axis: Vector3 = bike.steering_joint.world_axis_a()
	row["steering_mode"] = STEERING_NAMES[steering_mode]
	row["steering_status"] = effort.status
	row["steering_intent"] = bike.controls.steering if bike.controls != null else 0.0
	row["steering_rate"] = bike.steering_joint.angle_rate()
	row["lean_target"] = effort.lean_target
	row["bar_objective"] = effort.bar_objective
	row["desired_effort"] = effort.effort
	row["arm_offset"] = mapper.offset
	row["arm_limited"] = mapper.limited
	for side in ["right", "left"]:
		var grip = _rider.grips[side]
		row["grip_force_" + side] = grip.last_force if grip.gripped else 0.0
		row["grip_moment_" + side] = Estimator.grip_torque_on_bar(grip, _dt, pivot, axis) if grip.gripped else 0.0
	row["longitudinal"] = LONGITUDINAL_NAMES[longitudinal]
	if longitudinal != Longitudinal.OFF:
		for field in ["throttle_request", "throttle_delivered", "brake_shared_request", "front_brake_request",
				"rear_brake_request", "front_target", "rear_target", "front_lever", "rear_lever", "front_torque_max",
				"rear_torque_max", "front_ramp_time", "rear_ramp_time", "front_torque_limit", "rear_torque_limit",
				"front_torque_actual", "rear_torque_actual"]:
			row[field] = intent_snapshot.get(field)
		row["intent_time"] = intent_snapshot.time
		row["accel_forward"] = -observer.state.linear_accel.z if observer.state != null and observer.state.is_valid("linear_accel") else NAN
		row["anticipated_braking"] = anticipator.braking
		row["anticipated_driving"] = anticipator.driving
		row["expected_brake_accel"] = anticipator.expected_brake_accel
		row["expected_drive_accel"] = anticipator.expected_drive_accel
		row["forecast_trust"] = anticipator.trust
		for field in ["preparatory_braking", "preparatory_driving", "predicted_front_lever", "predicted_rear_lever",
				"final_brake_accel", "final_drive_accel", "drive_capable"]:
			row[field] = anticipator.get(field)
		# Generator stage (this step) and target against body, both in the chassis frame.
		row["gen_goal_z"] = generator.goal[Generator.P.Z]
		row["gen_value_z"] = generator.value[Generator.P.Z]
		row["gen_rate_z"] = generator.rate[Generator.P.Z]
		row["gen_goal_brace"] = generator.goal[Generator.P.BRACE]
		row["gen_value_brace"] = generator.value[Generator.P.BRACE]
		var inverse: Quaternion = chassis.orientation.inverse()
		for part in ["pelvis", "torso"]:
			var body = _rider.bodies[part]
			var at: Vector3 = inverse * (body.position - chassis.position)
			row[part + "_z"] = at.z
			row[part + "_pitch"] = (inverse * body.orientation).get_euler().x
		row["target_pelvis_z"] = generator.target.pelvis.origin.z
		for key in ["reactive_z", "reactive_brace", "combined_z", "combined_brace"]:
			row[key] = _combined.get(key, NAN)
	if observer.state != null and observer.tasks != null:
		var desired: Vector3 = observer.tasks.balance.get("desired_com_displacement", Vector3(NAN, NAN, NAN))
		row["desired_com_x"] = desired.x
		row["desired_com_z"] = desired.z
		for field in ["seat_load", "peg_load_left", "peg_load_right", "grip_load_left", "grip_load_right",
				"front_contact", "rear_contact", "rider_steering_torque"]:
			row[field] = observer.state.get(field)
	for joint_name in controller.actuators:
		var actuator = controller.actuators[joint_name]
		actuator.measure()
		var joint = controller.assembly.joints[joint_name]
		row[joint_name + "_published"] = controller.pose.current_target(joint_name)
		row[joint_name + "_girc"] = generator.target.joints.get(joint_name)
		row[joint_name + "_actual"] = actuator.actual_angle if actuator.is_hinge() else actuator.actual_orientation
		row[joint_name + "_omega"] = joint.body_b.angular_velocity - joint.body_a.angular_velocity
		row[joint_name + "_error"] = actuator.error_magnitude
		row[joint_name + "_torque"] = actuator.output_magnitude()
		row[joint_name + "_saturated"] = actuator.saturated
	if lateral != null:
		var observed: Dictionary = lateral.sample(bike, _rider, self)
		for key in observed:
			row["lat_" + key] = observed[key]
	rows.append(row)


## Writes the recorded rows as CSV. Returns false when there is nothing to write or the file cannot be opened.
func export_csv(path: String) -> bool:
	if rows.is_empty():
		return false
	var file := FileAccess.open(path, FileAccess.WRITE)
	if file == null:
		return false
	var keys: Array = rows.back().keys()
	file.store_csv_line(PackedStringArray(keys))
	for row in rows:
		var line := PackedStringArray()
		for key in keys:
			line.append(str(row.get(key, "")))
		file.store_csv_line(line)
	return true
