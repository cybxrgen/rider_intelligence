extends RefCounted
## The ONE target generator installed on a RiderController when GIRC is available. Exactly one mode owns the output:
##   LEGACY       the legacy RiderSteeringPose publishes (identical call).
##   GIRC_SHADOW  the legacy pose publishes; the GIRC generator also computes, and publishes nothing.
##   GIRC_LIVE    only the GIRC generator publishes, through RiderPoseController.set_continuous_target().
## Opt-in: nothing installs it except a scene, test or tool that asks. Default mode is LEGACY.

const Generator = preload("res://Simulation/Rider/girc/girc_pose_generator.gd")
const Observer = preload("res://Simulation/Rider/girc/girc_shadow_observer.gd")
const LegacyObserver = preload("res://Simulation/Rider/rider_state_observer.gd")
const LegacyPlanner = preload("res://Simulation/Rider/rider_task_planner.gd")
const Scheduler = preload("res://Simulation/Rider/rider_actuator_scheduler.gd")

enum Mode { LEGACY, GIRC_SHADOW, GIRC_LIVE }
const MODE_NAMES: Array = ["LEGACY", "GIRC_SHADOW", "GIRC_LIVE"]

var mode: int = Mode.LEGACY
var legacy = null
var observer: Observer = Observer.new()
var generator: Generator = Generator.new()
## When false the generator receives no driver intent.
var use_intent: bool = true
## Test hook for the isolated rider: Callable() -> [RiderDynamicState, RiderTaskSet] used instead of the observer.
var scripted: Callable = Callable()
## Test hook: true makes the snapshot unavailable.
var block_snapshot: bool = false
var _rider = null
## When true, every step appends one row (targets of the owning mode, GIRC targets, actual joints, actuator response).
var recording: bool = false
var rows: Array = []


## Call right after RiderBuilder.build(). Returns null when the rider has no legacy steering pose.
static func install(rider):
	if rider == null or rider.steering_pose == null:
		return null
	var source = (load("res://Simulation/Rider/girc/rider_pose_source.gd")).new()
	source._rider = rider
	source.legacy = rider.steering_pose
	source.generator.setup(rider)
	rider.controller.target_generator = source.update
	return source


func set_mode(new_mode: int) -> void:
	if new_mode == mode or new_mode < Mode.LEGACY or new_mode > Mode.GIRC_LIVE:
		return
	var controller = _rider.controller
	generator.reset()
	if mode == Mode.GIRC_LIVE:
		# The legacy filters did not run while live: start them afresh, keep its tuning and captured neutral.
		legacy.observer = LegacyObserver.new()
		legacy.planner = LegacyPlanner.new()
	mode = new_mode
	if mode == Mode.GIRC_LIVE:
		# Undo the legacy gain schedule: live runs on the built gains.
		for joint_name in Scheduler.JOINTS:
			controller.apply_gain_schedule(joint_name, 1.0, 1.0)


func update(controller, dt: float) -> void:
	if mode != Mode.GIRC_LIVE:
		legacy.update(controller, dt)
	if mode == Mode.LEGACY:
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
	generator.compute(state, tasks, world.simulation_time, intent, dt)
	if mode == Mode.GIRC_LIVE:
		_publish(controller.pose)
	if recording:
		_record(controller)


func _publish(pose) -> void:
	for joint_name in generator.target.joints:
		pose.set_continuous_target(joint_name, generator.target.joints[joint_name], null, true)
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
