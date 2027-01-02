extends "res://Scenes/motorcycle_test.gd"
## Interactive GIRC shadow-planner viewer. The motorcycle scene (same bike, rider, keys and F2 editor) with one bump ahead,
## the read-only GIRC tap and its panel. F9 panel, F10 freeze display. Starts paused. Run with `-- --no-girc` to leave GIRC
## out entirely. EXPERIMENTAL rider pose source: F7 cycles LEGACY (default) -> GIRC_SHADOW -> GIRC_LIVE, or start with
## `-- --girc-mode=shadow|live`. Only GIRC_LIVE changes how the rider behaves. It steers and balances only with steering effort LIVE:
## F11 cycles longitudinal validation OFF -> REACTIVE -> PREDICTIVE (lateral posture off; anticipation in PREDICTIVE).
## F8 cycles the steering-effort mode DISABLED (default) -> SHADOW -> LIVE (LIVE acts only with pose GIRC_LIVE).
## F6 starts / stops recording pose targets and actuator response (CSV in user://girc_sessions).

const SeatView = preload("res://Simulation/Debug/rider_seat_view.gd")
const GircTap = preload("res://Simulation/Debug/girc_tap.gd")
const GircView = preload("res://Simulation/Debug/girc_view.gd")
const EnvironmentAdapter = preload("res://Simulation/Scene/scene_layer_environment_adapter.gd")
const Shape = preload("res://Simulation/Scene/scene_shape.gd")
const PoseSource = preload("res://Simulation/Rider/girc/rider_pose_source.gd")

const BUMP_Z: float = -25.0
const BUMP_HEIGHT: float = 0.05
const BUMP_HALF: float = 0.25

var _com_rest_z: float = 0.0
var girc_enabled: bool = true
var girc_tap = null
var girc_view: GircView = null
## Stage 4A seat / pelvis panel (key I). Read only.
var seat_view: SeatView = SeatView.new()
## Null without GIRC or without a rider. The chosen mode survives a scenario reset.
var pose_source = null
var pose_mode: int = 0
var _pose_label: Label = Label.new()


func _ready() -> void:
	girc_enabled = not OS.get_cmdline_user_args().has("--no-girc")
	for arg in OS.get_cmdline_user_args():
		if arg.begins_with("--girc-mode="):
			pose_mode = maxi(PoseSource.MODE_NAMES.find("GIRC_" + arg.substr(12).to_upper()), 0)
	super._ready()
	add_child(seat_view)
	_load_bump()
	paused = true
	_distance = 6.0
	actuator_view.set_shown(false)
	if not girc_enabled:
		return
	girc_view = GircView.new()
	girc_view.source = func(): return girc_tap
	add_child(girc_view)
	var layer := CanvasLayer.new()
	add_child(layer)
	layer.add_child(_pose_label)
	_pose_label.position = Vector2(12, 70)
	_pose_label.add_theme_font_size_override("font_size", 13)
	_hint.text = "[I] seat / pelvis panel  [F9] GIRC panel  [F10] freeze display  [Space] run/pause  [E/Q] gear  [W/S] throttle/brake  [A/D] steer\n[F7] pose mode  [F6] record pose  [O] target skeleton  [R] reset  [H] release grips and feet  [F2] scene editor (bump at 25 m ahead)  [X] engine sound  [-/=] engine volume"


func _build_scenario() -> void:
	super._build_scenario()
	girc_tap = null
	pose_source = null
	if not girc_enabled or assembly == null:
		return
	girc_tap = GircTap.new(assembly, rider)
	pose_source = PoseSource.install(rider) if rider != null else null
	if pose_source != null:
		pose_source.set_mode(pose_mode)
		# One observer, so the pose source and the panel see the same snapshot.
		girc_tap.observer = pose_source.observer
	girc_tap.observer.attach_environment(EnvironmentAdapter.new(assembly, scene_layer))
	world.add_force_provider(girc_tap)  # applies no force
	seat_view.tap = null
	if rider != null:
		seat_view.tap = SeatView.Tap.new(assembly, rider, pose_source)
		world.add_force_provider(seat_view.tap)  # applies no force


## Two wedges back to back: one stationary bump, rising toe at BUMP_Z.
func _load_bump() -> void:
	for wedge in [[BUMP_Z - BUMP_HALF * 0.5, 0.0], [BUMP_Z - BUMP_HALF * 1.5, 180.0]]:
		var o = scene_layer.add_object(Shape.Kind.RAMP, 0.0, wedge[0])
		if o == null:
			return
		o.size = Vector3(2.0, BUMP_HEIGHT, BUMP_HALF)
		o.euler_deg = Vector3(0.0, wedge[1], 0.0)
		scene_layer.rebuild_object(o)


## The legacy tuning panel works on the legacy pose object, not on the mode source.
func _steering_pose():
	return rider.steering_pose if pose_source != null else super._steering_pose()


func _unhandled_input(event: InputEvent) -> void:
	if pose_source != null and event is InputEventKey and event.pressed and not event.echo:
		if event.keycode == KEY_F7:
			pose_mode = (pose_mode + 1) % PoseSource.MODE_NAMES.size()
			pose_source.set_mode(pose_mode)
			return
		if event.keycode == KEY_F8:
			pose_source.set_steering_mode((pose_source.steering_mode + 1) % PoseSource.STEERING_NAMES.size())
			return
		if event.keycode == KEY_F11:
			pose_source.set_longitudinal((pose_source.longitudinal + 1) % PoseSource.LONGITUDINAL_NAMES.size())
			return
		if event.keycode == KEY_I and seat_view != null:
			seat_view.visible = not seat_view.visible
			return
		if event.keycode == KEY_F6:
			if pose_source.recording:
				DirAccess.make_dir_recursive_absolute("user://girc_sessions")
				pose_source.export_csv("user://girc_sessions/pose_%d.csv" % int(Time.get_unix_time_from_system()))
			else:
				pose_source.rows.clear()
			pose_source.recording = not pose_source.recording
			return
	super._unhandled_input(event)


func _process(delta: float) -> void:
	super._process(delta)
	_pose_label.visible = pose_source != null
	if girc_view != null:
		girc_view.live = pose_source != null and pose_source.mode == PoseSource.Mode.GIRC_LIVE
	if pose_source == null:
		return
	var g = pose_source.generator
	var lines := PackedStringArray()
	lines.append("RIDER POSE: %s%s" % [PoseSource.MODE_NAMES[pose_source.mode], "  REC %d" % pose_source.rows.size() if pose_source.recording else ""])
	lines.append("LONGITUDINAL (F11): %s%s" % [PoseSource.LONGITUDINAL_NAMES[pose_source.longitudinal],
		"  (not applied: needs pose GIRC_LIVE)" if pose_source.longitudinal != PoseSource.Longitudinal.OFF and pose_source.mode != PoseSource.Mode.GIRC_LIVE else ""])
	if pose_source.longitudinal != PoseSource.Longitudinal.OFF and pose_source.intent_snapshot.valid:
		var i = pose_source.intent_snapshot
		lines.append("brake request F %.2f R %.2f | lever F %.2f R %.2f | torque limit set %.0f / %.0f, now %.0f / %.0f, measured %.0f / %.0f N m" % [
			i.front_target, i.rear_target, i.front_lever, i.rear_lever, i.front_torque_max, i.rear_torque_max,
			i.front_torque_limit, i.rear_torque_limit, i.front_torque_actual, i.rear_torque_actual])
		var measured = pose_source.observer.state
		lines.append("accel forward %+.2f m/s2 | brace reactive %.2f, anticipated brake %.2f drive %.2f, target %.2f | COM z target %+.3f m" % [
			-measured.linear_accel.z if measured != null and measured.is_valid("linear_accel") else NAN,
			pose_source._combined.get("reactive_brace", NAN), pose_source.anticipator.braking, pose_source.anticipator.driving,
			pose_source._combined.get("combined_brace", NAN), pose_source._combined.get("combined_z", NAN)])
		var a = pose_source.anticipator
		var gen = pose_source.generator
		var com: float = pose_source.rider_com_chassis().z
		var task_z: float = pose_source._combined.get("combined_z", 0.0)
		# The body reference is held from the last moment the task was near neutral.
		if absf(task_z) < 0.002 and absf(gen.value[PoseSource.Generator.P.Z]) < 0.002:
			_com_rest_z = com
		lines.append("forecast: prep %.2f/%.2f | accel ahead %.1f of %.1f (brake) %.1f of %.1f (drive) | lever ahead %.2f/%.2f | trust %.2f | drive %s" % [
			a.preparatory_braking, a.preparatory_driving, a.expected_brake_accel, a.final_brake_accel, a.expected_drive_accel,
			a.final_drive_accel, a.predicted_front_lever, a.predicted_rear_lever, a.trust, "can transmit" if a.drive_capable else "disconnected"])
		# Read left to right: a gap between two neighbours shows which stage is behind.
		lines.append("STAGES com z (mm): task %+.0f -> trajectory %+.0f (rate %+.0f mm/s) -> target pose %+.0f -> body %+.0f" % [
			1000.0 * task_z, 1000.0 * gen.value[PoseSource.Generator.P.Z], 1000.0 * gen.rate[PoseSource.Generator.P.Z],
			1000.0 * gen.planned_com_shift.z, 1000.0 * (com - _com_rest_z)])
	var live_steering: bool = pose_source.steering_mode == PoseSource.SteeringMode.LIVE
	lines.append("STEERING EFFORT: %s%s" % [PoseSource.STEERING_NAMES[pose_source.steering_mode],
		"  (not applied: needs pose GIRC_LIVE)" if live_steering and pose_source.mode != PoseSource.Mode.GIRC_LIVE else ""])
	if pose_source.steering_mode != PoseSource.SteeringMode.DISABLED:
		var effort = pose_source.effort
		var measured: float = 0.0
		for side in ["right", "left"]:
			var grip = rider.grips[side]
			if grip.gripped:
				measured += PoseSource.Estimator.grip_torque_on_bar(grip, pose_source._dt,
					assembly.steering_joint.world_anchor_a(), assembly.steering_joint.world_axis_a())
		lines.append("%s | effort wanted %+.1f measured %+.1f N m | arm offset %+.3f rad%s | lean target %+.3f" % [
			effort.status, effort.effort, measured, pose_source.mapper.offset,
			" LIMITED" if pose_source.mapper.limited else "", effort.lean_target])
	if pose_source.mode != PoseSource.Mode.LEGACY:
		var com: Vector3 = g.planned_com_shift
		lines.append("GIRC %s | planned COM x %+.3f z %+.3f m | lateral authority %.2f | standing readiness %.2f (not executed)" % [
			g.status, com.x, com.z, g.lateral_authority, g.standing_readiness])
		lines.append("joint: GIRC target / actual (rad; ball joints: angle from neutral)")
		for joint_name in rider.controller.actuators:
			var actuator = rider.controller.actuators[joint_name]
			var goal = g.target.joints.get(joint_name)
			actuator.measure()
			var actual = actuator.actual_angle if actuator.is_hinge() else actuator.actual_orientation
			lines.append("%-12s %.3f / %.3f" % [joint_name, goal if actuator.is_hinge() else Quaternion.IDENTITY.angle_to(goal),
				actual if actuator.is_hinge() else Quaternion.IDENTITY.angle_to(actual)])
	_pose_label.text = "\n".join(lines)
