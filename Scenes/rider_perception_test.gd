extends "res://Scenes/motorcycle_test.gd"
## Manual test scene for rider environment perception (Stage 2). The motorcycle scene (same bike, rider, keys and F2 editor) plus an
## obstacle course and an overlay of what RiderHorizonSampler + SceneLayerEnvironmentAdapter report along a MANUAL probe path.
## The rider does not consume any of it yet (RiderSteeringPose.environment_provider is set but never read).
##
## Starts PAUSED. Extra keys: F6 overlay, T freeze / follow the probe path, Z / X bend it left / right, 3 straighten, [ / ] point spacing,
## F8 obstacle encounters (Stage 3B-a), 4 overhead / chase camera, 5 restore the course, 6 push the sliding box (the one deliberate write to a body: a test stimulus).

const Sampler = preload("res://Simulation/Rider/rider_horizon_sampler.gd")
const Trajectory = preload("res://Simulation/Rider/rider_trajectory.gd")
const EnvironmentAdapter = preload("res://Simulation/Scene/scene_layer_environment_adapter.gd")
const PerceptionView = preload("res://Simulation/Debug/rider_perception_view.gd")
const ProbePath = preload("res://Simulation/Debug/perception_probe_path.gd")
const Shape = preload("res://Simulation/Scene/scene_shape.gd")

## Neutral colour for the course, so that object colours are not mistaken for query status colours.
const COURSE_COLOR: Color = Color(0.42, 0.46, 0.55)
const CURVATURE_STEP: float = 0.02
const MAX_CURVATURE: float = 0.2
const SPACINGS: Array = [0.25, 0.5, 1.0]
## [kind, x, z, size, lift]. The bike starts at the origin facing -Z. The last entry is the box that key 6 pushes.
const COURSE: Array = [
	[Shape.Kind.RAMP, 0.0, -8.0, Vector3(2.0, 0.35, 2.5), 0.0],
	[Shape.Kind.BOX, 0.0, -13.0, Vector3(1.5, 0.12, 0.5), 0.0],
	[Shape.Kind.CONE, 0.0, -20.0, Vector3(0.4, 0.7, 0.4), 0.0],
	[Shape.Kind.RAMP, -3.5, -12.0, Vector3(1.6, 0.6, 3.0), 0.0],
	[Shape.Kind.BALL, 3.0, -15.0, Vector3(0.5, 0.5, 0.5), 0.0],
	[Shape.Kind.BOX, 2.5, -10.5, Vector3(0.8, 0.5, 0.8), 0.0],
]
const MotionTap = preload("res://Simulation/Debug/rider_motion_tap.gd")
const PredictionView = preload("res://Simulation/Debug/rider_prediction_view.gd")
const Estimator = preload("res://Simulation/Rider/rider_environment_encounter_estimator.gd")
const EncounterView = preload("res://Simulation/Debug/rider_encounter_view.gd")

var motion_tap = null
var prediction_view: PredictionView = PredictionView.new()
var prediction_visible: bool = true
var estimator: Estimator = Estimator.new()
var encounter_view: EncounterView = EncounterView.new()
var encounters_visible: bool = true
var _estimated_step: int = -1
var sampler: Sampler = Sampler.new()
var probe: Trajectory = Trajectory.new()
var environment_adapter = null
var perception_view: PerceptionView = PerceptionView.new()
var overlay_visible: bool = true
var frozen: bool = false
var curvature: float = 0.0
var spacing: float = 0.5
var _overhead: bool = false
var _panel: Label = Label.new()


func _ready() -> void:
	super._ready()
	add_child(perception_view)
	add_child(prediction_view)
	add_child(encounter_view)
	var layer: CanvasLayer = CanvasLayer.new()
	_panel.position = Vector2(12, 40)
	_panel.add_theme_font_size_override("font_size", 14)
	_panel.add_theme_color_override("font_outline_color", Color.BLACK)
	_panel.add_theme_constant_override("outline_size", 4)
	layer.add_child(_panel)
	add_child(layer)
	_distance = 9.0
	_pitch = -0.45
	actuator_view.set_shown(false)  # [M] shows it again; it covers the panel
	load_course()
	paused = true  # the free motorcycle topples within seconds at a standstill: look around first, then [Space]
	_update_perception()


func _build_scenario() -> void:
	super._build_scenario()
	frozen = false
	environment_adapter = EnvironmentAdapter.new(assembly, scene_layer)
	var pose = _steering_pose()
	if pose != null:
		pose.environment_provider = environment_adapter
	motion_tap = MotionTap.new(assembly)
	world.add_force_provider(motion_tap)  # applies no force; samples the motion once per step
	estimator.reset()
	_estimated_step = -1
	var config = assembly.config
	for pair in [[estimator.front_footprint, config.front_wheel_radius, config.front_wheel_width], [estimator.rear_footprint, config.rear_wheel_radius, config.rear_wheel_width]]:
		pair[0].radius = pair[1]
		pair[0].half_width = pair[2] * 0.5


func load_course() -> void:
	scene_editor.set_active(false)
	scene_layer.clear_objects()
	for item in COURSE:
		var o = scene_layer.add_object(item[0], item[1], item[2])
		if o != null:
			o.size = item[3]
			o.lift = item[4]
			o.color = COURSE_COLOR
			scene_layer.rebuild_object(o)


## Gives the last box a velocity towards the course centre line, to show moving geometry.
func push_box() -> void:
	for i in range(scene_layer.objects.size() - 1, -1, -1):
		var o = scene_layer.objects[i]
		if o.kind == Shape.Kind.BOX and o.body != null:
			o.body.linear_velocity = Vector3(-6.0, 0.0, 0.0)
			return


func _process(delta: float) -> void:
	super._process(delta)
	_update_perception()
	if _overhead and not scene_editor.active and assembly != null:
		# Heading up, centred on the preview ahead rather than on the bike.
		var chassis: Transform3D = _pose(assembly.chassis, 1.0 if paused else world.interpolation_alpha())
		var forward: Vector3 = Vector3(-chassis.basis.z.x, 0.0, -chassis.basis.z.z).normalized()
		_yaw = atan2(-forward.x, -forward.z)
		_target = chassis.origin + forward * 12.0
		_update_camera()


func _update_perception() -> void:
	if world == null or assembly == null or environment_adapter == null:
		return
	var alpha: float = world.interpolation_alpha() if not paused else 1.0
	var chassis: Transform3D = _pose(assembly.chassis, alpha)
	var speed: float = assembly.chassis.linear_velocity.length()
	if not frozen:
		ProbePath.fill(probe, chassis.origin, -chassis.basis.z, curvature, spacing, speed)
	var profile = sampler.sample(environment_adapter, probe)
	perception_view.visible = overlay_visible
	_panel.visible = overlay_visible and not debug_visible  # F3's text occupies the same corner
	_hint.visible = false
	prediction_view.visible = overlay_visible and prediction_visible
	if prediction_view.visible:
		prediction_view.draw(motion_tap)
	_update_encounters()
	encounter_view.visible = overlay_visible and encounters_visible
	if encounter_view.visible:
		encounter_view.draw(estimator, world.simulation_time)
	if not overlay_visible:
		return
	var pose = _steering_pose()
	perception_view.draw(profile, _gaze(pose, chassis, alpha))
	var text: String = "RIDER PERCEPTION (Stage 2)  -  the rider does NOT act on this yet%s\n" % ("   [PAUSED - Space to run]" if paused else "")
	text += "Probe path: MANUAL test input, not a prediction. %s, curvature %+.2f 1/m, spacing %.2f m, times at %.1f m/s%s\n\n" % [
		"FROZEN" if frozen else "follows bike", curvature, spacing, ProbePath.time_speed(speed), " (nominal)" if speed < ProbePath.NOMINAL_SPEED else ""]
	text += PerceptionView.report(profile)
	if pose != null and not pose.observer.snapshot.valid:
		text += "\nRider self-sensing: no simulation step yet ([N] or [Space])\n"
	elif pose != null:
		var s = pose.observer.snapshot
		text += "\nWhat the rider DOES sense today (RiderStateSnapshot, its own machine only):\n"
		text += "  speed %.1f m/s, lean %+.1f deg (%+.1f deg/s), accel long. %+.1f m/s2, %s, feet on pegs %d\n" % [s.speed, rad_to_deg(s.lean),
			rad_to_deg(s.lean_rate), s.inertial_accel.z, "AIRBORNE" if s.airborne else "on ground", s.feet_attached]
		text += "  commands: throttle %.2f, brake %.2f, steering %+.2f; gaze %+.1f deg (white line, + left)\n" % [s.throttle, s.brake, s.steering, rad_to_deg(pose.gaze_yaw)]
	text += "\ngreen VALID  orange UNCERTAIN (movable or moving)  magenta UNSUPPORTED (ball, cone)  grey NO_SURFACE  red INVALID  yellow surface change\n"
	text += "[F6] overlay  [T] freeze path  [Z/X] bend  [3] straight  [ [ / ] ] spacing  [4] camera  [5] course  [6] push box\n"
	text += "[W/S] throttle/brake  [A/D] steer  [Space] pause  [N] step  [R] reset  [F2] scene editor  [F3] physics debug"
	if prediction_visible:
		text += "\n\n" + _prediction_report()
	if encounters_visible:
		text += "\n\n" + _encounter_report()
	_panel.text = text


## Once per new 10 Hz prediction of the motion tap. Read only.
func _update_encounters() -> void:
	if motion_tap.predictions.is_empty() or motion_tap.predictions.back().step == _estimated_step:
		return
	_estimated_step = motion_tap.predictions.back().step
	var observed: float = world.simulation_time - (motion_tap.steps - 1 - _estimated_step) * world.config.fixed_timestep
	for pair in [[assembly.front_wheel_contact, estimator.front_footprint], [assembly.rear_wheel_contact, estimator.rear_footprint]]:
		if pair[0] != null and pair[0].has_method("max_penetration") and pair[0].is_touching():
			pair[1].deflection = pair[0].max_penetration()
	estimator.update(environment_adapter, motion_tap.predictor.prediction, observed, observed)


func _encounter_report() -> String:
	var names: Array = ["UNKNOWN (not certified clear)", "clear along the predicted path", "obstacles ahead"]
	var text: String = "[F8] ENCOUNTERS (Stage 3B-a): %s\n" % names[estimator.status_at(world.simulation_time)]
	for e in estimator.events:
		text += "#%d %s  front %s  rear %s  height %.3f m%s\n" % [e.id, "KNOWN" if e.status == 0 else "UNKNOWN",
			_in(e.front), _in(e.rear), e.height, "" if e.reasons.is_empty() else "  (" + ", ".join(e.reasons) + ")"]
	return text


func _in(wheel) -> String:
	if not wheel.present:
		return "-"
	return "passed" if wheel.held else ("%.2f s" % (wheel.entry_time - world.simulation_time) if wheel.entry_time >= 0.0 else "beyond path")


func _prediction_report() -> String:
	var p = motion_tap.predictor.prediction
	var text: String = "[F7] PREDICTION (Stage 3A): cyan rear, pink front (live, fainter = less confident; dim = the older one judged);\n"
	text += "actual since then: lime rear, yellow front.  "
	if not p.is_usable():
		var reasons: Array = ["", "invalid state", "too slow", "airborne", "fallen", "sliding"]
		return text + "NOT VALID: %s" % reasons[p.validity]
	text += "VALID, horizon %.1f s, %s\n" % [p.horizon, "measured acceleration" if p.acceleration_used else "constant speed assumed"]
	text += "confidence at 0.5 / 1 / 2 s: %.2f / %.2f / %.2f\n" % [p.confidence_at(0.5), p.confidence_at(1.0), p.confidence_at(2.0)]
	var old: Dictionary = motion_tap.judged()
	text += "error of the older prediction (rear / front, m):"
	for h in [0.5, 1.0, 2.0]:
		var e: Dictionary = motion_tap.errors(old, h, world.config.fixed_timestep)
		text += "  %.1f s %s" % [h, "-" if e.is_empty() else "%.2f / %.2f" % [e.rear, e.front]]
	return text


## Where the current rider looks (its planner's gaze yaw from the bike heading), from the head.
func _gaze(pose, chassis: Transform3D, alpha: float) -> Array:
	if pose == null or rider == null or not rider.bodies.has("head"):
		return []
	var forward: Vector3 = -chassis.basis.z
	forward.y = 0.0
	if forward.length_squared() < 1.0e-8:
		return []
	return [_pose(rider.bodies["head"], alpha).origin, forward.normalized().rotated(Vector3.UP, pose.gaze_yaw)]


func _unhandled_input(event: InputEvent) -> void:
	if event is InputEventKey and event.pressed and not event.echo:
		match event.keycode:
			KEY_F6:
				overlay_visible = not overlay_visible
			KEY_F7:
				prediction_visible = not prediction_visible
			KEY_F8:
				encounters_visible = not encounters_visible
			KEY_T:
				frozen = not frozen
			KEY_Z:
				curvature = minf(curvature + CURVATURE_STEP, MAX_CURVATURE)
				frozen = false
			KEY_X:
				curvature = maxf(curvature - CURVATURE_STEP, -MAX_CURVATURE)
				frozen = false
			KEY_3:
				curvature = 0.0
				frozen = false
			KEY_BRACKETLEFT, KEY_BRACKETRIGHT:
				var step: int = -1 if event.keycode == KEY_BRACKETLEFT else 1
				spacing = SPACINGS[clampi(SPACINGS.find(spacing) + step, 0, SPACINGS.size() - 1)]
				frozen = false
			KEY_4:
				_overhead = not _overhead
				_yaw = 0.0 if _overhead else 0.9
				_pitch = -1.45 if _overhead else -0.45
				_distance = 24.0 if _overhead else 9.0
				_update_camera()
			KEY_5:
				load_course()
			KEY_6:
				push_box()
			_:
				super._unhandled_input(event)
		return
	super._unhandled_input(event)
