extends Node3D
## M2.4.2 demonstration: the motorcycle assembly (six rigid bodies, four free hinges, the fork's prismatic joint with a spring-damper
## and finite travel, the rear spring-damper) under GRAVITY on a flat static ground plane (y = 0), built by MotorcycleBuilder from the
## ILLUSTRATIVE prototype parameters (not a real motorcycle) with MotorcyclePrototype.config_with_patches() (M2.5.3 Stage D). Each wheel touches
## the plane through ONE distributed finite-width contact patch (TirePatchNormalSupport): the sole owner of the wheel's normal support, tangential
## tyre response (simple slip / friction-ellipse / rolling-resistance model) and rolling resistance. Patch parameters are illustrative.
## Tyre values are illustrative prototype parameters, NOT measured tyre data. Nothing is positioned by hand: the scene only advances the
## world with the fixed-step accumulator and renders PUBLISHED state; it never writes physical state.
##
## PHYSICAL MODEL vs USER INPUT (M2.5.2). The physical model is everything the world integrates by itself: bodies, joints, suspension, the
## tyre contacts and the PHYSICAL COLLISION BOXES of the four structural bodies (chassis, steering assembly, fork slider, swingarm), which
## touch the ground through eight corner contacts each (generic ContactConstraint); the wheels have none (the tyre contact is their only
## ground contact). The only input is the basic direct control component (MotorcycleControls, a force provider evaluated at every fixed
## step) that this scene feeds with normalized inputs read from the keyboard: W / Up throttle (opens the engine; ramped like a wrist), Left Shift clutch lever (hold = pulled in; Ctrl while releasing = slow feathered release, otherwise a fast dump), E / Q gear up / down (N-1-2-...-6), S / Down
## brake (opposing torque on both wheels), A / Left and D / Right steering (lean target of the rider, who counter-steers through the grips;
## zero input = ride upright). It has a simplified powertrain (engine, clutch, gearbox, final drive: MotorcycleDrivetrain) and no brake system model. It also carries the simplified
## rider (M3, built by RiderBuilder; section below): the rider acts through joint torques only, and balances and steers by moving (RiderSteeringPose);
## it operates no other control.
##
## NOT a ride and NOT a complete tyre model: the rider holds a posture, it does not ride. The lean PID balances only through steering torque (counter-steering) and needs
## forward speed (tyre side force); at standstill or very low speed the machine can still fall, onto its structural boxes, which can touch the
## ground. That is expected behaviour, not a defect.
##
## Visuals: each simulated body is drawn with a pre-baked Yamaha R1 model mesh (Assets/Models/YamahaR1/<body>.obj, already expressed in
## that body's COM frame, so no mesh offset or scale; see Tools/r1_visual_prep). Presentation only: the physical model, the collision boxes
## and the tyre contacts are unchanged. The grid floor (1 m / 10 m lines, red X axis, blue Z axis) draws the ground plane. Contact markers (spheres at
## each wheel's lowest point, derived from the published pose): GREEN = touching (|gap| < 0.1 mm or penetrating), ORANGE = separated.
## Overlay: magenta/cyan crosses are the two anchors of each constraint (hinges and contacts). The label lists, per tyre, the signed gap,
## the normal load (last step's normal impulse / dt, read-only), the tyre slips, the longitudinal and lateral tyre force, the
## friction-ellipse utilisation and the rolling-resistance moment, and the number of active box-ground corner contacts per body.
## Keys: W/Up throttle, Left Shift clutch (Ctrl: slow release), E/Q gear up/down, S/Down brake, A/Left steer left, D/Right steer right, Space pause/resume, N single step (paused), R reset,
## F3 show / hide the debug UI (text, axes, COM, anchors, markers, G wireframe, P patch view; all hidden by default), F4 front-wheel calibration panel (hidden by default; see FrontWheelCalibration), F5 customization panel (hides the mirrors, the tail fender with its turn signals
## and the license plate; all three hidden by default), L local axes, C COM markers, J anchors, O rider target-pose skeleton (off by default), G wireframe (off by default): the PHYSICAL collision boxes (the same MotorcycleCollisionBox objects that generate the
## box-ground contacts) in white, plus the finite-width tyre surfaces (front green, rear violet; geometry only, no wheel box), P contact-patch samples
## (candidates dim, active bright; front cyan, rear orange), mouse drag orbit, wheel zoom. The orbit pivot follows the drawn chassis.

const TireGeometry = preload("res://Simulation/Motorcycle/tire_geometry.gd")
const SimWorld = preload("res://Simulation/Core/sim_world.gd")
const SimBodyState = preload("res://Simulation/Core/sim_body_state.gd")
const MotorcycleBuilder = preload("res://Simulation/Motorcycle/motorcycle_builder.gd")
const MotorcyclePrototype = preload("res://Simulation/Motorcycle/motorcycle_prototype.gd")
const WheelGroundContact = preload("res://Simulation/Motorcycle/wheel_ground_contact.gd")
const SimulationRenderer = preload("res://Simulation/Presentation/simulation_renderer.gd")
const SimulationDebug = preload("res://Simulation/Debug/simulation_debug.gd")
const TireModel = preload("res://Simulation/Motorcycle/tire_model.gd")
const GeometryWireframe = preload("res://Simulation/Debug/geometry_wireframe.gd")
const TirePatchDebug = preload("res://Simulation/Debug/tire_patch_debug.gd")
const TargetPoseSkeleton = preload("res://Simulation/Debug/target_pose_skeleton.gd")
const GridFloor = preload("res://Simulation/Presentation/grid_floor.gd")
const FrontWheelCalibration = preload("res://Simulation/Motorcycle/front_wheel_calibration.gd")
const DraggablePanel = preload("res://Scenes/Ui/draggable_panel.gd")
const SceneLayer = preload("res://Simulation/Scene/scene_layer.gd")
const SceneEditor = preload("res://Scenes/scene_editor.gd")
const RiderBuilder = preload("res://Simulation/Rider/rider_builder.gd")
const RiderSpec = preload("res://Simulation/Rider/rider_spec.gd")
const RiderMeshVisual = preload("res://Simulation/Presentation/rider_mesh_visual.gd")
const EngineAudio = preload("res://Simulation/Presentation/Audio/motorcycle_engine_audio.gd")
## [-] / [=] step of the engine audio gain.
const AUDIO_GAIN_STEP: float = 0.1
## [U] rider presentation: model only, primitives only, both overlaid, both side by side.
const RIDER_VIEWS: Array = ["model", "primitives", "overlay", "side by side"]
const MODEL_DIR: String = "res://Assets/Models/YamahaR1/"
## Cap on fixed steps per rendered frame (scene only; SimConfig default stays 10). 2 steps = real time at 60 fps (2 x 1/120 s). When a step costs more
## than the machine can afford, the frame costs at most this many steps and the simulation runs in slow motion (the excess time is dropped,
## see SimWorld.dropped_time) instead of the frame time growing ~10x. Physics per step is unchanged. Raise it for real-time catch-up on fast machines.
const MAX_STEPS_PER_FRAME: int = 2
## Optional visual parts of the chassis (F5 panel): [key, checkbox label, model file in MODEL_DIR]. Each is split out of chassis.obj by
## Tools/r1_visual_prep/split_chassis_parts.py, stays in the chassis COM frame, and is drawn as its own proxy on the chassis body.
## Presentation only: the physical model and the collision boxes do not change. Every part is hidden by default.
const CUSTOM_PARTS: Array = [
	["mirrors", "Hide mirrors", "chassis_mirrors"],
	["tail", "Hide tail fender and turn signals", "chassis_tail"],
	["plate", "Hide license plate", "chassis_plate"],
]

## Independent brake keys: V = front brake only, B = rear brake only (S / Down, in inputs_from_keys, applies both). Returns (front, rear).
static func brake_keys(is_down: Callable) -> Vector2:
	return Vector2(1.0 if is_down.call(KEY_V) else 0.0, 1.0 if is_down.call(KEY_B) else 0.0)


## Keyboard state -> normalized control inputs (throttle, brake, steering). Pure function of the pressed keys so it can be tested; physics code
## never polls the keyboard. `is_down` is a Callable(int keycode) -> bool. Steering: +1 = steer LEFT (the positive steering-hinge angle).
static func inputs_from_keys(is_down: Callable) -> Vector3:
	var throttle: float = 1.0 if (is_down.call(KEY_W) or is_down.call(KEY_UP)) else 0.0
	var brake: float = 1.0 if (is_down.call(KEY_S) or is_down.call(KEY_DOWN)) else 0.0
	var steering: float = 0.0
	if is_down.call(KEY_A) or is_down.call(KEY_LEFT):
		steering += 1.0
	if is_down.call(KEY_D) or is_down.call(KEY_RIGHT):
		steering -= 1.0
	return Vector3(throttle, brake, steering)


## Clutch lever target from the keys: Left Shift pulls the lever in (1), otherwise released (0).
static func clutch_target_from_keys(is_down: Callable) -> float:
	return 1.0 if is_down.call(KEY_SHIFT) else 0.0


## Moves `current` toward `target` by at most rate_up (increasing) or rate_down (decreasing) per second. Pure; the result stays between the two.
static func ramp_toward(current: float, target: float, rate_up: float, rate_down: float, dt: float) -> float:
	if target > current:
		return minf(target, current + rate_up * dt)
	return maxf(target, current - rate_down * dt)


var world: SimWorld
var assembly = null
## The simplified rider (M3: the Stage 1 ragdoll with the Stage 2 active joint-space posture controller, RiderSpec.active_control = true by default; [K] toggles the
## controller), built on the motorcycle in _build_scenario; null when it could not be built.
var rider = null
const ActuatorDebug = preload("res://Simulation/Debug/actuator_debug.gd")
var actuator_view: ActuatorDebug = ActuatorDebug.new()
## Elbow muscle switches ([1] left, [2] right); kept across [R].
var elbow_muscle: Dictionary = {"elbow_l": false, "elbow_r": false}
var renderer: SimulationRenderer = SimulationRenderer.new()
var debug_overlay: SimulationDebug = SimulationDebug.new()
var wireframe: GeometryWireframe = GeometryWireframe.new()
var pose_skeleton: TargetPoseSkeleton = TargetPoseSkeleton.new()
var _pose_skeleton_wanted: bool = false
var patch_view: TirePatchDebug = TirePatchDebug.new()
var paused: bool = false
## Procedural engine sound (presentation only; [X] on / off, [-] / [=] gain). Survives R.
var engine_audio: EngineAudio = EngineAudio.new()
## Throttle and clutch levers as the rider's hand moves them (the keyboard only gives targets): see ramp_toward().
var _throttle_lever: float = 0.0
var _clutch_lever: float = 0.0
const THROTTLE_RATE_UP: float = 2.5
const THROTTLE_RATE_DOWN: float = 8.0
const CLUTCH_RATE_PULL: float = 12.0
const CLUTCH_RATE_DUMP: float = 10.0
const CLUTCH_RATE_FEATHER: float = 1.0

var _camera: Camera3D = Camera3D.new()
var _yaw: float = 0.9
var _pitch: float = -0.2
var _distance: float = 3.6
var _target: Vector3 = Vector3(0.0, 0.6, 0.0)
## Orbit pivot offset above the chassis COM (m). The camera pivot is the interpolated chassis position, re-evaluated every render frame.
const CAMERA_PIVOT_OFFSET: Vector3 = Vector3(0.0, 0.15, 0.0)
## Debug UI (text, axes, COM, anchors, wireframe, contact-patch view, contact markers): hidden until F3. The wireframe's own G state and the patch view's own P state are remembered while hidden.
var debug_visible: bool = false
var _wireframe_wanted: bool = false
var _patch_view_wanted: bool = false
var _hint: Label = Label.new()
## Visual-only reference grid on y = 0 (not part of the simulation, survives R).
var grid_floor: GridFloor = GridFloor.new()
var _label: Label = Label.new()
var _markers: Array = []
## Front-wheel calibration (F4 panel): forward offset (m) of the simulated front wheel in use, and the value last saved. The slider rebuilds
## the scenario (like R) because the offset changes the initial geometry; Save Changes persists it (FrontWheelCalibration.save_offset).
var _front_wheel_offset: float = 0.0
var _saved_offset: float = 0.0
var _calibration_panel: PanelContainer = PanelContainer.new()
var _offset_slider: HSlider = HSlider.new()
var _offset_label: Label = Label.new()
## Customization (F5 panel): part key -> true while that part is hidden (all hidden by default), the part's visual proxies (rebuilt with the
## scenario, so the state is re-applied after every build) and the panel.
var _part_hidden: Dictionary = {}
var _part_proxies: Dictionary = {}
var _customization_panel: DraggablePanel = DraggablePanel.new()
## Scene objects (ramps, boxes, balls, cones) and their editor (F2). The layer is re-attached to every rebuilt world (R keeps the placed objects).
var scene_layer = SceneLayer.new()
var scene_editor = SceneEditor.new()
## Drive settings (F5 panel): [key, label, min, max, step, unit]. Angles in degrees, rates in deg/s. All are properties of the controls spec.
const DRIVE_SLIDERS: Array = [
	["max_lean", "Lean requested at full steering", 5.0, 45.0, 1.0, "deg"],
	["lean_rate", "Lean target application rate", 5.0, 360.0, 5.0, "deg/s"],
	["front_brake_torque", "Front brake torque limit at full lever", 0.0, 600.0, 10.0, "N·m"],
	["front_brake_ramp", "Front brake lever application time", 0.0, 1.5, 0.05, "s"],
	["rear_brake_torque", "Rear brake torque limit at full lever", 0.0, 400.0, 10.0, "N·m"],
	["rear_brake_ramp", "Rear brake lever application time", 0.0, 1.5, 0.05, "s"],
]
## F5 subsections of the drive settings: [title, slider keys, explanation].
const DRIVE_SECTIONS: Array = [
	["Steering", ["max_lean", "lean_rate"], ""],
	["Braking — Front", ["front_brake_torque", "front_brake_ramp"], ""],
	["Braking — Rear", ["rear_brake_torque", "rear_brake_ramp"],
		"Torque limit: the most the axle brake can apply at 100 % lever. It is not a braking force or a deceleration; those depend on the wheel, tyre and grip.\nApplication time: how long the lever takes from 0 to 100 %. The same rate also governs release. 0 = instant."],
]
## Rider pose settings: [property of RiderSteeringPose, label, min, max, step, unit, UI units per property unit]. A heading is [title].
const RIDER_SLIDERS: Array = [
	["Direction changes"],
	["reversal_rate_scale", "Reversal speed", 1.0, 4.0, 0.25, "x", 1.0],
	["Counter-balance and hang-off"],
	["style_up_speed", "Hang off above", 2.0, 30.0, 0.5, "m/s", 1.0],
	["style_down_speed", "Counter-balance below", 1.0, 30.0, 0.5, "m/s", 1.0],
	["style_time", "Style change time", 0.2, 2.0, 0.1, "s", 1.0],
	["turn_pelvis_shift", "Hang-off pelvis shift", 0.0, 120.0, 5.0, "mm", 1000.0],
	["counter_pelvis_shift", "Counter-balance pelvis shift", 0.0, 150.0, 5.0, "mm", 1000.0],
	["Lift off the seat"],
	["lift_height", "Lift height", 0.0, 70.0, 5.0, "mm", 1000.0],
	["lift_stiffness", "Extra leg stiffness while lifted", 0.0, 3.0, 0.25, "x", 1.0],
	["lift_start", "Lift when pelvis is off by", 10.0, 100.0, 5.0, "mm", 1000.0],
	["lift_stop", "Close enough to sit", 5.0, 80.0, 5.0, "mm", 1000.0],
	["lift_sit_dwell", "Time close before sitting", 0.0, 2.0, 0.05, "s", 1.0],
	["lift_rise_time", "Rise time", 0.1, 1.0, 0.05, "s", 1.0],
	["lift_settle_time", "Settle time", 0.1, 1.0, 0.05, "s", 1.0],
	["Head and trunk"],
	["gaze_preview_time", "Gaze look-ahead time", 0.0, 3.0, 0.1, "s", 1.0],
	["gaze_max_yaw", "Gaze max head turn", 0.0, 50.0, 1.0, "deg", 57.29578],
	["upright_torso_extension", "Sit-up when slow", 0.0, 25.0, 1.0, "deg", 57.29578],
]
var _drive_values: Dictionary = {}
var _drive_sliders: Dictionary = {}
var _drive_labels: Dictionary = {}
var _rider_values: Dictionary = {}
var _rider_sliders: Dictionary = {}
var _rider_labels: Dictionary = {}
var _lift_check: CheckBox = CheckBox.new()
var _rider_status: Label = Label.new()
## Suspension sliders (F5 panel, runtime): [key, label, min, max, step, unit]. Preload = static pre-compression of the spring in mm
## (front: rest displacement; rear: rest length above the reference length). Damping maxima keep c dt / mu < 2 at the fixed 1/120 s step.
const SUSP_SLIDERS: Array = [
	["f_k", "Front spring rate", 2000.0, 30000.0, 500.0, "N/m"],
	["f_pre", "Front preload", 0.0, 40.0, 1.0, "mm"],
	["f_comp", "Front compression damping", 0.0, 1000.0, 10.0, "N s/m"],
	["f_reb", "Front rebound damping", 0.0, 1000.0, 10.0, "N s/m"],
	["r_k", "Rear spring rate", 5000.0, 80000.0, 1000.0, "N/m"],
	["r_pre", "Rear preload", 0.0, 40.0, 1.0, "mm"],
	["r_comp", "Rear compression damping", 0.0, 2000.0, 20.0, "N s/m"],
	["r_reb", "Rear rebound damping", 0.0, 2000.0, 20.0, "N s/m"],
]
var _susp_values: Dictionary = {}
var _susp_sliders: Dictionary = {}
var _susp_labels: Dictionary = {}
## Rear spring free length at zero preload (the reference length), captured from each freshly built assembly.
var _rear_base_rest: float = 0.0

var rider_view: int = 0
var rider_mesh = null  # RiderMeshVisual, null when there is no rider or the model cannot be loaded
var _rider_proxies: Array = []


func _ready() -> void:
	add_child(renderer)
	add_child(debug_overlay)
	add_child(wireframe)
	add_child(pose_skeleton)
	add_child(patch_view)
	add_child(actuator_view)
	add_child(_camera)
	add_child(grid_floor)
	add_child(engine_audio)
	var light: DirectionalLight3D = DirectionalLight3D.new()
	light.rotation_degrees = Vector3(-50, -30, 0)
	add_child(light)
	var env: WorldEnvironment = WorldEnvironment.new()
	env.environment = Environment.new()
	env.environment.background_mode = Environment.BG_COLOR
	env.environment.background_color = Color(0.12, 0.13, 0.16)
	env.environment.ambient_light_source = Environment.AMBIENT_SOURCE_COLOR
	env.environment.ambient_light_color = Color(0.6, 0.6, 0.65)
	add_child(env)
	var layer: CanvasLayer = CanvasLayer.new()
	_label.position = Vector2(12, 8)
	layer.add_child(_label)
	_hint.position = Vector2(12, 8)
	_hint.text = "[1] left elbow muscle  [2] right elbow muscle  [M] actuator view  [U] rider model / primitives / overlay / side by side  [F3] debug info  [F4] wheel calibration  [F5] customize  [F2] scene editor  [X] engine sound  [-/=] engine volume"
	layer.add_child(_hint)
	_build_calibration_panel(layer)
	_build_customization_panel(layer)
	scene_editor.setup(scene_layer, self, _camera, layer)
	add_child(scene_editor)
	add_child(layer)
	_saved_offset = FrontWheelCalibration.load_offset()
	_front_wheel_offset = _saved_offset
	_offset_slider.set_value_no_signal(_front_wheel_offset)
	_update_offset_label()
	_build_scenario()
	_update_camera()
	_apply_debug_visibility()


func _build_scenario() -> void:
	renderer.clear()
	engine_audio.reset()
	_throttle_lever = 0.0
	_clutch_lever = 0.0
	for marker in _markers:
		marker.queue_free()
	_markers.clear()
	world = SimWorld.new()  # default SimConfig: gravity (0, -9.81, 0)
	world.config.max_steps_per_frame = MAX_STEPS_PER_FRAME
	# M2.5.3 Stage D: the wheels carry one distributed contact patch each (illustrative tread sections and patch parameters of the prototype);
	# the tyre surfaces are drawn by the G wireframe, the patches' candidate / active samples by the P view.
	var config = MotorcyclePrototype.config_with_patches()
	FrontWheelCalibration.apply(config, _front_wheel_offset)  # moves front wheel + axle + fork slider together; handlebars untouched
	_apply_drive_values_to_config(config)
	assembly = MotorcycleBuilder.build(config, world)
	if assembly != null and assembly.rear_suspension != null:
		_rear_base_rest = assembly.rear_suspension.rest_length
		_push_susp_live()  # re-apply the suspension tuning to the fresh providers before the first step
	if assembly == null:
		push_error("motorcycle_test: the assembly could not be built.")
		return
	renderer.world = world
	debug_overlay.world = world
	wireframe.setup(assembly)
	patch_view.setup(assembly)

	_add_model(assembly.chassis, "chassis")
	_part_proxies.clear()
	for part in CUSTOM_PARTS:
		_part_proxies[part[0]] = _add_model(assembly.chassis, part[2])
	_add_model(assembly.steering, "steering")
	_add_model(assembly.swingarm, "swingarm")
	_add_model(assembly.fork_slider, "fork_slider")
	_add_model(assembly.front_wheel, "front_wheel")
	_add_model(assembly.rear_wheel, "rear_wheel")
	var rider_spec = RiderSpec.new()
	var actuator_config = load("res://Simulation/Rider/rider_actuator_config.gd").new()
	actuator_config.experimental_muscle_elbow_l = elbow_muscle["elbow_l"]
	actuator_config.experimental_muscle_elbow_r = elbow_muscle["elbow_r"]
	rider_spec.actuator_config = actuator_config
	rider = RiderBuilder.build(assembly, rider_spec)  # push_error + null on failure: the motorcycle then simply has no rider
	_add_rider_visuals()
	_apply_rider_values()
	pose_skeleton.setup(rider)
	scene_layer.attach(world, assembly, renderer)  # scene objects: re-created in the fresh world (after renderer.clear())

	# Ground plane: drawn by grid_floor (an unbounded-looking grid on y = 0, built once in _ready); the physical plane is unchanged.
	for k in 2:
		var marker: MeshInstance3D = MeshInstance3D.new()
		var sphere: SphereMesh = SphereMesh.new()
		sphere.radius = 0.03
		sphere.height = 0.06
		marker.mesh = sphere
		marker.material_override = StandardMaterial3D.new()
		add_child(marker)
		_markers.append(marker)
	_apply_part_visibility()
	_apply_debug_visibility()


## Rider presentation (primitive meshes in each segment frame, +Y along the segment) and a one-line status. Presentation only.
func _add_rider_visuals() -> void:
	if rider_mesh != null:
		rider_mesh.queue_free()
		rider_mesh = null
	_rider_proxies.clear()
	if rider == null:
		return
	var clothes: Color = Color(0.15, 0.15, 0.18)
	for body_name in RiderSpec.BODY_NAMES:
		var segment: Dictionary = RiderSpec.SEGMENTS[RiderSpec.segment_of(body_name)]
		var mesh: Mesh
		var color: Color = clothes
		match segment.visual:
			"capsule":
				var capsule: CapsuleMesh = CapsuleMesh.new()
				capsule.radius = segment.size.x * 0.5
				capsule.height = maxf(segment.size.y, segment.size.x * 2.0)
				mesh = capsule
			"sphere":
				var ball: SphereMesh = SphereMesh.new()
				ball.radius = segment.size.x * 0.5
				ball.height = segment.size.y
				mesh = ball
				color = Color(0.85, 0.2, 0.15)  # helmet
			_:
				var box: BoxMesh = BoxMesh.new()
				box.size = segment.size
				mesh = box
		if body_name == "torso":
			color = Color(0.6, 0.1, 0.1)
		renderer.add_mesh(rider.bodies[body_name], mesh, color)
		_rider_proxies.append(renderer.proxies.back())
	var visual = RiderMeshVisual.new()
	add_child(visual)
	if visual.setup(rider):
		rider_mesh = visual
	else:
		visual.queue_free()
	_apply_rider_view()


func _apply_rider_view() -> void:
	for proxy in _rider_proxies:
		proxy.visible = rider_mesh == null or rider_view != 0
	if rider_mesh != null:
		rider_mesh.visible = rider_view != 1
		rider_mesh.update_view(1.0)


func _rider_report() -> String:
	if rider == null:
		return "RIDER: none (could not be built)"
	var active_text: String = ("\n" + rider.controller.status_line() + "  [K] toggle active control") if rider.controller != null else "\nPASSIVE RIDER (no controller)"
	return "RIDER: %.0f kg, %d bodies, hands gripped %d/2 (grip force right %.0f N, left %.0f N, limit %.0f N), feet on pegs %d/2 (%.0f / %.0f N), %d rider contacts active, worst joint anchor error %.1f mm  [H] release hands + feet" % [
		rider.total_mass(), rider.bodies.size(), rider.hands_gripped(), rider.grips["right"].last_force, rider.grips["left"].last_force,
		rider.spec.grip_max_force, rider.feet_attached(), rider.foot_grips["right"].last_force, rider.foot_grips["left"].last_force, rider.active_contact_count(), rider.max_anchor_error() * 1000.0] + active_text


## Draws one body with its baked R1 model mesh (same COM frame as the body, so identity offset). Presentation only.
## Returns the proxy that was created (null when the model could not be loaded) so optional parts can be shown / hidden.
func _add_model(body, model_name: String):
	var path: String = MODEL_DIR + model_name + ".obj"
	var mesh: Mesh = load(path) as Mesh
	if mesh == null:
		push_error("motorcycle_test: could not load the visual model '%s'." % path)
		return null
	renderer.add_model(body, mesh)
	return renderer.proxies.back()


func _process(delta: float) -> void:
	if world == null or assembly == null:
		return
	if not paused:
		_apply_keyboard()
		world.advance(delta)
	engine_audio.update(assembly.controls.drivetrain if assembly.controls != null else null, paused)
	var alpha: float = world.interpolation_alpha() if not paused else 1.0
	renderer.render(alpha)
	if rider_mesh != null:
		rider_mesh.offset = _pose(assembly.chassis, alpha).basis.x * 1.2 if rider_view == 3 else Vector3.ZERO
		rider_mesh.update_view(alpha)
	if _customization_panel.visible:
		_update_rider_status()
	debug_overlay.update_overlay(alpha)
	wireframe.update_wireframe(alpha)
	patch_view.update_patch_view(alpha)
	pose_skeleton.update_view(alpha)
	actuator_view.update_view(rider, alpha)
	_update_contact_markers(alpha)
	# Camera: pivot on the chassis pose the renderer draws this frame (same interpolated state and alpha), so it never lags behind.
	if scene_editor.active:
		scene_editor.update_camera(delta)
	else:
		_target = _pose(assembly.chassis, alpha).origin + CAMERA_PIVOT_OFFSET
		_update_camera()
	_label.text = "%s\n%s\n%s\n%s\n%s\n%s\n[W/Up] throttle  [Shift] clutch (hold; release = dump, Ctrl+release = feather)  [E/Q] gear up/down  [S/Down] both brakes  [V] front brake  [B] rear brake  [A/Left] steer left  [D/Right] steer right  [F3] hide debug  [Space] pause/resume  [N] step (paused)  [R] reset\n[L] local axes  [C] COM  [J] anchors  [G] collision-box + tyre wireframe: %s  [P] contact-patch samples (candidates dim, active bright, tick length = relative normal support; front cyan, rear orange): %s  [O] rider target pose (yellow) vs physical (white): %s\nPOWERTRAIN: %s\nCONTROLS (direct inputs): throttle %.2f, brake %.2f (levers front %.2f / rear %.2f, up to %.0f / %.0f N m front / rear, friction on the axle hinges), steering command %+.2f (read by the rider, who steers through the grips; 0 = ride upright: lean target %+.1f deg, lean %+.1f deg, wanted bar angle %+.1f deg).\nPhysical model: gravity, free hinges, suspension, tyre contacts on the wheels, box-ground contacts on the four structural bodies. Only the rider balances the motorcycle.\nGreen marker = touching (patched wheel: aggregate physical patch contact), orange = separated (patched wheel: no physical contact; the marker is then the finite-width geometric lowest point)." % [
		"PAUSED" if paused else "running", debug_overlay.build_report(), _joint_report(), _fork_report(), _contact_report(), _box_contact_report(),
		"ON" if wireframe.enabled else "off", "ON" if patch_view.enabled else "off", "ON" if pose_skeleton.enabled else "off", _powertrain_report(), assembly.controls.throttle, assembly.controls.brake,
		assembly.controls.front_lever, assembly.controls.rear_lever, assembly.controls.spec.max_front_brake_torque, assembly.controls.spec.max_rear_brake_torque, assembly.controls.steering,
		rad_to_deg(rider.steering_pose.lean_target) if rider != null and rider.steering_pose != null else 0.0, rad_to_deg(assembly.controls.last_lean),
		rad_to_deg(rider.steering_pose.wanted_bar_angle) if rider != null and rider.steering_pose != null else 0.0]
	_label.text += "\n" + _rider_report()


## Translates the keyboard into the control inputs (zero when nothing is pressed). Called once per frame; the control component reads the
## latest inputs at every fixed step.
func _apply_keyboard() -> void:
	if assembly == null or assembly.controls == null:
		return
	var is_down: Callable = func(keycode: int) -> bool: return Input.is_key_pressed(keycode)
	var inputs: Vector3 = inputs_from_keys(is_down)
	var dt: float = get_process_delta_time()
	_throttle_lever = ramp_toward(_throttle_lever, inputs.x, THROTTLE_RATE_UP, THROTTLE_RATE_DOWN, dt)
	var release_rate: float = CLUTCH_RATE_FEATHER if Input.is_key_pressed(KEY_CTRL) else CLUTCH_RATE_DUMP
	_clutch_lever = ramp_toward(_clutch_lever, clutch_target_from_keys(is_down), CLUTCH_RATE_PULL, release_rate, dt)
	var brakes: Vector2 = brake_keys(is_down)
	assembly.controls.set_throttle_request(inputs.x, THROTTLE_RATE_UP, THROTTLE_RATE_DOWN)
	assembly.controls.set_inputs(_throttle_lever, inputs.y, inputs.z, _clutch_lever, brakes.x, brakes.y)


## Number of active box-ground corner contacts per structural body, for the label.
## One line about the powertrain: gear, engine speed and torque, clutch lever and transmitted torque, wheel torque, slip, ground speed.
func _powertrain_report() -> String:
	var d = assembly.controls.drivetrain
	if d == null:
		return "none"
	var gear_text: String = "N" if d.target_gear == 0 else str(d.target_gear)
	if d.shift_timer > 0.0:
		gear_text += " (shifting)"
	var speed: float = assembly.chassis.linear_velocity.length()
	return "gear %s  engine %.0f rpm%s  engine torque %+.0f N m (%.0f kW)  clutch lever %.2f (transmits %+.0f N m, slip %+.0f rpm)  wheel torque %+.0f N m  speed %.1f m/s (%.0f km/h)" % [gear_text, d.engine_rpm(), " STALLED (pull clutch or neutral)" if d.stalled else "", d.last_engine_torque, d.engine_power_kw(), d.clutch, d.last_clutch_torque, d.last_slip / d.RPM_TO_RAD, d.last_output_torque, speed, speed * 3.6]


func _box_contact_report() -> String:
	var text: String = "box-ground corner contacts (active / touching):"
	for body_name in ["chassis", "steering", "fork_slider", "swingarm"]:
		var touching: int = 0
		for contact in assembly.box_contacts.get(body_name, []):
			if contact.contact_active and contact.is_touching():
				touching += 1
		text += "  %s %d / %d" % [body_name, assembly.active_box_contacts(body_name).size(), touching]
	return text


## Pose of a body for rendering (interpolated PUBLISHED state; read-only).
func _pose(body, alpha: float) -> Transform3D:
	return SimBodyState.interpolate_transform(body.previous_state, body.published_state, alpha)


## The patch of wheel `k` (0 front, 1 rear), or null when that wheel has no patch specification (the one-point fallback).
func _patch_of(k: int):
	return assembly.front_tire_patch if k == 0 else assembly.rear_tire_patch


## Diagnostics of wheel `k` from the interpolated PUBLISHED pose (read-only). Two EXPLICIT, mutually exclusive paths per wheel:
##  - patched wheel: the geometric gap and lowest point are TireGeometry.lowest_point of the patch's configured finite-width geometry;
##    `physical_contact` is the patch's AGGREGATE physical state (has_aggregate_contact), never the circular gap or a sample's proximity;
##    the slip is TireModel.slip at the patch's centre_of_pressure() and exists only while that aggregate state is valid (no stale slip);
##  - wheel without a patch: the legacy WheelGroundContact geometry (circular lowest point, gap <= TOUCH_TOLERANCE) and the TireModel.slip
##    call with its default contact point, exactly as before.
## Keys: patched, valid, gap (m, geometric), wheel_point, lateral_offset (m, patched only), physical_contact (patched: aggregate patch
## contact; legacy: gap-based touching), slip (TireModel.slip Dictionary, or {valid = false, reason}).
func _wheel_report(k: int, alpha: float) -> Dictionary:
	var contact = assembly.ground_contacts()[k]
	var pose: Transform3D = _pose(contact.body_b, alpha)
	var pub = contact.body_b.published_state
	var patch = _patch_of(k)
	if patch != null:
		var lowest: Dictionary = TireGeometry.lowest_point(pose.origin, pose.basis.get_rotation_quaternion(), patch.geometry, patch.wheel_radius,
			patch.plane_point, patch.plane_normal)
		var physical: bool = patch.has_aggregate_contact()
		var slip: Dictionary = {"valid": false, "reason": "no aggregate physical contact"}
		var cop: Vector3 = patch.centre_of_pressure()
		if physical and cop.is_finite() and patch.tire != null:
			slip = TireModel.slip(pub.position, pub.orientation, pub.linear_velocity, pub.angular_velocity, patch.wheel_radius,
				patch.tire.rolling_radius, patch.plane_point, patch.plane_normal, patch.tire.low_speed_reference, cop)
		return {"patched": true, "valid": lowest.valid, "gap": lowest.gap, "wheel_point": lowest.wheel_point,
			"lateral_offset": lowest.lateral_offset, "physical_contact": physical, "slip": slip}
	var geometry: Dictionary = WheelGroundContact.compute_geometry(pose.origin, pose.basis.get_rotation_quaternion(), contact.wheel_radius,
		contact.plane_point, contact.plane_normal)
	var legacy_slip: Dictionary = TireModel.slip(pub.position, pub.orientation, pub.linear_velocity, pub.angular_velocity, contact.wheel_radius,
		contact.tire.rolling_radius, contact.plane_point, contact.plane_normal, contact.tire.low_speed_reference)
	return {"patched": false, "valid": geometry.valid, "gap": geometry.gap, "wheel_point": geometry.wheel_point, "lateral_offset": 0.0,
		"physical_contact": geometry.valid and geometry.gap <= WheelGroundContact.TOUCH_TOLERANCE, "slip": legacy_slip}


## One sphere per wheel at its lowest point. Patched wheel: the finite-width geometric lowest point, green only while the patch is in
## AGGREGATE PHYSICAL contact, orange otherwise (geometric proximity alone is not contact). Wheel without a patch: the circular lowest point,
## green while touching (gap < 0.1 mm, including penetration), orange while separated.
func _update_contact_markers(alpha: float) -> void:
	var count: int = assembly.ground_contacts().size()
	for k in count:
		var report: Dictionary = _wheel_report(k, alpha)
		var marker: MeshInstance3D = _markers[k]
		marker.visible = report.valid and debug_visible
		if report.valid:
			marker.position = report.wheel_point
			marker.material_override.albedo_color = Color(0.1, 0.9, 0.2) if report.physical_contact else Color(1.0, 0.55, 0.0)


## Per tyre: signed gap and the contact state (from the published pose), the normal load, the tyre force, the friction utilisation and
## the rolling-resistance moment (last solved step, read-only queries of the solver's results), and the slips evaluated from the PUBLISHED
## state with TireModel.slip (read-only), all through _wheel_report. A patched wheel reports its finite-width GEOMETRIC gap apart from its
## PHYSICAL contact state, and shows slip only while the aggregate contact is valid. Nothing is written.
func _contact_report() -> String:
	var text: String = "tyre contacts (surface mu = %.2f, illustrative tyre parameters):" % (assembly.front_tire_patch.surface_friction if assembly.front_tire_patch != null else assembly.front_wheel_contact.friction)
	var names: Array = ["front", "rear"]
	var contacts: Array = assembly.ground_contacts()
	for k in contacts.size():
		var contact = contacts[k]
		var report: Dictionary = _wheel_report(k, 1.0)
		var gap_text: String = "%+.2f mm" % (report.gap * 1000.0) if report.valid else "n/a (degenerate)"
		if report.patched and report.valid:
			gap_text += " (geometric, at %+.1f mm across the tread)" % (report.lateral_offset * 1000.0)
		var state: String = "TOUCHING" if report.physical_contact else "SEPARATED"
		if report.patched:
			state = "PHYSICAL CONTACT" if report.physical_contact else "NO PHYSICAL CONTACT"
		var slip: Dictionary = report.slip
		var slip_text: String = "slip x %+.3f y %+.3f" % [slip.slip_x, slip.slip_y] if slip.valid else "slip n/a"
		text += "\n  %s: gap %s  %s   normal %.0f N   Fx %+.0f N  Fy %+.0f N  (limits %.0f / %.0f N, utilisation %.2f)   rolling resistance %+.2f N m   %s" % [names[k], gap_text, slip_text,
			contact.normal_load(), contact.longitudinal_force(), contact.lateral_force(), contact.longitudinal_force_limit(), contact.lateral_force_limit(),
			contact.friction_utilization(), contact.rolling_resistance_torque(), state]
	return text


## Relative angular velocity about each hinge axis, from PUBLISHED state only (read-only; no constraint or body is touched).
func _joint_report() -> String:
	var names: Array = ["steering", "swingarm", "front wheel", "rear wheel"]
	var text: String = "relative rate [rad/s]:"
	var joints: Array = assembly.joints()
	for k in 4:
		var j = joints[k]
		var axis: Vector3 = j.body_a.published_state.orientation * j.local_axis_a
		var rate: float = (j.body_b.published_state.angular_velocity - j.body_a.published_state.angular_velocity).dot(axis)
		text += "  %s %.2f" % [names[k], rate]
	return text


## Fork displacement (m, + = extension, - = compression) and axial velocity (m/s) of the spring seats, computed ONLY from the
## published (render-side) body states with the same formula as FrontSuspension (read-only; no body, joint or force is touched).
func _fork_report() -> String:
	var susp = assembly.front_suspension
	var a = assembly.steering.published_state
	var b = assembly.fork_slider.published_state
	var axis: Vector3 = a.orientation * assembly.fork_joint.local_axis_a
	var offset_a: Vector3 = a.orientation * susp.local_attachment_a
	var offset_b: Vector3 = b.orientation * susp.local_attachment_b
	var separation: Vector3 = (b.position + offset_b) - (a.position + offset_a)
	var v_a: Vector3 = a.linear_velocity + a.angular_velocity.cross(offset_a)
	var v_b: Vector3 = b.linear_velocity + b.angular_velocity.cross(offset_b)
	var displacement: float = separation.dot(axis) - susp.reference_separation
	var travel: String = "travel %.3f..%.3f m" % [assembly.fork_joint.lower_limit, assembly.fork_joint.upper_limit]
	return "fork: displacement %+.4f m  axial velocity %+.3f m/s  (%s)" % [displacement, (v_b - v_a).dot(axis), travel]


func _unhandled_input(event: InputEvent) -> void:
	if scene_editor.active and scene_editor.handle_input(event):
		return
	if event is InputEventKey and event.pressed and not event.echo:
		match event.keycode:
			KEY_SPACE:
				paused = not paused
			KEY_E:
				if assembly != null and assembly.controls != null:
					assembly.controls.shift_up()
			KEY_Q:
				if assembly != null and assembly.controls != null:
					assembly.controls.shift_down()
			KEY_N:
				if paused and world != null:
					world.step()
			KEY_1, KEY_2:
				var joint_name: String = "elbow_l" if event.keycode == KEY_1 else "elbow_r"
				if rider != null and rider.controller != null:
					if rider.controller.set_elbow_muscle(joint_name, not elbow_muscle[joint_name]):
						elbow_muscle[joint_name] = not elbow_muscle[joint_name]
			KEY_M:
				actuator_view.set_shown(not actuator_view.shown)
			KEY_R:
				_build_scenario()
			KEY_U:
				rider_view = (rider_view + 1) % RIDER_VIEWS.size()
				_apply_rider_view()
			KEY_H:
				if rider != null:
					rider.release_grips()
					rider.release_feet()
			KEY_K:
				if rider != null and rider.controller != null:
					rider.controller.set_enabled(not rider.controller.enabled)
			KEY_X:
				engine_audio.enabled = not engine_audio.enabled
			KEY_MINUS:
				engine_audio.set_gain(engine_audio.gain - AUDIO_GAIN_STEP)
			KEY_EQUAL:
				engine_audio.set_gain(engine_audio.gain + AUDIO_GAIN_STEP)
			KEY_F3:
				debug_visible = not debug_visible
				_apply_debug_visibility()
			KEY_F4:
				_calibration_panel.visible = not _calibration_panel.visible
			KEY_F2:
				scene_editor.set_active(not scene_editor.active)
			KEY_F5:
				_customization_panel.visible = not _customization_panel.visible
			KEY_L:
				debug_overlay.show_local_axes = not debug_overlay.show_local_axes
			KEY_C:
				debug_overlay.show_com = not debug_overlay.show_com
			KEY_J:
				debug_overlay.show_anchors = not debug_overlay.show_anchors
			KEY_G:
				if debug_visible:
					wireframe.toggle()
					_wireframe_wanted = wireframe.enabled
			KEY_O:
				if debug_visible:
					pose_skeleton.toggle()
					_pose_skeleton_wanted = pose_skeleton.enabled
			KEY_P:
				if debug_visible:
					patch_view.toggle()
					_patch_view_wanted = patch_view.enabled
	elif event is InputEventMouseMotion and (event.button_mask & MOUSE_BUTTON_MASK_LEFT) != 0:
		_yaw -= event.relative.x * 0.005
		_pitch = clampf(_pitch - event.relative.y * 0.005, -1.5, 1.5)
		_update_camera()
	elif event is InputEventMouseButton and event.pressed:
		if event.button_index == MOUSE_BUTTON_WHEEL_UP:
			_distance = maxf(1.0, _distance * 0.92)
		elif event.button_index == MOUSE_BUTTON_WHEEL_DOWN:
			_distance = minf(20.0, _distance * 1.08)
		_update_camera()


## Calibration panel (top right, hidden until F4): one slider for the front wheel's forward offset and the Save Changes button. Controls take no
## keyboard focus so W/A/S/D, the arrows and Space keep driving the scene while the panel is open.
func _build_calibration_panel(layer: CanvasLayer) -> void:
	_calibration_panel.visible = false
	_calibration_panel.anchor_left = 1.0
	_calibration_panel.anchor_right = 1.0
	_calibration_panel.offset_left = -332.0
	_calibration_panel.offset_right = -12.0
	_calibration_panel.offset_top = 12.0
	var box: VBoxContainer = VBoxContainer.new()
	_calibration_panel.add_child(box)
	var title: Label = Label.new()
	title.text = "Front wheel calibration"
	box.add_child(title)
	box.add_child(_offset_label)
	_offset_slider.min_value = -FrontWheelCalibration.RANGE
	_offset_slider.max_value = FrontWheelCalibration.RANGE
	_offset_slider.step = FrontWheelCalibration.STEP
	_offset_slider.focus_mode = Control.FOCUS_NONE
	_offset_slider.custom_minimum_size = Vector2(300.0, 24.0)
	_offset_slider.value_changed.connect(_on_offset_changed)
	box.add_child(_offset_slider)
	var save: Button = Button.new()
	save.text = "Save Changes"
	save.focus_mode = Control.FOCUS_NONE
	save.pressed.connect(_on_save_pressed)
	box.add_child(save)
	layer.add_child(_calibration_panel)


## Customization panel (top right below the calibration panel, hidden until F5): one check box per optional visual part. Checked = hidden
## (the default). Controls take no keyboard focus so the driving keys keep working while the panel is open.
## Customization window (F5; draggable, always inside the viewport, content scrolls): optional visual parts, the lean PID (telemetry / edit
## modes) and the suspension. Controls take no keyboard focus so the driving keys keep working while the window is open.
func _build_customization_panel(layer: CanvasLayer) -> void:
	_customization_panel.setup("Customization  [F5]", Vector2(380.0, 780.0), 160.0)
	_customization_panel.visible = false
	var box: VBoxContainer = _customization_panel.content
	var title: Label = Label.new()
	title.text = "Customization"
	box.add_child(title)
	for part in CUSTOM_PARTS:
		_part_hidden[part[0]] = true
		var check: CheckBox = CheckBox.new()
		check.text = part[1]
		check.focus_mode = Control.FOCUS_NONE
		check.set_pressed_no_signal(true)
		check.toggled.connect(_on_part_toggled.bind(part[0]))
		box.add_child(check)
	_build_drive_section(box)
	_build_rider_section(box)
	var susp_title: Label = Label.new()
	susp_title.text = "Suspension (live)"
	box.add_child(susp_title)
	var susp_defaults: Dictionary = _susp_defaults()
	for item in SUSP_SLIDERS:
		_susp_values[item[0]] = susp_defaults[item[0]]
		var slbl: Label = Label.new()
		_susp_labels[item[0]] = slbl
		box.add_child(slbl)
		var ssl: HSlider = HSlider.new()
		ssl.min_value = item[2]
		ssl.max_value = item[3]
		ssl.step = item[4]
		ssl.focus_mode = Control.FOCUS_NONE
		ssl.custom_minimum_size = Vector2(120.0, 20.0)
		ssl.set_value_no_signal(_susp_values[item[0]])
		ssl.value_changed.connect(_on_susp_slider_changed.bind(item[0]))
		_susp_sliders[item[0]] = ssl
		box.add_child(ssl)
	var reset_susp: Button = Button.new()
	reset_susp.text = "Reset suspension defaults"
	reset_susp.focus_mode = Control.FOCUS_NONE
	reset_susp.pressed.connect(_on_susp_reset)
	box.add_child(reset_susp)
	_update_susp_labels()
	layer.add_child(_customization_panel)


func _add_heading(box: VBoxContainer, text: String) -> void:
	box.add_child(HSeparator.new())
	var heading: Label = Label.new()
	heading.text = text
	box.add_child(heading)


func _add_slider(box: VBoxContainer, item: Array, value: float, on_changed: Callable, sliders: Dictionary, labels: Dictionary) -> void:
	var label: Label = Label.new()
	label.clip_text = true
	labels[item[0]] = label
	box.add_child(label)
	var slider: HSlider = HSlider.new()
	slider.min_value = item[2]
	slider.max_value = item[3]
	slider.step = item[4]
	slider.focus_mode = Control.FOCUS_NONE
	slider.custom_minimum_size = Vector2(120.0, 20.0)
	slider.set_value_no_signal(value)
	slider.value_changed.connect(on_changed.bind(item[0]))
	sliders[item[0]] = slider
	box.add_child(slider)
	_set_slider_label(label, item, value)


func _set_slider_label(label: Label, item: Array, value: float) -> void:
	label.text = "%s: %s %s" % [item[1], String.num(value, 2), item[5]]


func _add_button(box: VBoxContainer, text: String, on_pressed: Callable) -> void:
	var button: Button = Button.new()
	button.text = text
	button.focus_mode = Control.FOCUS_NONE
	button.pressed.connect(on_pressed)
	box.add_child(button)


func _build_drive_section(box: VBoxContainer) -> void:
	_drive_values = _drive_defaults()
	for section in DRIVE_SECTIONS:
		_add_heading(box, section[0])
		for item in DRIVE_SLIDERS:
			if item[0] in section[1]:
				_add_slider(box, item, _drive_values[item[0]], _on_drive_changed, _drive_sliders, _drive_labels)
				_wrap_label(_drive_labels[item[0]])
		if section[2] != "":
			var note: Label = Label.new()
			note.text = section[2]
			_wrap_label(note)
			box.add_child(note)
	_add_button(box, "Reset steering and brakes", _on_drive_reset)


func _wrap_label(label: Label) -> void:
	label.clip_text = false
	label.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	label.custom_minimum_size = Vector2(300.0, 0.0)


func _drive_defaults() -> Dictionary:
	var spec = MotorcyclePrototype.config_with_collision().controls
	return {"max_lean": rad_to_deg(spec.max_lean_angle), "lean_rate": rad_to_deg(spec.lean_rate_limit),
		"front_brake_torque": spec.max_front_brake_torque, "rear_brake_torque": spec.max_rear_brake_torque,
		"front_brake_ramp": spec.front_brake_ramp_time, "rear_brake_ramp": spec.rear_brake_ramp_time}


func _apply_drive_values_to_config(config) -> void:
	var s = config.controls
	if s == null or _drive_values.is_empty():
		return
	s.max_lean_angle = deg_to_rad(_drive_values["max_lean"])
	s.lean_rate_limit = deg_to_rad(_drive_values["lean_rate"])
	s.max_front_brake_torque = _drive_values["front_brake_torque"]
	s.max_rear_brake_torque = _drive_values["rear_brake_torque"]
	s.front_brake_ramp_time = _drive_values["front_brake_ramp"]
	s.rear_brake_ramp_time = _drive_values["rear_brake_ramp"]


func _on_drive_changed(value: float, key: String) -> void:
	_drive_values[key] = value
	for item in DRIVE_SLIDERS:
		if item[0] == key:
			_set_slider_label(_drive_labels[key], item, value)
	if assembly == null or assembly.controls == null:
		return
	var v: Dictionary = _drive_values
	var s = assembly.controls.spec
	if not assembly.controls.apply_tuning(deg_to_rad(v["max_lean"]), deg_to_rad(v["lean_rate"]), s.gain_schedule, s.d_filter_alpha,
			s.max_output_rate, s.max_steering_torque, v["front_brake_torque"], v["rear_brake_torque"], v["front_brake_ramp"], v["rear_brake_ramp"]):
		push_error("motorcycle_test: invalid drive tuning refused.")


func _on_drive_reset() -> void:
	var defaults: Dictionary = _drive_defaults()
	for key in _drive_sliders:
		_drive_sliders[key].value = defaults[key]


## The running posture generator, or null without a rider.
func _steering_pose():
	if rider == null or rider.controller == null or not rider.controller.target_generator.is_valid():
		return null
	return rider.controller.target_generator.get_object()


func _build_rider_section(box: VBoxContainer) -> void:
	_add_heading(box, "Rider pose")
	_rider_status.clip_text = true
	box.add_child(_rider_status)
	_lift_check.text = "Lift off the seat to move across"
	_lift_check.focus_mode = Control.FOCUS_NONE
	_lift_check.set_pressed_no_signal(true)
	_lift_check.toggled.connect(_on_lift_toggled)
	box.add_child(_lift_check)
	var defaults = preload("res://Simulation/Rider/rider_steering_pose.gd").new()
	for item in RIDER_SLIDERS:
		if item.size() == 1:
			_add_heading(box, item[0])
			continue
		_add_slider(box, item, float(defaults.get(item[0])) * item[6], _on_rider_changed, _rider_sliders, _rider_labels)
	_add_button(box, "Reset rider pose", _on_rider_reset)
	_apply_rider_values()


func _on_rider_changed(value: float, key: String) -> void:
	_rider_values[key] = value
	# The two style speeds keep their order: moving one past the other drags it along.
	if key == "style_up_speed" and _rider_sliders["style_down_speed"].value > value:
		_rider_sliders["style_down_speed"].value = value
	elif key == "style_down_speed" and _rider_sliders["style_up_speed"].value < value:
		_rider_sliders["style_up_speed"].value = value
	for item in RIDER_SLIDERS:
		if item[0] == key:
			_set_slider_label(_rider_labels[key], item, value)
	_apply_rider_values()


func _on_lift_toggled(on: bool) -> void:
	_rider_values["lift_enabled"] = on
	_apply_rider_values()


## Writes the changed rider settings into the posture generator (also after every scenario build, which makes a new one).
func _apply_rider_values() -> void:
	var pose = _steering_pose()
	if pose == null:
		return
	for item in RIDER_SLIDERS:
		if item.size() > 1 and _rider_values.has(item[0]):
			pose.set(item[0], _rider_values[item[0]] / item[6])
	pose.lift_enabled = _rider_values.get("lift_enabled", true)


func _on_rider_reset() -> void:
	var defaults = preload("res://Simulation/Rider/rider_steering_pose.gd").new()
	for item in RIDER_SLIDERS:
		if item.size() > 1:
			_rider_sliders[item[0]].value = float(defaults.get(item[0])) * item[6]
	_lift_check.button_pressed = true


func _update_rider_status() -> void:
	var pose = _steering_pose()
	if pose == null or assembly == null or assembly.controls == null:
		_rider_status.text = "No rider"
		return
	_rider_status.text = "%.1f m/s | %s | lift %.0f%%" % [assembly.controls.last_speed, "hang-off" if pose._hang_latched else "counter-balance", pose.lift * 100.0]


## Default suspension values in UI units, from the prototype's specs (damping defaults to the single configured coefficient for both directions).
func _susp_defaults() -> Dictionary:
	var c = MotorcyclePrototype.config_with_collision()
	return {"f_k": c.front_suspension.stiffness, "f_pre": c.front_suspension.rest_displacement * 1000.0,
		"f_comp": c.front_suspension.damping, "f_reb": c.front_suspension.damping,
		"r_k": c.rear_suspension.stiffness, "r_pre": 0.0,
		"r_comp": c.rear_suspension.damping, "r_reb": c.rear_suspension.damping}


func _on_susp_slider_changed(value: float, key: String) -> void:
	_susp_values[key] = value
	_update_susp_labels()
	_push_susp_live()


func _on_susp_reset() -> void:
	_susp_values = _susp_defaults()
	for key in _susp_sliders:
		_susp_sliders[key].set_value_no_signal(_susp_values[key])
	_update_susp_labels()
	_push_susp_live()


func _update_susp_labels() -> void:
	for item in SUSP_SLIDERS:
		_susp_labels[item[0]].text = "%s: %.0f %s" % [item[1], _susp_values[item[0]], item[5]]


## Writes the suspension tuning into the running providers (read by apply_forces every fixed step; no state is touched, so the machine
## keeps its pose and velocity and simply settles to the new spring / preload equilibrium).
func _push_susp_live() -> void:
	if assembly == null or _susp_values.is_empty():
		return
	var v: Dictionary = _susp_values
	var fs = assembly.front_suspension
	if fs != null:
		fs.stiffness = v["f_k"]
		fs.rest_displacement = v["f_pre"] * 0.001
		fs.compression_damping = v["f_comp"]
		fs.rebound_damping = v["f_reb"]
	var rs = assembly.rear_suspension
	if rs != null and _rear_base_rest > 0.0:
		rs.stiffness = v["r_k"]
		rs.rest_length = _rear_base_rest + v["r_pre"] * 0.001
		rs.compression_damping = v["r_comp"]
		rs.rebound_damping = v["r_reb"]


func _on_part_toggled(hidden: bool, key: String) -> void:
	_part_hidden[key] = hidden
	_apply_part_visibility()


## Shows / hides the optional chassis parts from `_part_hidden` (also re-applied after every scenario build, since R rebuilds the proxies).
func _apply_part_visibility() -> void:
	for key in _part_proxies:
		var proxy = _part_proxies[key]
		if proxy != null:
			proxy.visible = not _part_hidden.get(key, true)


func _on_offset_changed(value: float) -> void:
	_front_wheel_offset = value
	_update_offset_label()
	_build_scenario()


func _on_save_pressed() -> void:
	var path: String = FrontWheelCalibration.save_offset(_front_wheel_offset)
	if path == "":
		push_error("motorcycle_test: could not save the front wheel offset (neither %s nor %s is writable)." % [FrontWheelCalibration.SAVE_PATH, FrontWheelCalibration.FALLBACK_PATH])
		return
	_saved_offset = _front_wheel_offset
	_update_offset_label()


func _update_offset_label() -> void:
	_offset_label.text = "Offset %+.1f mm (+ = forward)   saved %+.1f mm%s" % [_front_wheel_offset * 1000.0, _saved_offset * 1000.0,
		"" if is_equal_approx(_front_wheel_offset, _saved_offset) else "  [unsaved]"]


## Shows / hides every debug element. The wireframe and the contact-patch view are switched off while hidden and restored to their G / P state when shown again.
func _apply_debug_visibility() -> void:
	_label.visible = debug_visible
	_hint.visible = not debug_visible
	debug_overlay.visible = debug_visible
	wireframe.set_enabled(debug_visible and _wireframe_wanted)
	patch_view.set_enabled(debug_visible and _patch_view_wanted)
	pose_skeleton.set_enabled(debug_visible and _pose_skeleton_wanted)
	for marker in _markers:
		marker.visible = marker.visible and debug_visible


func _update_camera() -> void:
	var rot: Basis = Basis.from_euler(Vector3(_pitch, _yaw, 0.0))
	_camera.transform = Transform3D(rot, _target + rot * Vector3(0, 0, _distance))
