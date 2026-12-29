extends "res://Scenes/motorcycle_test.gd"
## Interactive GIRC shadow-planner viewer. The motorcycle scene (same bike, rider, keys and F2 editor) with one bump ahead,
## the read-only GIRC tap and its panel. F9 panel, F10 freeze display. Starts paused. Run with `-- --no-girc` to leave the
## shadow pipeline out entirely. Nothing here changes how the motorcycle or rider behave.

const GircTap = preload("res://Simulation/Debug/girc_tap.gd")
const GircView = preload("res://Simulation/Debug/girc_view.gd")
const EnvironmentAdapter = preload("res://Simulation/Scene/scene_layer_environment_adapter.gd")
const Shape = preload("res://Simulation/Scene/scene_shape.gd")

const BUMP_Z: float = -25.0
const BUMP_HEIGHT: float = 0.05
const BUMP_HALF: float = 0.25

var girc_enabled: bool = true
var girc_tap = null
var girc_view: GircView = null


func _ready() -> void:
	girc_enabled = not OS.get_cmdline_user_args().has("--no-girc")
	super._ready()
	_load_bump()
	paused = true
	_distance = 6.0
	actuator_view.set_shown(false)
	if not girc_enabled:
		return
	girc_view = GircView.new()
	girc_view.source = func(): return girc_tap
	add_child(girc_view)
	_hint.text = "[F9] GIRC panel  [F10] freeze display  [Space] run/pause  [E/Q] gear  [W/S] throttle/brake  [A/D] steer\n[R] reset  [H] release grips and feet  [F2] scene editor (bump at 25 m ahead)"


func _build_scenario() -> void:
	super._build_scenario()
	girc_tap = null
	if not girc_enabled or assembly == null:
		return
	girc_tap = GircTap.new(assembly, rider)
	girc_tap.observer.attach_environment(EnvironmentAdapter.new(assembly, scene_layer))
	world.add_force_provider(girc_tap)  # applies no force


## Two wedges back to back: one stationary bump, rising toe at BUMP_Z.
func _load_bump() -> void:
	for wedge in [[BUMP_Z - BUMP_HALF * 0.5, 0.0], [BUMP_Z - BUMP_HALF * 1.5, 180.0]]:
		var o = scene_layer.add_object(Shape.Kind.RAMP, 0.0, wedge[0])
		if o == null:
			return
		o.size = Vector3(2.0, BUMP_HEIGHT, BUMP_HALF)
		o.euler_deg = Vector3(0.0, wedge[1], 0.0)
		scene_layer.rebuild_object(o)
