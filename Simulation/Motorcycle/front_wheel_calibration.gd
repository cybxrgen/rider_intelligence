extends RefCounted
## Front-wheel longitudinal calibration (runtime debug tool; the F4 panel of Scenes/motorcycle_test.gd). Static functions only.
##
## One scalar: how far (m) the simulated front wheel sits forward of the prototype's reference position. + = forward (toward -Z, the
## motorcycle's forward direction at the reference pose), - = backward. The shift is HORIZONTAL, so the axle height and therefore the
## wheel-ground gap at the reference pose are unchanged.
##
## apply() moves exactly three pieces of configuration by the same vector, nothing else: the front wheel body, the front axle hinge
## pivot, and the fork slider body (lower fork legs and axle carrier, which carries the axle). The wheel and the fork slider are drawn
## from their bodies, so their visuals follow with no extra transform. The steering assembly (handlebars, triple clamps, upper fork), the
## chassis, the steering-head hinge, the fork's prismatic joint and the spring seats are not touched: the front end does not shift.
##
## Persistence: a ConfigFile at SAVE_PATH (section [front_wheel], key forward_offset_m). If that location is not writable (an exported
## build, where res:// is read-only), the value goes to FALLBACK_PATH instead; load_offset() reads SAVE_PATH first, then FALLBACK_PATH.

## Slider range (m) and resolution (m).
const RANGE: float = 0.1
const STEP: float = 0.001
const SAVE_PATH: String = "res://Simulation/Motorcycle/front_wheel_calibration.cfg"
const FALLBACK_PATH: String = "user://front_wheel_calibration.cfg"
const SECTION: String = "front_wheel"
const KEY: String = "forward_offset_m"


## Shifts the front wheel, the front axle pivot and the fork slider of `config` forward by `offset` metres (see the header). A
## non-finite offset is ignored. Call on a fresh configuration, before MotorcycleBuilder.build().
static func apply(config, offset: float) -> void:
	if config == null or not is_finite(offset):
		return
	var shift: Vector3 = Vector3(0.0, 0.0, -offset)
	config.front_wheel.position += shift
	config.fork_slider.position += shift
	config.front_axle.point += shift


## The saved offset (m), clamped to +-RANGE; 0.0 when nothing valid is saved.
static func load_offset() -> float:
	for path in [SAVE_PATH, FALLBACK_PATH]:
		var file: ConfigFile = ConfigFile.new()
		if file.load(path) != OK:
			continue
		var value: Variant = file.get_value(SECTION, KEY, 0.0)
		if (value is float or value is int) and is_finite(value):
			return clampf(float(value), -RANGE, RANGE)
	return 0.0


## Writes the offset. Returns the path it was written to, or "" if neither location could be written.
static func save_offset(offset: float) -> String:
	var file: ConfigFile = ConfigFile.new()
	file.set_value(SECTION, KEY, clampf(offset, -RANGE, RANGE))
	for path in [SAVE_PATH, FALLBACK_PATH]:
		if file.save(path) == OK:
			return path
	return ""
