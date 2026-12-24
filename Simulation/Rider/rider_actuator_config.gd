extends RefCounted
## Gains and limits of the rider's joint-space actuators (M3 Stage 2): plain data + validate(); scene-tree independent.
##
## ---- Units and conventions ----
##   kp                  N m / rad        proportional gain on the joint rotation error
##   kd                  N m s / rad      derivative gain on the relative angular velocity error
##   max_torque          N m              output cap (magnitude of the joint torque vector for a ball joint)
##   max_target_speed    rad / s          cap of the target's own angular speed during a transition (peak of the minimum-jerk profile)
##   interpolation_time  s                default duration of a posture transition (lengthened when max_target_speed requires it)
##   stability_scale     (1)              >= 1: factor on the actuator's per-step inertia clamp (RiderJointActuator "Control law"). 1 = the pair's own
##                                        free inertia (always safe). A joint loaded through a grip or a peg behaves as if it were heavier, but
##                                        measured on this rider a larger value (wrist, x4) made the wrist saturate and the rider drift more: the
##                                        grip load there is carried by the joint's cone limit. Raise it only after checking the rider stays stable.
##   limit_margin        rad              targets are kept this far inside the joint's hinge range / swing cone / twist range
## Joint coordinates are RELATIVE to the neutral seated pose RiderBuilder generated: hinge angle 0 = the initial elbow / knee flexion,
## positive = more flexion; ball-joint target = rotation of the child relative to the parent in the PARENT segment frame, identity = neutral.
## Parent frame axes (RiderSpec "Segment frame"): +X person's right (flexion / extension axis), +Y along the segment (axial twist), -Z front.
##
## ---- Defaults ----
## ESTIMATES of the order of voluntary joint strength, deliberately below the human peaks (conservative), not measured values. Stability does not
## depend on them being small: the actuator uses an inertia-aware (implicit) PD law, see RiderJointActuator.

const REGION_NAMES: Array = ["spine", "neck", "shoulder", "elbow", "wrist", "hip", "knee", "ankle"]
## Every joint RiderBuilder can create (a subset is actuated when the assembly has fewer).
const JOINT_NAMES: Array = ["lumbar", "neck", "shoulder_r", "shoulder_l", "elbow_r", "elbow_l", "wrist_r", "wrist_l", "hip_r", "hip_l", "knee_r", "knee_l", "ankle_r", "ankle_l"]
const KEYS: Array = ["kp", "kd", "max_torque", "max_target_speed", "interpolation_time", "stability_scale"]

const DEFAULTS: Dictionary = {
	"spine": {"kp": 600.0, "kd": 45.0, "max_torque": 150.0, "max_target_speed": 1.5, "interpolation_time": 0.6, "stability_scale": 1.0},
	"neck": {"kp": 45.0, "kd": 3.5, "max_torque": 25.0, "max_target_speed": 2.5, "interpolation_time": 0.4, "stability_scale": 1.0},
	"shoulder": {"kp": 130.0, "kd": 10.0, "max_torque": 60.0, "max_target_speed": 2.5, "interpolation_time": 0.5, "stability_scale": 1.0},
	"elbow": {"kp": 150.0, "kd": 8.0, "max_torque": 45.0, "max_target_speed": 3.0, "interpolation_time": 0.4, "stability_scale": 1.0},
	"wrist": {"kp": 8.0, "kd": 0.6, "max_torque": 8.0, "max_target_speed": 3.0, "interpolation_time": 0.4, "stability_scale": 1.0},
	"hip": {"kp": 320.0, "kd": 25.0, "max_torque": 120.0, "max_target_speed": 2.0, "interpolation_time": 0.6, "stability_scale": 1.0},
	"knee": {"kp": 220.0, "kd": 16.0, "max_torque": 100.0, "max_target_speed": 2.5, "interpolation_time": 0.5, "stability_scale": 1.0},
	"ankle": {"kp": 30.0, "kd": 2.5, "max_torque": 40.0, "max_target_speed": 3.0, "interpolation_time": 0.4, "stability_scale": 1.0},
}

## region name -> {kp, kd, max_torque, max_target_speed, interpolation_time}
var regions: Dictionary = {}
## joint name (JOINT_NAMES) -> partial dictionary of KEYS overriding its region (e.g. {"max_torque": 30.0}).
var overrides: Dictionary = {}
var limit_margin: float = 0.05
## Joint-PD drives are solved implicitly in the constraint solver (full kd). False = explicit torque with the inertia clamp.
var implicit_drive: bool = true
## EXPERIMENTAL (M3 Stage 3A prototype), default false: `elbow_r` is driven by an antagonistic muscle pair (RiderMuscleActuator) instead of the joint PD. Only
## the right elbow can use it; every other joint, and the whole rider when this is false, keeps the PD actuators. `muscle_elbow_r_config()` holds the
## muscle parameters (RiderMuscleConfig); they are validated only while the option is on.
var experimental_muscle_elbow_r: bool = false
var experimental_muscle_elbow_l: bool = false
var _muscle_elbow_r_config = null


func _init() -> void:
	for region_name in REGION_NAMES:
		regions[region_name] = DEFAULTS[region_name].duplicate()


## "lumbar" -> "spine"; "elbow_r" -> "elbow"; "" for an unknown joint.
static func region_of(joint_name: String) -> String:
	if joint_name == "lumbar":
		return "spine"
	var base: String = joint_name.substr(0, joint_name.length() - 2) if (joint_name.ends_with("_r") or joint_name.ends_with("_l")) else joint_name
	return base if base in REGION_NAMES else ""


## The effective values of one joint: its region, then its overrides. A new dictionary (construction time only).
func gains_for(joint_name: String) -> Dictionary:
	var result: Dictionary = {}
	var region_name: String = region_of(joint_name)
	if region_name != "" and regions.has(region_name):
		result = regions[region_name].duplicate()
	if overrides.has(joint_name):
		for key in overrides[joint_name]:
			result[key] = overrides[joint_name][key]
	return result


func validate() -> PackedStringArray:
	var errors: PackedStringArray = PackedStringArray()
	for region_name in REGION_NAMES:
		if not regions.has(region_name):
			errors.append("actuator config has no region '%s'" % region_name)
			continue
		_check_values(errors, regions[region_name], "region '%s'" % region_name, true)
	for joint_name in overrides:
		if not (joint_name in JOINT_NAMES):
			errors.append("actuator override for unknown joint '%s'" % joint_name)
		else:
			_check_values(errors, overrides[joint_name], "override '%s'" % joint_name, false)
	var margin_problem: String = problem("limit_margin", limit_margin)
	if margin_problem != "":
		errors.append("actuator %s" % margin_problem)
	if experimental_muscle_elbow_r or experimental_muscle_elbow_l:
		errors.append_array(muscle_elbow_r_config().validate())
	return errors


## The muscle parameters of the experimental right-elbow muscle pair (created with the defaults on first use; the caller may edit the returned object).
func muscle_elbow_r_config():
	if _muscle_elbow_r_config == null:
		_muscle_elbow_r_config = (load("res://Simulation/Rider/rider_muscle_config.gd")).new()
	return _muscle_elbow_r_config


func is_valid() -> bool:
	return validate().is_empty()


## ---- The ONE rule set (M3 Stage 2.1) ----
## Every numeric actuator parameter obeys exactly these rules, and every validation path reads them through value_ok() / problem():
## RiderActuatorConfig.validate() (dictionaries), RiderJointActuator.validate() / is_config_valid() (the live fields, re-checked every step) and
## therefore RiderController.validate(). Nothing else restates them.
##   kp, kd                                   finite and >= 0
##   max_torque, max_target_speed,
##   interpolation_time                       finite and > 0
##   stability_scale                          finite and >= 1
##   limit_margin                             finite and within [0, 0.5) rad
## `v` may be anything: a non-number is not valid.
static func value_ok(key: String, v) -> bool:
	if not ((v is float or v is int) and is_finite(v)):
		return false
	match key:
		"kp", "kd":
			return v >= 0.0
		"max_torque", "max_target_speed", "interpolation_time":
			return v > 0.0
		"stability_scale":
			return v >= 1.0
		"limit_margin":
			return v >= 0.0 and v < 0.5
	return false


## "" when `v` is valid for `key`, else the message fragment naming the rule (messages only: never call it inside a fixed step).
static func problem(key: String, v) -> String:
	if value_ok(key, v):
		return ""
	if not ((v is float or v is int) and is_finite(v)):
		return "'%s' must be a finite number (got %s)" % [key, v]
	match key:
		"kp", "kd":
			return "'%s' must be >= 0 (got %s)" % [key, v]
		"max_torque", "max_target_speed", "interpolation_time":
			return "'%s' must be > 0 (got %s)" % [key, v]
		"stability_scale":
			return "'%s' must be >= 1 (got %s)" % [key, v]
		"limit_margin":
			return "'%s' must be within [0, 0.5) rad (got %s)" % [key, v]
	return "'%s' is not an actuator parameter" % key


static func _check_values(errors: PackedStringArray, values: Dictionary, label: String, complete: bool) -> void:
	for key in KEYS:
		if not values.has(key):
			if complete:
				errors.append("actuator %s lacks '%s'" % [label, key])
			continue
		var message: String = problem(key, values[key])
		if message != "":
			errors.append("actuator %s: %s" % [label, message])
	for key in values:
		if not (key in KEYS):
			errors.append("actuator %s: unknown key '%s'" % [label, key])
