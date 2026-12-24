extends RefCounted
## Parameters of the experimental antagonistic elbow muscle pair (M3 Stage 3A prototype) and the ONE rule set that validates them.
## Only the right elbow (`elbow_r`) can use it, and only when RiderActuatorConfig.experimental_muscle_elbow_r is true (default false).
##
## ALL VALUES ARE ILLUSTRATIVE PROTOTYPE ESTIMATES, NOT CALIBRATED OR MEASURED HUMAN DATA. The two muscles are simplified straight lines of action
## between two fixed points on the upper arm and the forearm, not an anatomical model (no tendon compliance, no wrapping, no biarticular muscle).
##
## ---- Per-muscle parameters (dictionaries `flexor` / `extensor`) ----
##   max_force            N      maximum isometric force F_max
##   optimal_length       m      path length at which the force-length curve peaks (L_opt)
##   width                -      width w of the Gaussian force-length curve, in units of L_opt
##   max_shortening_speed L_opt/s shortening speed at which the force-velocity multiplier reaches 0
##   eccentric_factor     -      finite bound of the force-velocity multiplier while lengthening, in [1, 3]
##   tau_activation       s      activation time constant when the command is above the activation (rise)
##   tau_deactivation     s      activation time constant when the command is below the activation (fall)
##   origin_along         m      origin on the UPPER ARM: distance from the elbow pivot along the upper arm toward the shoulder
##   origin_offset        m      ... perpendicular to it, in the plane of the flexion; positive = on the inside of the bend (the flexion side)
##   insertion_along      m      insertion on the FOREARM: distance from the elbow pivot along the forearm toward the wrist
##   insertion_offset     m      ... perpendicular to it, same sign convention
## ---- Actuator parameters ----
##   recruitment_lambda   (N m)^2  weight of the activation penalty of the bounded recruitment (see RiderMuscleActuator)
##   min_moment_arm       m      a muscle whose moment arm is smaller than this or has the wrong sign is switched off (geometry fault)
##   kp_scale, kd_scale   -      factors on the elbow region's kp / kd of RiderActuatorConfig (1 = the existing elbow gains, the default)

const MUSCLE_KEYS: Array = ["max_force", "optimal_length", "width", "max_shortening_speed", "eccentric_factor", "tau_activation", "tau_deactivation",
	"origin_along", "origin_offset", "insertion_along", "insertion_offset"]
const ACTUATOR_KEYS: Array = ["recruitment_lambda", "min_moment_arm", "min_torque_capacity", "kp_scale", "kd_scale"]

## Illustrative defaults. Moment arms of these attachments are about +0.03 to +0.06 m (flexor) and -0.01 to -0.05 m (extensor) over the supported range.
const FLEXOR_DEFAULTS: Dictionary = {"max_force": 900.0, "optimal_length": 0.19, "width": 0.5, "max_shortening_speed": 8.0, "eccentric_factor": 1.5,
	"tau_activation": 0.015, "tau_deactivation": 0.05, "origin_along": 0.185, "origin_offset": 0.0155, "insertion_along": 0.060, "insertion_offset": 0.030}
const EXTENSOR_DEFAULTS: Dictionary = {"max_force": 1100.0, "optimal_length": 0.20, "width": 0.5, "max_shortening_speed": 8.0, "eccentric_factor": 1.5,
	"tau_activation": 0.015, "tau_deactivation": 0.05, "origin_along": 0.185, "origin_offset": -0.038, "insertion_along": -0.040, "insertion_offset": -0.025}

var flexor: Dictionary = FLEXOR_DEFAULTS.duplicate()
var extensor: Dictionary = EXTENSOR_DEFAULTS.duplicate()
var recruitment_lambda: float = 0.25
var min_moment_arm: float = 0.01
## Least isometric full-activation torque (N m) BOTH muscles must have at an angle for it to belong to the supported operating range.
var min_torque_capacity: float = 15.0
var kp_scale: float = 1.0
var kd_scale: float = 1.0


## ---- The ONE rule set (every validation path reads it: this class's validate(), RiderMuscle and RiderMuscleActuator) ----
##   max_force                                  finite, > 0 and <= 20000
##   optimal_length                             finite, > 0 and <= 1
##   width                                      finite, > 0 and <= 2
##   max_shortening_speed                       finite, > 0 and <= 50
##   eccentric_factor                           finite, within [1, 3]
##   tau_activation, tau_deactivation           finite, > 0 and <= 1
##   origin_along, insertion_along              finite, within [-0.5, 0.5]
##   origin_offset, insertion_offset            finite, within [-0.1, 0.1]
##   recruitment_lambda                         finite, > 0 and <= 1e6
##   min_moment_arm                             finite, > 0 and < 0.1
##   min_torque_capacity                        finite, within [0, 1000]
##   kp_scale, kd_scale                         finite, within [0, 10]
## `v` may be anything: a non-number is not valid.
static func value_ok(key: String, v) -> bool:
	if not ((v is float or v is int) and is_finite(v)):
		return false
	match key:
		"max_force":
			return v > 0.0 and v <= 20000.0
		"optimal_length":
			return v > 0.0 and v <= 1.0
		"width":
			return v > 0.0 and v <= 2.0
		"max_shortening_speed":
			return v > 0.0 and v <= 50.0
		"eccentric_factor":
			return v >= 1.0 and v <= 3.0
		"tau_activation", "tau_deactivation":
			return v > 0.0 and v <= 1.0
		"origin_along", "insertion_along":
			return v >= -0.5 and v <= 0.5
		"origin_offset", "insertion_offset":
			return v >= -0.1 and v <= 0.1
		"recruitment_lambda":
			return v > 0.0 and v <= 1.0e6
		"min_moment_arm":
			return v > 0.0 and v < 0.1
		"min_torque_capacity":
			return v >= 0.0 and v <= 1000.0
		"kp_scale", "kd_scale":
			return v >= 0.0 and v <= 10.0
	return false


## "" when valid, else a message fragment naming the rule (messages only: never inside a fixed step).
static func problem(key: String, v) -> String:
	if value_ok(key, v):
		return ""
	if not ((v is float or v is int) and is_finite(v)):
		return "'%s' must be a finite number (got %s)" % [key, v]
	match key:
		"max_force":
			return "'max_force' must be in (0, 20000] N (got %s)" % v
		"optimal_length":
			return "'optimal_length' must be in (0, 1] m (got %s)" % v
		"width":
			return "'width' must be in (0, 2] (got %s)" % v
		"max_shortening_speed":
			return "'max_shortening_speed' must be in (0, 50] optimal lengths per second (got %s)" % v
		"eccentric_factor":
			return "'eccentric_factor' must be within [1, 3] (got %s)" % v
		"tau_activation", "tau_deactivation":
			return "'%s' must be in (0, 1] s (got %s)" % [key, v]
		"origin_along", "insertion_along":
			return "'%s' must be within [-0.5, 0.5] m (got %s)" % [key, v]
		"origin_offset", "insertion_offset":
			return "'%s' must be within [-0.1, 0.1] m (got %s)" % [key, v]
		"recruitment_lambda":
			return "'recruitment_lambda' must be in (0, 1e6] (got %s)" % v
		"min_torque_capacity":
			return "'min_torque_capacity' must be within [0, 1000] N m (got %s)" % v
		"min_moment_arm":
			return "'min_moment_arm' must be in (0, 0.1) m (got %s)" % v
		"kp_scale", "kd_scale":
			return "'%s' must be within [0, 10] (got %s)" % [key, v]
	return "'%s' is not a muscle parameter" % key


## One message per violated rule or missing / unknown key; empty = valid.
func validate() -> PackedStringArray:
	var errors: PackedStringArray = PackedStringArray()
	for pair in [["flexor", flexor], ["extensor", extensor]]:
		var values: Dictionary = pair[1]
		for key in MUSCLE_KEYS:
			if not values.has(key):
				errors.append("muscle %s lacks '%s'" % [pair[0], key])
			else:
				var message: String = problem(key, values[key])
				if message != "":
					errors.append("muscle %s: %s" % [pair[0], message])
		for key in values:
			if not (key in MUSCLE_KEYS):
				errors.append("muscle %s: unknown key '%s'" % [pair[0], key])
	for pair in [["recruitment_lambda", recruitment_lambda], ["min_moment_arm", min_moment_arm], ["min_torque_capacity", min_torque_capacity], ["kp_scale", kp_scale], ["kd_scale", kd_scale]]:
		var message: String = problem(pair[0], pair[1])
		if message != "":
			errors.append("muscle actuator: %s" % message)
	return errors
