extends RefCounted
## Speed-based gain schedule of the lean PID (plain data + validate()). Maps forward speed to the PID gains; the owner
## (MotorcycleControls) evaluates it every FIXED step and writes the result into the PID before update(). No physics knowledge.
##
## Each gain runs from its *_at_min_speed value (speed <= min_speed) to its *_at_max_speed value (speed >= max_speed); in between the
## blend factor t = shape( (speed - min_speed) / (max_speed - min_speed) ) is used, so the gains are continuous and clamped outside
## the range (never extrapolated).
##
##   kp  N m/rad       low at low speed (no twitchy snaps), high at speed (gyroscopic resistance)
##   ki  N m/(rad s)   ~0 at low speed (no windup while balancing), may ramp up at speed (steady cornering)
##   kd  N m s/rad     high at low speed (steering damper against tip-over), low at speed (no high-frequency wobble / weave)
##
## Shape: LINEAR = t as is; SMOOTHSTEP = 3t^2 - 2t^3 (zero slope at both ends, no kink at the range limits); SMOOTHERSTEP = 6t^5 - 15t^4 + 10t^3.

enum Shape { LINEAR, SMOOTHSTEP, SMOOTHERSTEP }

var min_speed: float = 2.0
var max_speed: float = 20.0
var kp_at_min_speed: float = 0.0
var kp_at_max_speed: float = 0.0
var ki_at_min_speed: float = 0.0
var ki_at_max_speed: float = 0.0
var kd_at_min_speed: float = 0.0
var kd_at_max_speed: float = 0.0
var shape: int = Shape.SMOOTHSTEP


func _init(p_min_speed: float = 2.0, p_max_speed: float = 20.0, p_kp_min: float = 0.0, p_kp_max: float = 0.0, p_ki_min: float = 0.0, p_ki_max: float = 0.0, p_kd_min: float = 0.0, p_kd_max: float = 0.0, p_shape: int = Shape.SMOOTHSTEP) -> void:
	min_speed = p_min_speed
	max_speed = p_max_speed
	kp_at_min_speed = p_kp_min
	kp_at_max_speed = p_kp_max
	ki_at_min_speed = p_ki_min
	ki_at_max_speed = p_ki_max
	kd_at_min_speed = p_kd_min
	kd_at_max_speed = p_kd_max
	shape = p_shape


## A schedule whose gains do not depend on speed (the former static gains).
static func constant(p_kp: float, p_ki: float, p_kd: float):
	return (load("res://Simulation/Motorcycle/steering_gain_schedule.gd")).new(0.0, 1.0, p_kp, p_kp, p_ki, p_ki, p_kd, p_kd, Shape.LINEAR)


func validate() -> PackedStringArray:
	var errors: PackedStringArray = PackedStringArray()
	for pair in [["min_speed", min_speed], ["max_speed", max_speed],
			["kp_at_min_speed", kp_at_min_speed], ["kp_at_max_speed", kp_at_max_speed],
			["ki_at_min_speed", ki_at_min_speed], ["ki_at_max_speed", ki_at_max_speed],
			["kd_at_min_speed", kd_at_min_speed], ["kd_at_max_speed", kd_at_max_speed]]:
		if not (is_finite(pair[1]) and pair[1] >= 0.0):
			errors.append("gain schedule: %s must be finite and >= 0 (got %s)" % [pair[0], pair[1]])
	if is_finite(min_speed) and is_finite(max_speed) and not (max_speed > min_speed):
		errors.append("gain schedule: max_speed must be > min_speed (got %s <= %s)" % [max_speed, min_speed])
	if shape < Shape.LINEAR or shape > Shape.SMOOTHERSTEP:
		errors.append("gain schedule: unknown shape %s" % shape)
	return errors


## Blend factor in [0, 1] for a speed (the sign is ignored: only the magnitude of the forward speed matters).
func blend(speed: float) -> float:
	var t: float = clampf((absf(speed) - min_speed) / (max_speed - min_speed), 0.0, 1.0)
	match shape:
		Shape.SMOOTHSTEP:
			return t * t * (3.0 - 2.0 * t)
		Shape.SMOOTHERSTEP:
			return t * t * t * (t * (6.0 * t - 15.0) + 10.0)
	return t


## Active gains for a speed as Vector3(kp, ki, kd).
func gains_at(speed: float) -> Vector3:
	var t: float = blend(speed)
	return Vector3(lerpf(kp_at_min_speed, kp_at_max_speed, t), lerpf(ki_at_min_speed, ki_at_max_speed, t), lerpf(kd_at_min_speed, kd_at_max_speed, t))


func duplicate_schedule():
	return (load("res://Simulation/Motorcycle/steering_gain_schedule.gd")).new(min_speed, max_speed, kp_at_min_speed, kp_at_max_speed, ki_at_min_speed, ki_at_max_speed, kd_at_min_speed, kd_at_max_speed, shape)
