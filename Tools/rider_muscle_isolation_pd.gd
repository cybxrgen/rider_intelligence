extends "res://Simulation/Rider/rider_joint_actuator.gd"
## M3 Stage 3A.3 DIAGNOSTIC ONLY: the production PD with the inertia clamp's constant c and reference timestep made independent of
## the world timestep, so that integration rate and effective gains can be varied one at a time (production requires c >= 1).
var clamp_c := 1.0
var clamp_cp := -1.0  # >= 0: constant for kp only
var clamp_cd := -1.0  # >= 0: constant for kd only
var law := ""         # "": production law; "spd": stable-PD (implicit kp and kd); "impl": production kp clamp, implicit damping
var last_s := 0.0
var raw_torque := 0.0
var clamp_dt := 0.0  # 0 = the world's dt

func _limit_gains(dt: float, s: float) -> void:
	super(dt, s)
	if law.begins_with("couple"):  # coupling-aware: a gripped hand is treated as held, leaving only the forearm's inertia
		var n: Vector3 = (kp * error_vector + kd * velocity_error_vector).normalized()
		s = n.dot(body_parent.inverse_inertia_world * n)
		super(dt, s)
	last_s = s
	if s > 0.0:
		var h: float = clamp_dt if clamp_dt > 0.0 else dt
		var cp: float = clamp_cp if clamp_cp >= 0.0 else clamp_c
		var cd: float = clamp_cd if clamp_cd >= 0.0 else clamp_c
		effective_kd = minf(kd, cd / (h * s))
		effective_kp = minf(kp, cp / (h * h * s))
		if law == "spd":
			var den: float = 1.0 + h * s * kd + h * h * s * kp
			effective_kp = kp / den
			effective_kd = (kd + h * kp) / den
		elif law == "impl":
			effective_kd = kd / (1.0 + h * s * kd)
		gain_limited = effective_kd < kd or effective_kp < kp

func apply(dt: float) -> bool:
	var ok: bool = super(dt)
	raw_torque = (kp * error_vector + kd * velocity_error_vector).length()
	return ok
