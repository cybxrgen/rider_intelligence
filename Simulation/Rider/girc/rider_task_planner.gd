extends RefCounted
## GIRC Stage 3 shadow planner: state -> RiderTaskSet. Pure with respect to the simulation: it receives snapshots, never
## an assembly, so it cannot read a player command or move anything. Its only memory is the previous outputs (rate limits)
## and the previous measured loads (trends).
##
## Every gain below is a DESIGN VALUE, not a validated physical or physiological quantity.

const TaskSet = preload("res://Simulation/Rider/girc/rider_task_set.gd")
const Policy = preload("res://Simulation/Rider/girc/rider_prediction_policy.gd")
const Predictor = preload("res://Simulation/Rider/girc/motorcycle_motion_predictor.gd")

const G: float = 9.81
## Balance: the rider takes LEAN_SHARE of the turn's equilibrium lean by shifting h*share*a_lat/g towards the inside.
const COM_HEIGHT: float = 0.65
const LEAN_SHARE: float = 0.15
const MAX_LATERAL: float = 0.12
const MAX_REARWARD: float = 0.08
const COM_RATE: float = 0.5
## Longitudinal inertial load below DEAD needs no brace; FULL is demand 1 (m/s^2).
const DEAD: float = 1.0
const FULL: float = 8.0
## A rising load is anticipated over this long (measured trend, not a forecast).
const TREND_LEAD: float = 0.05
const RISE_RATE: float = 6.0
const FALL_RATE: float = 3.0
const MAX_GAP: float = 0.05

var _time: float = NAN
var _out: Dictionary = {}
var _decel: float = NAN
var _lateral: float = NAN


## The documented balance mapping: desired lateral COM displacement (m, + right) for a measured lateral acceleration
## (m/s^2, + left). -height * share * a / g, limited to MAX_LATERAL.
static func lateral_target(a_left: float, share: float = LEAN_SHARE, height: float = COM_HEIGHT) -> float:
	return clampf(-height * share * a_left / G, -MAX_LATERAL, MAX_LATERAL)


static func parameters() -> Dictionary:
	return {"COM_HEIGHT": COM_HEIGHT, "LEAN_SHARE": LEAN_SHARE, "MAX_LATERAL": MAX_LATERAL, "MAX_REARWARD": MAX_REARWARD,
		"COM_RATE": COM_RATE, "DEAD": DEAD, "FULL": FULL, "TREND_LEAD": TREND_LEAD, "RISE_RATE": RISE_RATE,
		"FALL_RATE": FALL_RATE}


func reset() -> void:
	_time = NAN
	_out.clear()
	_decel = NAN
	_lateral = NAN


## `state`: RiderDynamicState; `load`: the load estimate of the same sample; `prediction`: RiderPrediction or null.
func plan(state, load, prediction = null):
	var set_ = TaskSet.new()
	set_.timestamp = state.time
	var dt: float = state.time - _time if is_finite(_time) else 0.0
	if not is_finite(state.time) or dt < 0.0 or dt > MAX_GAP:
		reset()
		dt = 0.0
	var fresh: bool = load != null and load.valid and load.time == state.time and state.is_valid("orientation") \
		and state.is_valid("linear_accel")
	set_.state_validity = fresh
	var forecasts: Dictionary = Policy.approve(prediction, state)
	var unavailable: Array = []
	for field in state.FIELDS:
		if not state.is_valid(field):
			unavailable.append(field)

	# Measured loading. World frame keeps cornering visible: in a coordinated turn the chassis lateral part is near zero.
	var decel: float = NAN
	var lateral_left: float = NAN
	var g_world: Vector3 = Vector3(NAN, NAN, NAN)
	var turn_rate: float = NAN
	var mismatch: float = NAN
	var trend: float = 0.0
	var lateral_trend: float = 0.0
	var trend_contribution: float = 0.0
	var effective_lateral: float = NAN
	var roll_rate: float = NAN
	var pitch_rate: float = NAN
	if fresh:
		var q: Quaternion = state.orientation
		g_world = q * load.apparent_gravity
		var forward: Vector3 = q * Vector3.FORWARD
		forward.y = 0.0
		forward = forward.normalized()
		var accel_world: Vector3 = q * state.linear_accel
		lateral_left = accel_world.dot(Vector3.UP.cross(forward))
		decel = state.linear_accel.z  # +Z is rearwards: positive while braking, independent of chassis attitude
		if state.is_valid("angular_velocity"):
			turn_rate = (q * state.angular_velocity).y
		if state.is_valid("roll"):
			mismatch = state.roll - atan2(lateral_left, -g_world.y)
		if dt > 0.0 and is_finite(_decel):
			trend = (decel - _decel) / dt
			lateral_trend = (lateral_left - _lateral) / dt
	_decel = decel
	_lateral = lateral_left
	if fresh:
		trend_contribution = clampf(lateral_trend * TREND_LEAD, -1.0, 1.0)
		effective_lateral = lateral_left + trend_contribution
		if state.is_valid("angular_velocity"):
			var rates: Vector2 = Predictor.attitude_rates(state.orientation, state.angular_velocity)
			roll_rate = rates.x
			pitch_rate = rates.y

	var braking: float = NAN
	var driving: float = NAN
	var vertical: float = NAN
	if fresh:
		var lead: float = clampf(trend * TREND_LEAD, -1.0, 1.0)
		braking = clampf((decel + maxf(lead, 0.0) - DEAD) / (FULL - DEAD), 0.0, 1.0)
		driving = clampf((-decel - DEAD) / (FULL - DEAD), 0.0, 1.0)
		vertical = clampf((load.magnitude - G - DEAD) / (FULL - DEAD), 0.0, 1.0)

	# Supports.
	var held: Dictionary = {}
	for pair in [["left_peg", "peg_held_left"], ["right_peg", "peg_held_right"], ["left_grip", "grip_held_left"],
			["right_grip", "grip_held_right"]]:
		held[pair[0]] = state.is_valid(pair[1]) and bool(state.get(pair[1]))
	held["seat"] = state.is_valid("seat_load")
	var legs: float = (float(held.left_peg) + float(held.right_peg)) * 0.5
	var arms: float = (float(held.left_grip) + float(held.right_grip)) * 0.5

	# Event readiness: only with an evaluated environment; the best event that passes every gate.
	var ready: float = NAN
	var event_id: int = -1
	var event_time: float = NAN
	var environment: String = prediction.environment_status if prediction != null and prediction.time == state.time else "UNKNOWN"
	var why: String = ""
	if environment == "UNKNOWN":
		why = "environment UNKNOWN: not evaluated, incomplete, unsupported or stale"
	elif not (state.is_valid("roll") and state.is_valid("forward_speed")):
		why = "roll or speed unavailable"
	var event_valid: bool = why.is_empty()
	var seen: Array = []
	if prediction != null and prediction.time == state.time:
		for event in prediction.events:
			var t: float = event.time_to_contact
			var window: float = clampf((t - 0.05) / 0.2, 0.0, 1.0) * clampf((1.5 - t) / 0.5, 0.0, 1.0) if is_finite(t) else 0.0
			var upright: float = clampf((0.6 - absf(state.roll)) / 0.25, 0.0, 1.0) if state.is_valid("roll") else 0.0
			var rejection: PackedStringArray = []
			if not event.accepted:
				rejection.append("not accepted by the estimator (unknown or stale)")
			if event.observations < 3:
				rejection.append("%d of 3 agreeing observations" % event.observations)
			if window <= 0.0:
				rejection.append("outside the 0.05 to 1.5 s time window")
			if legs < 1.0:
				rejection.append("a foot peg is not held")
			if arms <= 0.0:
				rejection.append("no grip held")
			if upright <= 0.0:
				rejection.append("leaned too far")
			if not (state.is_valid("forward_speed") and state.forward_speed > 2.0):
				rejection.append("too slow")
			var value: float = 0.0
			if event_valid and event.usable and rejection.is_empty():
				value = window * clampf(event.height / 0.08, 0.0, 1.0) * event.confidence * upright * arms
			seen.append({"identity": event.id, "observations": event.observations, "accepted": event.accepted,
				"known": event.known, "usable": event.usable, "age": event.age, "time_to_contact": t, "height": event.height,
				"length": event.length, "confidence": event.confidence, "estimator_confidence": event.estimator_confidence,
				"source_ids": event.source_ids, "estimator_reasons": event.reasons, "rejection": rejection, "readiness": value,
				"window_factor": window, "upright_factor": upright})
			if event_valid and value > ready if is_finite(ready) else event_valid:
				ready = value
				event_id = event.id if value > 0.0 else -1
				event_time = t if value > 0.0 else NAN
	if event_valid and not is_finite(ready):
		ready = 0.0
	if event_valid and ready <= 0.0:
		why = "path evaluated clear" if environment == "CLEAR" else "no event passes every gate"

	# Objectives. The two arms' share of braking falls back on trunk and legs when a hand is off.
	var total: float = maxf(braking, 0.6 * driving) if fresh else NAN
	var target: Dictionary = {
		"com_x": lateral_target(effective_lateral) if fresh else NAN,
		"com_z": MAX_REARWARD * (braking - 0.5 * driving) if fresh else NAN,
		"brace": total,
		"trunk": clampf(total * (1.3 - 0.3 * arms), 0.0, 1.0) if fresh else NAN,
		"hip": clampf(total * (1.2 - 0.2 * arms), 0.0, 1.0) if fresh else NAN,
		"leg": clampf(maxf(braking, vertical) * (1.3 - 0.3 * arms), 0.0, 1.0) * float(legs > 0.0) if fresh else NAN,
		"arm": 0.6 * total * arms if fresh else NAN,
		"tuck": clampf((state.forward_speed - 20.0) / 15.0, 0.0, 1.0) * (1.0 - total) if fresh else NAN,
		"stand": ready * (1.0 - braking) if fresh and event_valid else NAN,
		"crouch": maxf(vertical, 0.5 * ready if event_valid else 0.0) if fresh else NAN,
	}
	var value: Dictionary = {}
	var rate: Dictionary = {}
	for key in target:
		var goal: float = target[key]
		if not is_finite(goal):
			_out.erase(key)
			value[key] = NAN
			rate[key] = NAN
			continue
		var old: float = _out.get(key, 0.0)
		var up: float = COM_RATE if key.begins_with("com") else RISE_RATE
		var down: float = COM_RATE if key.begins_with("com") else FALL_RATE
		var next: float = old + clampf(goal - old, -down * dt, up * dt)
		rate[key] = (next - old) / dt if dt > 0.0 else 0.0
		_out[key] = next
		value[key] = next

	var nan3 := Vector3(NAN, NAN, NAN)
	var balance_confidence: float = 1.0 / (1.0 + pow(mismatch / 0.15, 2.0)) if is_finite(mismatch) else 0.0
	set_.balance = {
		"valid": fresh and balance_confidence > 0.0, "confidence": balance_confidence, "priority": 0.8,
		"desired_com_displacement": Vector3(value.com_x, 0.0, value.com_z) if fresh else nan3,
		"desired_com_velocity": Vector3(rate.com_x, 0.0, rate.com_z) if fresh else nan3,
		"torso_objective": {"lateral_shift": 0.6 * value.com_x, "rearward_shift": 0.3 * value.com_z, "forward_intensity": value.tuck},
		"pelvis_objective": {"lateral_shift": value.com_x, "rearward_shift": value.com_z},
		"measurements": {"apparent_gravity_world": g_world, "lateral_accel_left": lateral_left, "roll": state.roll,
			"pitch": state.pitch, "turn_rate": turn_rate, "angular_accel": state.angular_accel, "decel": decel,
			"roll_minus_load_angle": mismatch, "roll_rate": roll_rate, "pitch_rate": pitch_rate,
			"steering_angle": state.steering_angle, "steering_rate": state.steering_rate, "forward_speed": state.forward_speed,
			"long_accel_forward": -decel},
		"unscaled_x": -COM_HEIGHT * LEAN_SHARE * lateral_left / G if fresh else NAN, "target_x": target.com_x,
		"contributions": {"frame": "chassis axes, offset from the seated neutral; NOT world space and NOT the measured COM",
			"lateral_accel_left": lateral_left, "lateral_trend": lateral_trend if fresh else NAN,
			"trend_contribution": trend_contribution if fresh else NAN, "effective_lateral": effective_lateral,
			"target_from_measured_x": lateral_target(lateral_left) if fresh else NAN, "target_x": target.com_x,
			"final_x": value.com_x, "z_from_braking": MAX_REARWARD * braking if fresh else NAN,
			"z_from_driving": -0.5 * MAX_REARWARD * driving if fresh else NAN, "target_z": target.com_z, "final_z": value.com_z},
		"constraints": {"max_lateral": MAX_LATERAL, "max_rearward": MAX_REARWARD, "max_rate": COM_RATE},
	}
	var brace: float = value.brace
	var moving: float = 0.0
	for key in ["brace", "tuck", "crouch", "stand"]:
		moving = maxf(moving, absf(rate[key]) / RISE_RATE if is_finite(rate[key]) else 0.0)
	set_.posture = {
		"valid": fresh, "priority": 0.5,
		"neutral": 1.0 - maxf(maxf(brace, value.tuck), maxf(value.crouch, value.stand if is_finite(value.stand) else 0.0)) if fresh else NAN,
		"tuck": value.tuck, "crouch": value.crouch, "stand": value.stand, "brace": brace,
		"transition": moving if fresh else NAN,
	}
	set_.bracing = {"valid": fresh, "priority": 1.0 if fresh and brace > 0.3 else 0.6, "total_demand": brace,
		"trunk_demand": value.trunk, "hip_demand": value.hip, "leg_support_demand": value.leg, "arm_support_demand": value.arm,
		"inputs": {"decel": decel, "decel_trend": trend, "braking": braking, "driving": driving, "vertical": vertical,
			"apparent_gravity_magnitude": load.magnitude if fresh else NAN, "leg_availability": legs, "arm_availability": arms}}
	set_.support = _support(state, held, value, lateral_left)
	set_.event_readiness = {"validity": event_valid, "priority": 0.3, "standing_readiness": ready, "event_identity": event_id,
		"time_to_event": event_time, "environment": environment, "reason": why, "events": seen,
		"clear_time": prediction.clear_time if prediction != null else 0.0,
		"braking_factor": 1.0 - braking if fresh else NAN}
	set_.overall_confidence = balance_confidence if fresh else 0.0
	set_.diagnostics = {
		"apparent_gravity_chassis": load.apparent_gravity if fresh else nan3, "apparent_gravity_world": g_world,
		"support_force": load.support_force if fresh and load.support_valid else nan3,
		"support_moment": load.support_moment if fresh and load.support_valid else nan3,
		"support_estimate_valid": fresh and load.support_valid,
		"active_measurements": ["orientation", "linear_accel", "angular_velocity", "roll", "forward_speed", "support"] if fresh else [],
		"unavailable_signals": unavailable,
		"prediction_eligibility": forecasts,
		"task_limitations": ["no allocation: objectives may compete", "gains are unvalidated design values",
			"pitch-induced gravity is not part of the brace demand", "event timing and identity are imperfect"],
	}
	_time = state.time
	return set_


## Role weights over the available contacts (they add to 1). Braking moves weight to pegs and grips, standing takes it off
## the seat, cornering favours the outside peg.
func _support(state, held: Dictionary, value: Dictionary, lateral_left: float) -> Dictionary:
	var brace: float = value.brace if is_finite(value.brace) else 0.0
	var stand: float = value.stand if is_finite(value.stand) else 0.0
	var corner: float = clampf(lateral_left / G, -1.0, 1.0) if is_finite(lateral_left) else 0.0
	var weights: Dictionary = {
		"seat": 0.5 * (1.0 - stand),
		"left_peg": 0.15 + 0.1 * brace + 0.2 * stand + 0.1 * maxf(-corner, 0.0),
		"right_peg": 0.15 + 0.1 * brace + 0.2 * stand + 0.1 * maxf(corner, 0.0),
		"left_grip": 0.1 + 0.05 * brace, "right_grip": 0.1 + 0.05 * brace,
	}
	var fields: Dictionary = {"seat": "seat_load", "left_peg": "peg_load_left", "right_peg": "peg_load_right",
		"left_grip": "grip_load_left", "right_grip": "grip_load_right"}
	var sum: float = 0.0
	for name in weights:
		sum += weights[name] if held[name] else 0.0
	var out: Dictionary = {}
	for name in weights:
		var load_n: float = state.get(fields[name])
		var known: bool = state.is_valid(fields[name])
		out[name] = {"available": held[name], "loaded": known and load_n > 1.0, "load_n": load_n if known else NAN,
			"role": weights[name] / sum if held[name] and sum > 0.0 else 0.0}
	return out
