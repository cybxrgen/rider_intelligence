extends RefCounted
## The ONLY route by which GIRC task generation may read a forecast. A positive confidence is not validation: eligibility
## comes from the Stage 2.1 held-out result (positive skill over persistence in every manoeuvre group, flat ground).
## Provisional evidence, not proof of control readiness. Everything not listed here must use the measured current value.

const RiderPrediction = preload("res://Simulation/Rider/girc/rider_prediction.gd")

## signal -> [first horizon s, last horizon s, permitted use]
const RULES: Dictionary = {
	"position": [0.1, 0.5, "limited path / environment preview"],
	"speed": [1.0, 2.0, "limited speed preview; no critical actuator decision"],
	"vertical_load": [0.1, 1.0, "shadow-only load preview"],
}
## Speeds of the held-out manoeuvres (m/s); outside them no forecast is approved.
const MIN_SPEED: float = 9.5
const MAX_SPEED: float = 30.0
## Entry-timing allowance (the accepted 40 ms envelope) around an event's predicted interval.
const EVENT_MARGIN: float = 0.04


## Why the vertical-load forecast may not be used, or "". Separate from standing readiness, which also needs three
## agreeing observations: here ONE fresh, known observation on the predicted path is enough.
static func vertical_hazard(prediction) -> String:
	# Unknown or stale is not clear. With no source attached there is no statement either way, and the forecast keeps
	# the tested flat-ground assumption.
	if prediction.environment_attached and prediction.environment_status == "UNKNOWN":
		return "environment UNKNOWN (incomplete, unsupported or stale): path not verified clear"
	var latest: float = RULES.vertical_load[1] + EVENT_MARGIN
	for event in prediction.events:
		if not event.accepted:
			continue
		# Events come from sampling the wheel corridors along the predicted path, so they are on it by construction.
		for interval in event.intervals:
			if interval.x <= latest and interval.y >= -EVENT_MARGIN:
				return "ground event on the path within the forecast window"
	return ""


## Returns {approved: [record], rejected: {signal: reason}}. A record is an independent copy: signal, time, horizon,
## value, valid, confidence (heuristic, uncalibrated), rule. `state` must be the sample the forecast was made from.
static func approve(prediction, state) -> Dictionary:
	var approved: Array = []
	var rejected: Dictionary = {}
	var reason: String = ""
	if prediction == null:
		reason = "no prediction"
	elif not (is_finite(prediction.time) and prediction.time == state.time):
		reason = "stale: not from this state sample"
	elif prediction.validity != 0:
		reason = "base trajectory invalid"
	elif not state.is_valid("forward_speed") or state.forward_speed < MIN_SPEED or state.forward_speed > MAX_SPEED:
		reason = "outside tested speed range"
	elif not (state.is_valid("front_contact") and state.front_contact and state.is_valid("rear_contact") and state.rear_contact):
		reason = "a wheel is not in contact"
	for name in RULES:
		var why: String = reason
		if why.is_empty() and name == "vertical_load":
			why = vertical_hazard(prediction)
		if not why.is_empty():
			rejected[name] = why
			continue
		var rule: Array = RULES[name]
		for k in RiderPrediction.HORIZONS.size():
			var horizon: float = RiderPrediction.HORIZONS[k]
			if horizon < rule[0] - 1.0e-9 or horizon > rule[1] + 1.0e-9 or not prediction.is_valid(name, k):
				continue
			approved.append({"signal": name, "time": prediction.time, "horizon": horizon, "value": prediction.values[name][k],
				"valid": true, "confidence": prediction.confidence[name][k], "rule": rule[2]})
	return {"approved": approved, "rejected": rejected}
