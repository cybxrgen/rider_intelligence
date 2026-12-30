extends "res://Simulation/Rider/rider_trajectory_predictor.gd"
## RiderTrajectoryPredictor extended with attitude, steering and load forecasts. The path, timing and validity rules are
## the base class's, unchanged. Read-only; no player input is used.
##
## Model (t = horizon):
##   speed     v + a t (a = the reader's long_accel while reliable and held, else 0)
##   heading   base curvature x distance;  yaw_rate = curvature x speed(t)
##   roll, pitch, steering   x + rate tau (1 - exp(-t/tau)): the present rate dies out with time constant tau (0 = hold)
##   apparent gravity        gravity_part (g in the predicted chassis attitude)
##                         + inertial_part (minus the path's along and turning acceleration)
##                         + residual_part (measured g_app minus the model at t = 0, decaying with residual_tau)
##             LATERAL (x) is not forecast: it is the present measured value (persistence) at every horizon, and
##             residual_part.x is whatever makes the three parts add up to it. Stage 2.1 found no model that beat
##             persistence in every manoeuvre group. apparent_gravity, inertial_part and residual_part carry confidence 0:
##             diagnostic only, not validated for planner use.
## Not modelled: suspension, tyre forces, bumps, rider motion, a change of the commanded manoeuvre. The base path keeps
## its frozen steering articulation. Ground events are carried along; their effect on motion or load is not predicted.
##
## Call once per completed step: divergence compares the forecast made FORECAST seconds ago with the present.

const Dynamic = preload("res://Simulation/Rider/girc/rider_dynamic_state.gd")
const RiderPrediction = preload("res://Simulation/Rider/girc/rider_prediction.gd")

## Time constants (s), chosen on the TUNING manoeuvres only (Tools/girc_prediction_eval.gd).
var roll_tau: float = 0.4
var pitch_tau: float = 0.05
var steering_tau: float = 0.0
var residual_tau: float = 0.2

## Divergence: forecast age judged, error that counts as one unit, and how long a past error is remembered.
const FORECAST: float = 0.25
const SCALE: Dictionary = {"speed": 0.3, "yaw_rate": 0.08, "roll": 0.05, "steering": 0.02}
var divergence_memory: float = 0.3

var forecast: RiderPrediction = RiderPrediction.new()

var _pending: Array = []
var _divergence: float = 0.0
var _last_time: float = NAN


func reset() -> void:
	_pending.clear()
	_divergence = 0.0
	_last_time = NAN
	forecast.clear()


## Cost of the last encounter update made here (microseconds); 0 if none was made.
var environment_cost_us: int = 0


## `motion` is a RiderMotionState and `dyn` a RiderDynamicState of the SAME step. `encounters` (optional) is a
## RiderEnvironmentEncounterEstimator. With a `provider`, it is updated here once, along the path made from this sample;
## without one it must already be up to date. This class samples nothing itself.
func predict_motion(motion, dyn, encounters = null, provider = null) -> RiderPrediction:
	var out: RiderPrediction = forecast
	var path = predict(motion)
	out.clear()
	out.validity = path.validity
	var now: float = dyn.time
	out.time = now
	environment_cost_us = 0
	if encounters != null and is_finite(now):
		if provider != null:
			var started: int = Time.get_ticks_usec()
			encounters.update(provider, path, now, now)
			environment_cost_us = Time.get_ticks_usec() - started
		out.environment_attached = true
		out.environment_age = now - encounters.observation_time
		out.clear_time = encounters.clear_time
		out.environment_status = ["UNKNOWN", "CLEAR", "ENCOUNTERS"][[encounters.Horizon.UNKNOWN, encounters.Horizon.CLEAR,
			encounters.Horizon.ENCOUNTERS].find(encounters.status_at(now))]
	if not is_finite(now) or (is_finite(_last_time) and (now < _last_time or now - _last_time > 0.05)):
		_pending.clear()
		_divergence = 0.0
	if not path.is_usable() or not is_finite(now):
		_pending.clear()
		_divergence = 0.0
		_last_time = now
		out.divergence = 0.0
		return out
	if now != _last_time:
		_judge(motion, dyn, now)
	_last_time = now
	out.divergence = _divergence
	var trust: float = 1.0 / (1.0 + _divergence * _divergence)
	if motion.wheel_lifted or motion.history < settle_time:
		trust *= unusual_factor

	var speed: float = motion.velocity.length()
	var accel: float = motion.long_accel if path.acceleration_used else 0.0
	var held: float = _held(speed, accel)
	var roll: float = dyn.roll if dyn.is_valid("roll") else NAN
	var pitch: float = dyn.pitch if dyn.is_valid("pitch") else NAN
	var yaw: float = dyn.yaw if dyn.is_valid("yaw") else NAN
	var steering: float = dyn.steering_angle if dyn.is_valid("steering_angle") else NAN
	var steering_rate: float = dyn.steering_rate if dyn.is_valid("steering_rate") else NAN
	var roll_rate: float = NAN
	var pitch_rate: float = NAN
	if dyn.is_valid("angular_velocity") and dyn.is_valid("orientation"):
		var rates: Vector2 = attitude_rates(dyn.orientation, dyn.angular_velocity)
		roll_rate = rates.x
		pitch_rate = rates.y

	var gravity: Vector3 = Vector3(0.0, -GRAVITY, 0.0)
	var residual: Vector3 = Vector3(NAN, NAN, NAN)
	if dyn.is_valid("linear_accel") and dyn.is_valid("gravity"):
		gravity = dyn.orientation * dyn.gravity
		var model: Array = _load_at(gravity, yaw, pitch, roll, motion, accel, speed, path.curvature, 0.0, path.sideslip)
		residual = (dyn.gravity - dyn.linear_accel) - (model[0] + model[1])

	for k in RiderPrediction.HORIZONS.size():
		var t: float = RiderPrediction.HORIZONS[k]
		var score: float = confidence_ceiling(t) * trust
		var v: float = maxf(speed + accel * minf(t, held), 0.0)
		var heading: float = path.curvature * _travel(speed, accel, t)
		var r: float = _damped(roll, roll_rate, roll_tau, t)
		var p: float = _damped(pitch, pitch_rate, pitch_tau, t)
		out.put("speed", k, v, score)
		out.put("long_accel", k, accel if t < held else 0.0, score if path.acceleration_used else score * 0.5)
		out.put("heading", k, heading, score)
		out.put("yaw_rate", k, path.curvature * v, score)
		out.put("roll", k, r, score)
		out.put("roll_rate", k, roll_rate * exp(-t / roll_tau) if roll_tau > 0.0 else 0.0, score)
		out.put("pitch", k, p, score)
		out.put("steering", k, _damped(steering, steering_rate, steering_tau, t), score)
		if t <= path.horizon + 1.0e-9:
			out.put("position", k, _position(path.rear, t), path.confidence_at(t) * trust)
		var model: Array = _load_at(gravity, yaw + heading, p, r, motion, accel if t < held else 0.0, v, path.curvature,
			heading, path.sideslip)
		var rest: Vector3 = residual * (exp(-t / residual_tau) if residual_tau > 0.0 else 0.0)
		if is_finite(residual.x):
			rest.x = dyn.gravity.x - dyn.linear_accel.x - model[0].x - model[1].x
		out.put("gravity_part", k, model[0], score)
		out.put("inertial_part", k, model[1], 0.0)
		out.put("residual_part", k, rest, 0.0)
		out.put("apparent_gravity", k, model[0] + model[1] + rest, 0.0)
		out.put("vertical_load", k, -(model[0].y + model[1].y + rest.y), score)

	if encounters != null:
		for e in encounters.events:
			var item := RiderPrediction.Event.new()
			var entry: float = e.first_entry()
			item.id = e.id
			item.time_to_contact = entry - now if entry >= 0.0 else NAN
			item.speed_at_contact = maxf(speed + accel * clampf(entry - now, 0.0, held), 0.0) if entry >= 0.0 else NAN
			item.height = e.height
			item.length = e.length
			item.observations = e.observations
			item.accepted = encounters.accepted(e, now)
			item.known = e.reasons.is_empty()
			item.age = e.age(now)
			item.estimator_confidence = e.confidence
			item.source_ids = e.source_ids.duplicate()
			item.reasons = e.reasons.duplicate()
			item.usable = item.accepted and e.observations >= 3
			for wheel in [e.front, e.rear]:
				if wheel.present and not wheel.held and wheel.entry_time >= 0.0:
					item.intervals.append(Vector2(wheel.entry_time - now,
						wheel.exit_time - now if wheel.exit_time >= 0.0 else INF))
			item.confidence = e.confidence * trust if item.usable else 0.0
			out.events.append(item)

	_pending.append({"due": now + FORECAST, "speed": speed + accel * minf(FORECAST, held),
		"yaw_rate": path.curvature * maxf(speed + accel * minf(FORECAST, held), 0.0),
		"roll": _damped(roll, roll_rate, roll_tau, FORECAST), "steering": _damped(steering, steering_rate, steering_tau, FORECAST)})
	return out


## (roll rate, pitch rate) as Euler-angle rates, from the chassis-frame angular velocity.
static func attitude_rates(q: Quaternion, omega: Vector3) -> Vector2:
	var up: Vector3 = q.inverse() * Vector3.UP
	var up_rate: Vector3 = -omega.cross(up)
	var flat: float = up.x * up.x + up.y * up.y
	var forward: Vector3 = q * Vector3.FORWARD
	var forward_rate: Vector3 = (q * omega).cross(forward)
	var level: float = sqrt(maxf(1.0 - forward.y * forward.y, 0.0))
	if flat < 1.0e-6 or level < 1.0e-3:
		return Vector2(NAN, NAN)
	return Vector2((up.y * up_rate.x - up.x * up_rate.y) / flat, forward_rate.y / level)


func _judge(motion, dyn, now: float) -> void:
	var dt: float = now - _last_time if is_finite(_last_time) else 0.0
	_divergence *= exp(-maxf(dt, 0.0) / divergence_memory)
	while not _pending.is_empty() and _pending[0].due <= now + 1.0e-6:
		var past: Dictionary = _pending.pop_front()
		if now - past.due > 0.02:
			continue
		var seen: Dictionary = {"speed": motion.velocity.length(), "yaw_rate": motion.yaw_rate,
			"roll": dyn.roll if dyn.is_valid("roll") else NAN, "steering": dyn.steering_angle if dyn.is_valid("steering_angle") else NAN}
		for name in SCALE:
			var error: float = absf(past[name] - seen[name]) / SCALE[name]
			if is_finite(error):
				_divergence = maxf(_divergence, error)


static func _damped(value: float, rate: float, tau: float, t: float) -> float:
	return value + rate * tau * (1.0 - exp(-t / tau)) if tau > 0.0 else value


## [gravity in the chassis frame, minus the path acceleration in the chassis frame].
func _load_at(gravity: Vector3, yaw: float, pitch: float, roll: float, motion, accel: float, speed: float,
		curvature: float, turned: float, sideslip: float) -> Array:
	var q: Quaternion = Quaternion(Vector3.UP, yaw) * Quaternion(Vector3.RIGHT, pitch) * Quaternion(Vector3.BACK, roll)
	if not q.is_finite():
		return [Vector3(NAN, NAN, NAN), Vector3(NAN, NAN, NAN)]
	var direction: Vector3 = motion.heading.rotated(Vector3.UP, turned + sideslip)
	var world: Vector3 = direction * accel + Vector3.UP.cross(direction) * (speed * speed * curvature)
	var inv: Quaternion = q.inverse()
	return [inv * gravity, -(inv * world)]


## Rear contact position at time t along the base path.
static func _position(path, t: float) -> Vector3:
	if path.count < 2 or t > path.times[path.count - 1] + 1.0e-6:
		return Vector3(NAN, NAN, NAN)
	var i: int = 1
	while i < path.count - 1 and path.times[i] < t:
		i += 1
	var w: float = clampf((t - path.times[i - 1]) / maxf(path.times[i] - path.times[i - 1], 1.0e-9), 0.0, 1.0)
	return path.positions[i - 1].lerp(path.positions[i], w)
