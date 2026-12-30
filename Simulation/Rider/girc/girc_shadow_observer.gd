extends RefCounted
## Shadow pipeline for one motorcycle + rider: one snapshot per update -> load, forecast, (environment), task set. Reads
## only; publishes to nothing. Call observe() once per completed step. snapshot() describes the last update.

const Estimator = preload("res://Simulation/Rider/girc/motorcycle_state_estimator.gd")
const Load = preload("res://Simulation/Rider/girc/gravito_inertial_load_estimator.gd")
const Predictor = preload("res://Simulation/Rider/girc/motorcycle_motion_predictor.gd")
const Planner = preload("res://Simulation/Rider/girc/rider_task_planner.gd")
const Policy = preload("res://Simulation/Rider/girc/rider_prediction_policy.gd")
const Prediction = preload("res://Simulation/Rider/girc/rider_prediction.gd")
const Encounters = preload("res://Simulation/Rider/rider_environment_encounter_estimator.gd")
const Reader = preload("res://Simulation/Rider/rider_motion_reader.gd")

## Fixed steps between environment observations: 10 Hz at 120 Hz, the cadence the encounter estimator was evaluated at.
const ENVIRONMENT_STRIDE: int = 12
## Changed only by tests (to make an observation go stale).
var environment_stride: int = ENVIRONMENT_STRIDE
## Which step of each stride observes (0 .. stride - 1). Changed only by timing diagnostics.
var environment_phase: int = 0

var estimator: Estimator = Estimator.new()
var load: Load = Load.new()
var predictor: Predictor = Predictor.new()
var planner: Planner = Planner.new()
var reader: Reader = Reader.new()
var encounters: Encounters = Encounters.new()
var environment = null
var state
var prediction
var tasks
## Microseconds of the last update: state_load, prediction (without the environment), environment, planning.
var cost_us: Dictionary = {}
## Cost of the most recent environment observation (they happen every environment_stride steps).
var last_environment_us: int = 0
var _time: float = 0.0


func _init() -> void:
	estimator.accel_filter_tau = 0.03


## `provider` is a RiderEnvironmentProvider (null = no environment: readiness is then unavailable).
func attach_environment(provider) -> void:
	environment = provider
	encounters.reset()


func observe(bike, rider):
	var now: float = bike.world.simulation_time
	if tasks != null and now == _time:
		return tasks
	var t0: int = Time.get_ticks_usec()
	state = estimator.read(bike, rider)
	load.update_rider_points(bike, rider)
	load.estimate(state)
	var t1: int = Time.get_ticks_usec()
	var provider = null
	if environment != null and bike.world.step_count % environment_stride == environment_phase:
		provider = environment
		_update_footprints(bike)
	prediction = predictor.predict_motion(reader.read(bike, now - _time), state, encounters if environment != null else null, provider)
	_time = now
	var t2: int = Time.get_ticks_usec()
	tasks = planner.plan(state, load, prediction)
	cost_us = {"state_load": t1 - t0, "prediction": t2 - t1 - predictor.environment_cost_us,
		"environment": predictor.environment_cost_us, "planning": Time.get_ticks_usec() - t2}
	if provider != null:
		last_environment_us = predictor.environment_cost_us
	return tasks


func _update_footprints(bike) -> void:
	for pair in [[bike.front_wheel_contact, encounters.front_footprint, bike.config.front_wheel_radius, bike.config.front_wheel_width],
			[bike.rear_wheel_contact, encounters.rear_footprint, bike.config.rear_wheel_radius, bike.config.rear_wheel_width]]:
		pair[1].radius = pair[2]
		pair[1].half_width = pair[3] * 0.5
		if pair[0] != null and pair[0].has_method("max_penetration") and pair[0].is_touching():
			pair[1].deflection = pair[0].max_penetration()


## The vertical-load hazard verdict of the prediction-use policy for the last update ("" = none).
func predictor_policy_hazard() -> String:
	return Policy.vertical_hazard(prediction) if prediction != null else "no prediction"


## A structured, independent copy of the last update, for display and recording. {} before the first.
func snapshot() -> Dictionary:
	if tasks == null:
		return {}
	var measured: Dictionary = {}
	for field in state.FIELDS:
		var info: Array = state.FIELDS[field]
		measured[field] = {"value": state.get(field), "frame": info[0], "unit": info[1], "sign": info[2],
			"valid": state.is_valid(field), "confidence": state.confidence[field]}
	var forecasts: Array = []
	var approved: Dictionary = tasks.diagnostics.prediction_eligibility
	for name in Policy.RULES:
		for k in Prediction.HORIZONS.size():
			var h: float = Prediction.HORIZONS[k]
			if h < Policy.RULES[name][0] - 1.0e-9 or h > Policy.RULES[name][1] + 1.0e-9:
				continue
			var permitted: bool = approved.approved.any(func(f): return f.signal == name and f.horizon == h)
			forecasts.append({"signal": name, "horizon": h, "value": prediction.values[name][k],
				"valid": prediction.is_valid(name, k), "confidence": prediction.confidence[name][k], "permitted": permitted,
				"rejected_because": approved.rejected.get(name, "")})
	var events: Array = tasks.event_readiness.events.duplicate(true)
	return {
		"time": tasks.timestamp, "state_valid": tasks.state_validity, "confidence": tasks.overall_confidence,
		"frames": "chassis: +X right, +Y up, -Z forward, origin at chassis COM; world: +Y up; SI units",
		"measured": measured,
		"load": {"apparent_gravity_chassis": tasks.diagnostics.apparent_gravity_chassis,
			"apparent_gravity_world": tasks.diagnostics.apparent_gravity_world, "magnitude": load.magnitude,
			"longitudinal": load.longitudinal, "lateral": load.lateral, "vertical": load.vertical,
			"support_valid": tasks.diagnostics.support_estimate_valid, "coverage": load.coverage,
			"support_force": tasks.diagnostics.support_force},
		"prediction": {"base_validity": prediction.validity, "divergence": prediction.divergence, "forecasts": forecasts,
			"rejected": approved.rejected.duplicate(), "lateral_load": "measured only; no validated forecast",
			"used_by_objectives": false},
		"balance": tasks.balance.duplicate(true), "posture": tasks.posture.duplicate(true),
		"bracing": tasks.bracing.duplicate(true), "support": tasks.support.duplicate(true),
		"event_readiness": tasks.event_readiness.duplicate(true),
		"environment": {"status": tasks.event_readiness.environment, "attached": environment != null,
			"age": prediction.environment_age, "clear_time": prediction.clear_time, "events": events,
			"segment_queries": encounters.segment_queries, "intersections": encounters.intersections,
			"update_us": last_environment_us, "stride_steps": environment_stride},
		"unavailable": tasks.diagnostics.unavailable_signals.duplicate(),
		"limitations": tasks.diagnostics.task_limitations.duplicate(),
		"parameters": Planner.parameters(), "cost_us": cost_us.duplicate(),
	}


## One flat record of the current update, for logging.
func row() -> Dictionary:
	var t = tasks
	var com: Vector3 = t.balance.desired_com_displacement
	var eligibility: Dictionary = t.diagnostics.prediction_eligibility
	var approved: PackedStringArray = []
	for f in eligibility.approved:
		approved.append("%s@%s" % [f.signal, f.horizon])
	var rejected: PackedStringArray = []
	for name in eligibility.rejected:
		rejected.append("%s:%s" % [name, eligibility.rejected[name]])
	var w: Vector3 = t.diagnostics.apparent_gravity_world
	var c: Vector3 = t.diagnostics.apparent_gravity_chassis
	var roles: PackedStringArray = []
	for name in t.support:
		roles.append("%s=%.2f%s" % [name, t.support[name].role, "" if t.support[name].available else "(off)"])
	return {"time": t.timestamp, "valid": int(t.state_validity), "confidence": t.overall_confidence,
		"speed": state.forward_speed, "roll": state.roll, "pitch": state.pitch, "steering": state.steering_angle,
		"g_chassis_x": c.x, "g_chassis_y": c.y, "g_chassis_z": c.z, "g_world_x": w.x, "g_world_y": w.y, "g_world_z": w.z,
		"decel": t.balance.measurements.decel, "lateral_left": t.balance.measurements.lateral_accel_left,
		"com_x": com.x, "com_z": com.z, "brace": t.bracing.total_demand, "trunk": t.bracing.trunk_demand,
		"leg": t.bracing.leg_support_demand, "arm": t.bracing.arm_support_demand, "tuck": t.posture.tuck,
		"crouch": t.posture.crouch, "stand": t.posture.stand, "neutral": t.posture.neutral,
		"support": " ".join(roles), "approved": " ".join(approved), "rejected": " ".join(rejected)}
