extends RefCounted
## Shadow pipeline for one motorcycle + rider: one snapshot per update -> load, forecast, task set. Reads only; publishes
## to nothing. Call observe() once per completed step. `encounters` is an estimator the caller has already updated.

const Estimator = preload("res://Simulation/Rider/girc/motorcycle_state_estimator.gd")
const Load = preload("res://Simulation/Rider/girc/gravito_inertial_load_estimator.gd")
const Predictor = preload("res://Simulation/Rider/girc/motorcycle_motion_predictor.gd")
const Planner = preload("res://Simulation/Rider/girc/rider_task_planner.gd")
const Reader = preload("res://Simulation/Rider/rider_motion_reader.gd")

var estimator: Estimator = Estimator.new()
var load: Load = Load.new()
var predictor: Predictor = Predictor.new()
var planner: Planner = Planner.new()
var reader: Reader = Reader.new()
var state
var prediction
var tasks
var _time: float = 0.0


func _init() -> void:
	estimator.accel_filter_tau = 0.03


func observe(bike, rider, encounters = null):
	var now: float = bike.world.simulation_time
	if tasks != null and now == _time:
		return tasks
	state = estimator.read(bike, rider)
	load.update_rider_points(bike, rider)
	load.estimate(state)
	prediction = predictor.predict_motion(reader.read(bike, now - _time), state, encounters)
	_time = now
	tasks = planner.plan(state, load, prediction)
	return tasks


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
