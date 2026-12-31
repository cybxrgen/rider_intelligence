extends "res://Tests/sim_test_case.gd"
## Longitudinal intent and predictive posture: intent/delivery separation, ramps, forecast, gating, live ordering.

const Run = preload("res://Tests/girc_longitudinal/run.gd")
const Source = preload("res://Simulation/Rider/girc/rider_pose_source.gd")
const Intent = preload("res://Simulation/Rider/girc/rider_control_intent.gd")
const Anticipator = preload("res://Simulation/Rider/girc/rider_longitudinal_anticipator.gd")
const State = preload("res://Simulation/Rider/girc/rider_dynamic_state.gd")
const Scene = preload("res://Scenes/motorcycle_test.gd")
const DT: float = 1.0 / 120.0


func _rig(front_ramp: float = 0.6, rear_ramp: float = 0.2, speed: float = 20.0):
	var rig = Run.Rig.new(speed)
	rig.bike.controls.spec.front_brake_ramp_time = front_ramp
	rig.bike.controls.spec.rear_brake_ramp_time = rear_ramp
	return rig


func _intent(rig) -> Intent:
	return Intent.new().read(rig.bike, rig.world.simulation_time)


func test_a_one_ramp_per_control_front_and_rear_independent() -> void:
	var rig = _rig()
	rig.bike.controls.set_inputs(0.0, 0.0, 0.0, 0.0, 0.8, 0.8)
	for i in 12:
		rig.world.step()
	check_near(rig.bike.controls.front_lever, 12.0 * DT / 0.6, 1.0e-6, "front ramp only")
	check_near(rig.bike.controls.rear_lever, 12.0 * DT / 0.2, 1.0e-6, "rear ramp only")
	var i := _intent(rig)
	check(i.front_target == 0.8 and i.front_lever < 0.2, "request and delivery stay distinct")
	check_near(i.front_torque_limit, i.front_lever * i.front_torque_max, 1.0e-9, "limit = lever x max")
	for k in 96:
		rig.world.step()
	rig.bike.controls.set_inputs(0.0, 0.0, 0.0)
	rig.world.step()
	check_near(rig.bike.controls.front_lever, 0.8 - DT / 0.6, 1.0e-6, "release at the same rate")
	var instant = _rig(0.0, 0.0)
	instant.bike.controls.set_inputs(0.0, 0.5, 0.0)
	instant.world.step()
	check(instant.bike.controls.front_lever == 0.5 and instant.bike.controls.rear_lever == 0.5, "zero time is instant")


func test_b_throttle_request_is_recorded_without_a_second_ramp() -> void:
	check(Scene.THROTTLE_RATE_UP == 2.5 and Scene.THROTTLE_RATE_DOWN == 8.0, "scene rates unchanged")
	var rig = _rig()
	check(is_nan(_intent(rig).throttle_request), "unreported request is unavailable, not zero")
	check(rig.bike.controls.set_throttle_request(1.0, 2.5, 8.0), "accepted")
	rig.bike.controls.set_inputs(0.3, 0.0, 0.0)
	rig.world.step()
	check(rig.bike.controls.throttle == 0.3 and _intent(rig).throttle_request == 1.0, "delivered untouched")
	check(not rig.bike.controls.set_throttle_request(1.5, 2.5, 8.0), "invalid refused")


func test_c_brake_forecast_uses_torque_and_ramp() -> void:
	var a := Anticipator.brake_accel(1.0, 1.0, 250.0, 150.0, 0.31, 0.32, 270.0)
	check_near(a, 4.72, 0.05, "measured 4.66 at the default torques")
	check(Anticipator.brake_accel(1.0, 1.0, 100.0, 60.0, 0.31, 0.32, 270.0) < 0.5 * a, "less authority")
	check(Anticipator.brake_accel(1.0, 1.0, 0.0, 0.0, 0.31, 0.32, 270.0) == 0.0, "zero torque")
	check(Anticipator.brake_accel(1.0, 1.0, 600.0, 400.0, 0.31, 0.32, 270.0) <= Anticipator.TOTAL_LIMIT, "grip limit")
	var slow := Anticipator.predicted_lever(0.0, 1.0, 1.0 / 1.5, 1.0 / 1.5)
	check(Anticipator.predicted_lever(0.0, 1.0, 1.0 / 0.4, 1.0 / 0.4) > slow and slow > 0.0, "ramp shapes progression")
	check(Anticipator.predicted_lever(0.0, 0.5, 100.0, 100.0) == 0.5, "partial request is not full")


func test_d_invalid_inputs_and_standstill_give_no_anticipation() -> void:
	var rig = _rig(0.0, 0.0)
	rig.bike.controls.set_inputs(0.0, 1.0, 0.0)
	rig.world.step()
	var intent := _intent(rig)
	var state := State.new()
	state.time = intent.time
	state.put("forward_speed", 0.0)
	var a := Anticipator.new()
	for i in 60:
		a.compute(intent, state, rig.bike, 270.0, DT)
	check(a.braking == 0.0, "stationary brake claims nothing")
	state.put("forward_speed", 20.0)
	a.compute(intent, state, rig.bike, 270.0, DT)
	check(a.braking > 0.0 and a.braking <= Anticipator.RISE_RATE * DT + 1.0e-9, "gradual start")
	for bad in [[null, state], [intent, null]]:
		a.reset()
		a.compute(bad[0], bad[1], rig.bike, 270.0, DT)
		check(a.braking == 0.0 and a.status != "tracking", "unavailable: " + a.status)
	state.time += DT
	a.compute(intent, state, rig.bike, 270.0, DT)
	check(a.status != "tracking", "intent from another step refused")


func test_e_braking_anticipates_then_follows_measurement() -> void:
	var r: Dictionary = Run.ride({"name": "both", "rf": 0.8, "rr": 0.8, "seconds": 7.0})
	var s: Dictionary = Run.summary(r)
	check(not r.fault and s.t_brace >= 0.0 and s.t_brace < 0.02 and s.t_decel > 0.15, "prepares before deceleration")
	var mid: Dictionary = r.rows[240 + 36]
	check(mid.combined_z > mid.reactive_z + 0.01, "leads the measured response")
	var settled: Dictionary = r.rows[240 + 200]
	check_near(settled.combined_z, settled.reactive_z, 1.0e-6, "forecast hands over to measurement")
	check(absf(r.rows.back().combined_z) < 0.005, "relaxes after release")
	for row in r.rows:
		check(row.intent_time == row.time and absf(row.planned_com_x) < 0.001, "same step, no lateral posture")


func test_f_throttle_anticipates_forward_and_zero_torque_claims_nothing() -> void:
	var r: Dictionary = Run.ride({"name": "throttle", "seconds": 4.0})
	var row: Dictionary = r.rows[240 + 18]
	check(row.combined_z < row.reactive_z - 0.01, "leans forward ahead of acceleration")
	var none: Dictionary = Run.ride({"name": "both", "tf": 0.0, "tr": 0.0, "seconds": 3.0})
	for k in range(240, none.rows.size()):
		check(none.rows[k].anticipated_braking == 0.0, "no capacity, no forecast")


func test_g_reactive_without_intent_and_off_is_untouched() -> void:
	var rig = _rig()
	var source = Source.install(rig.rider)
	source.set_mode(Source.Mode.GIRC_LIVE)
	check(source.longitudinal == Source.Longitudinal.OFF, "off by default")
	source.set_longitudinal(Source.Longitudinal.PREDICTIVE)
	source.recording = true
	# Deceleration with no brake intent: an external rearward push.
	for i in 180:
		for b in rig.world.bodies:
			if b.mass > 0.0 and b.mass < 1.0e6:
				b.linear_velocity.z += 4.0 * DT
		rig.world.step()
	var row: Dictionary = source.rows.back()
	check(row.anticipated_braking == 0.0 and row.reactive_z > 0.01, "measured loading still braces (%s)" % row.reactive_z)
	for n in [rig.bike.controls.front_lever, rig.bike.controls.rear_lever, rig.bike.controls.last_front_brake_torque]:
		check(n == 0.0, "the rider operates no brake")


func test_h_lateral_objective_is_removed_from_a_copy() -> void:
	var rig = _rig()
	var source = Source.install(rig.rider)
	source.set_longitudinal(Source.Longitudinal.REACTIVE)
	var tasks = Source.TaskSet.new()
	tasks.timestamp = 1.0
	tasks.state_validity = true
	tasks.balance = {"valid": true, "confidence": 1.0, "desired_com_displacement": Vector3(0.06, 0.0, 0.02)}
	tasks.bracing = {"trunk_demand": 0.3, "leg_support_demand": 0.2}
	var out = source._longitudinal_tasks(State.new(), tasks, DT)
	check(out.balance.desired_com_displacement == Vector3(0.0, 0.0, 0.02), "lateral removed, longitudinal kept")
	check(is_equal_approx(tasks.balance.desired_com_displacement.x, 0.06), "planner data stays for diagnostics")
