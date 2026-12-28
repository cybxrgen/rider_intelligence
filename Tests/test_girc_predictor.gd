extends "res://Tests/sim_test_case.gd"
## GIRC Stage 2: MotorcycleMotionPredictor. Accuracy is measured by Tools/girc_prediction_eval.gd, not asserted here.

const Predictor = preload("res://Simulation/Rider/girc/motorcycle_motion_predictor.gd")
const Base = preload("res://Simulation/Rider/rider_trajectory_predictor.gd")
const Dynamic = preload("res://Simulation/Rider/girc/rider_dynamic_state.gd")
const Estimator = preload("res://Simulation/Rider/girc/motorcycle_state_estimator.gd")
const Motion = preload("res://Simulation/Rider/rider_motion_state.gd")
const Rig = preload("res://Tests/prediction_rig.gd")
const EncounterRig = preload("res://Tests/encounter_rig.gd")
const EncounterEstimator = preload("res://Simulation/Rider/rider_environment_encounter_estimator.gd")

const DT: float = 1.0 / 120.0


## Consistent motion + dynamic state at 20 m/s heading -Z: yaw_rate (+ left), coordinated lean, long accel, pitch.
func _states(time: float, yaw_rate: float = 0.0, accel: float = 0.0, pitch: float = 0.0) -> Array:
	var m = Motion.new()
	m.valid = true
	m.front_contact = Vector3(0, 0, -1.4)
	m.velocity = Vector3(0, 0, -20)
	m.yaw_rate = yaw_rate
	m.long_accel = accel
	m.long_accel_reliable = true
	m.history = 1.0
	m.lean = atan(20.0 * yaw_rate / 9.81)
	var q := Quaternion(Vector3.RIGHT, pitch) * Quaternion(Vector3.BACK, m.lean)
	var d = Dynamic.new()
	d.time = time
	d.put("orientation", q)
	d.put("roll", m.lean)
	d.put("pitch", pitch)
	d.put("yaw", 0.0)
	d.put("angular_velocity", q.inverse() * Vector3(0, yaw_rate, 0))
	d.put("gravity", q.inverse() * Vector3(0, -9.81, 0))
	d.put("linear_accel", q.inverse() * Vector3(-20.0 * yaw_rate, 0, -accel))
	d.put("steering_angle", 0.0)
	d.put("steering_rate", 0.0)
	return [m, d]


func test_a_coordinated_turn() -> void:
	var s := _states(0.0, 0.3)
	var p = Predictor.new().predict_motion(s[0], s[1])
	var g: Vector3 = p.values.apparent_gravity[3]
	check_near(p.values.heading[3], 0.3, 1e-4, "heading after 1 s")
	check_near(g.x, 0.0, 1e-3, "no lateral load in the leaned frame")
	check_near(-g.y, 9.81 / cos(s[0].lean), 1e-3, "g / cos(lean)")
	check_near(p.values.roll[3], s[0].lean, 1e-4, "lean held")


func test_a2_lateral_load_is_persistence_and_unvalidated() -> void:
	var s := _states(0.0, 0.3)
	s[1].put("linear_accel", s[1].linear_accel + Vector3(1.5, 0, 0))  # measured lateral load the path model does not have
	var p = Predictor.new().predict_motion(s[0], s[1])
	var measured: float = s[1].gravity.x - s[1].linear_accel.x
	for k in p.HORIZONS.size():
		check_near(p.values.apparent_gravity[k].x, measured, 1e-4, "present value held")
		check_vec3_near(p.values.gravity_part[k] + p.values.inertial_part[k] + p.values.residual_part[k],
			p.values.apparent_gravity[k], 1e-4, "parts add up")
		check(not p.is_valid("apparent_gravity", k) and p.values.apparent_gravity[k].is_finite(), "diagnostic only")
	check(not p.LATERAL_LOAD_VALIDATED, "marked unvalidated")


func test_b_braking_and_parked_attitude() -> void:
	var s := _states(0.0, 0.0, -6.0)
	var p = Predictor.new().predict_motion(s[0], s[1])
	check_near(p.values.speed[2], 17.0, 1e-4, "speed after 0.5 s")
	check_near(-p.values.apparent_gravity[2].z, 6.0, 1e-3, "braking throws forwards")
	s = _states(0.0, 0.0, 0.0, 0.0864)
	p = Predictor.new().predict_motion(s[0], s[1])
	check_near(-p.values.gravity_part[2].z, -9.81 * sin(0.0864), 1e-3, "nose-up gravity projection preserved")
	check_vec3_near(p.values.inertial_part[2], Vector3.ZERO, 1e-4, "and is not an inertial load")


func test_c_attitude_rates_match_finite_difference() -> void:
	var q := Quaternion(Vector3.UP, 0.7) * Quaternion(Vector3.RIGHT, 0.3) * Quaternion(Vector3.BACK, 0.6)
	var omega := Vector3(0.4, -0.9, 0.5)
	var h: float = 1.0e-3
	var at := func(t: float) -> Vector2:
		var r: Quaternion = q * Quaternion(omega.normalized(), omega.length() * t)
		var up: Vector3 = r.inverse() * Vector3.UP
		return Vector2(atan2(up.x, up.y), asin((r * Vector3.FORWARD).y))
	var numeric: Vector2 = (at.call(h) - at.call(-h)) / (2.0 * h)
	var rates: Vector2 = Predictor.attitude_rates(q, omega)
	check_near(rates.x, numeric.x, 2e-3, "roll rate is not the z component")
	check_near(rates.y, numeric.y, 2e-3, "pitch rate is not the x component")


func test_d_path_is_the_base_predictor() -> void:
	var s := _states(0.0, 0.2, 2.0)
	var extended := Predictor.new()
	extended.predict_motion(s[0], s[1])
	var base := Base.new().predict(s[0])
	check(extended.prediction.rear.positions == base.rear.positions and extended.prediction.rear.times == base.rear.times,
		"same trajectory")
	check(extended.prediction.confidence == base.confidence, "same base confidence")


func test_e_validity_and_copies() -> void:
	var s := _states(0.0, 0.2)
	s[1].put_invalid("linear_accel")
	var predictor := Predictor.new()
	var p = predictor.predict_motion(s[0], s[1])
	check(not p.is_valid("apparent_gravity", 0) and is_nan(p.values.apparent_gravity[0].x), "no load without acceleration")
	check(p.is_valid("speed", 0) and p.is_valid("roll", 0), "other signals remain")
	var roll: float = p.values.roll[0]
	s[1].put("roll", 1.0)
	check(p.values.roll[0] == roll, "forecast holds copies, not the reusable state")
	s[0].valid = false
	p = predictor.predict_motion(s[0], s[1])
	for name in p.SIGNALS:
		check(p.confidence[name][0] == 0.0, "invalid motion: " + name)


func test_f_divergence_lowers_confidence_and_recovers() -> void:
	var predictor := Predictor.new()
	var calm := 0.0
	var jumped := 0.0
	var low := 1.0
	var p
	for i in 360:
		var s := _states(i * DT, 0.3 if i >= 120 and i < 180 else 0.0)
		p = predictor.predict_motion(s[0], s[1])
		if i == 119:
			calm = p.divergence
		if i >= 120 and i < 180:
			jumped = maxf(jumped, p.divergence)
			low = minf(low, p.confidence.yaw_rate[1])
	check(calm < 0.05, "consistent motion: no divergence (got %f)" % calm)
	check(jumped > 2.0 and low < 0.3, "sudden turn detected (%f, confidence %f)" % [jumped, low])
	check(p.divergence < 0.2, "recovers (got %f)" % p.divergence)


## Peak divergence in the second after t = 1 s, with `disturb` applied then. Also returns the final bodies.
func _run(steer: float, disturb: Callable) -> Dictionary:
	var rig = Rig.new(15.0)
	var estimator := Estimator.new()
	estimator.accel_filter_tau = 0.03
	var predictor := Predictor.new()
	var peak := 0.0
	for i in 240:
		if i == 120:
			disturb.call(rig)
		rig.bike.controls.set_inputs(0.15, 0.0, steer if i >= 120 else 0.0)
		rig.world.step()
		rig.record()
		var p = predictor.predict_motion(rig.log.back(), estimator.read(rig.bike, rig.rider))
		if i >= 120:
			peak = maxf(peak, p.divergence)
	return {"peak": peak, "world": rig.world}


func test_g_divergence_on_the_real_motorcycle() -> void:
	var control: float = _run(0.0, func(_r): pass).peak
	var cases: Dictionary = {
		"tyre": func(rig):
			rig.bike.set_tire_forces_enabled(false)
			rig.bike.chassis.linear_velocity += Vector3(1.0, 0, 0),
		"suspension": func(rig):
			rig.bike.rear_suspension.stiffness *= 0.2
			rig.bike.front_suspension.stiffness *= 3.0,
	}
	for name in cases:
		var peak: float = _run(0.0, cases[name]).peak
		print("divergence %s: %f (control %f)" % [name, peak, control])
		check(peak > control * 1.5 and peak > 0.5, "%s disturbance seen (%f vs %f)" % [name, peak, control])
	# A steering response the forecast did not contain: the command changes. (A 2 rad/s kick to the steering body is absorbed
	# by the gripped arms and does not rise above the control peak; see PROJECT_STATE.md.)
	var turned: float = _run(0.6, func(_r): pass).peak
	print("divergence new steering command: %f" % turned)
	check(turned > control * 1.5, "steering response change seen (%f vs %f)" % [turned, control])


func test_h_prediction_is_read_only() -> void:
	var watched = _run(0.3, func(_r): pass).world
	var plain = Rig.new(15.0)
	for i in 240:
		plain.bike.controls.set_inputs(0.15, 0.0, 0.3 if i >= 120 else 0.0)
		plain.world.step()
	for i in plain.world.bodies.size():
		var a = plain.world.bodies[i]
		var b = watched.bodies[i]
		check(a.position == b.position and a.orientation == b.orientation and a.linear_velocity == b.linear_velocity
			and a.angular_velocity == b.angular_velocity, "bit-identical body %d" % i)


func test_i_environment_events_are_carried_from_the_estimator() -> void:
	var rig = EncounterRig.new()
	rig.bump(-10.0, 0.05)
	var base = EncounterRig.prediction(10.0)
	var encounters = EncounterEstimator.new()
	for t in [0.0, DT, 2.0 * DT]:
		encounters.update(rig.adapter, base, t, t)
	var s := _states(2.0 * DT)
	s[0].velocity = Vector3(0, 0, -10)
	var p = Predictor.new().predict_motion(s[0], s[1], encounters)
	check(p.events.size() == 1 and p.events[0].usable, "one usable event")
	if p.events.size() == 1:
		check_near(p.events[0].time_to_contact, encounters.events[0].first_entry() - 2.0 * DT, 1e-6, "relative time")
		check_near(p.events[0].speed_at_contact, 10.0, 1e-4, "speed at contact")
	s[1].time = 1.0
	p = Predictor.new().predict_motion(s[0], s[1], encounters)
	check(p.events.size() == 1 and not p.events[0].usable and p.events[0].confidence == 0.0, "stale event not usable")
	rig.free_nodes()
