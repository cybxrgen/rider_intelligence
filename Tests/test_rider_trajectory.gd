extends "res://Tests/sim_test_case.gd"
## Stage 3A trajectory prediction: RiderMotionReader, RiderTrajectoryPredictor. Geometry expectations are closed forms of
## a circle and of uniformly accelerated motion written here. Tolerance 1e-4 m: float32 positions up to tens of metres.

const Rig = preload("res://Tests/prediction_rig.gd")
const Reader = preload("res://Simulation/Rider/rider_motion_reader.gd")
const State = preload("res://Simulation/Rider/rider_motion_state.gd")
const Predictor = preload("res://Simulation/Rider/rider_trajectory_predictor.gd")
const Prediction = preload("res://Simulation/Rider/rider_trajectory_prediction.gd")
const Sampler = preload("res://Simulation/Rider/rider_horizon_sampler.gd")
const MotionTap = preload("res://Simulation/Debug/rider_motion_tap.gd")
const Scene = preload("res://Scenes/rider_perception_test.gd")
const Provider = preload("res://Tests/synthetic_environment_provider.gd")

const WHEELBASE: float = 1.4


## Settled state heading -Z (left is -X) with the front contact one wheelbase ahead.
func _state(speed: float = 10.0, yaw_rate: float = 0.0, accel: float = 0.0) -> State:
	var s: State = State.new()
	s.valid = true
	s.rear_contact = Vector3(1.0, 0.0, 2.0)
	s.front_contact = s.rear_contact + Vector3(0.0, 0.0, -WHEELBASE)
	s.velocity = Vector3(0.0, 0.0, -speed)
	s.yaw_rate = yaw_rate
	s.yaw_rate_raw = yaw_rate
	s.long_accel = accel
	s.long_accel_reliable = true
	s.history = 1.0
	return s


func _predict(s: State) -> Prediction:
	return Predictor.new().predict(s)


func test_straight_line_front_and_rear_geometry() -> void:
	var s: State = _state(10.0)
	var p: Prediction = _predict(s)
	check(p.is_usable() and p.rear.count == p.front.count and p.rear.count > 10, "usable with matching paths")
	for i in p.rear.count:
		var d: float = 10.0 * p.rear.times[i]
		check_vec3_near(p.rear.positions[i], s.rear_contact + Vector3(0.0, 0.0, -d), 1.0e-4, "rear runs straight")
		check_vec3_near(p.front.positions[i], p.rear.positions[i] + Vector3(0.0, 0.0, -WHEELBASE), 1.0e-4, "front one wheelbase ahead")
	check_near(p.horizon, 2.0, 1.0e-9, "horizon")


func test_constant_yaw_rate_is_a_circle() -> void:
	var s: State = _state(10.0, 0.5)
	var p: Prediction = _predict(s)
	var radius: float = 20.0
	var centre: Vector3 = s.rear_contact + Vector3(-radius, 0.0, 0.0)  # positive yaw turns left
	for i in p.rear.count:
		check_near(p.rear.positions[i].distance_to(centre), radius, 1.0e-4, "rear on the circle")
		check_near(p.headings[i], 0.5 * p.rear.times[i], 1.0e-9, "heading = yaw_rate t")
		check_near(p.front.positions[i].distance_to(centre), sqrt(radius * radius + WHEELBASE * WHEELBASE), 1.0e-4, "front runs outside")
	check(p.rear.positions[p.rear.count - 1].x < s.rear_contact.x, "left turn goes to -X")
	var mirrored: Prediction = _predict(_state(10.0, -0.5))
	check(mirrored.rear.positions[mirrored.rear.count - 1].x > s.rear_contact.x, "right turn goes to +X")


func test_acceleration_and_braking_change_timing_not_shape() -> void:
	for accel in [3.0, -3.0]:
		var p: Prediction = _predict(_state(10.0, 0.3, accel))
		check(p.acceleration_used, "reliable acceleration is used")
		for i in p.rear.count:
			var t: float = p.rear.times[i]
			check_near(p.rear.distances[i], 10.0 * t + 0.5 * accel * t * t, 1.0e-6, "uniformly accelerated distance")
			check_near(p.headings[i], 0.03 * p.rear.distances[i], 1.0e-9, "curvature is unchanged by acceleration")


func test_braking_never_reverses() -> void:
	var p: Prediction = _predict(_state(4.0, 0.0, -8.0))
	var last: int = p.rear.count - 1
	check_near(p.rear.distances[last], 1.0, 1.0e-6, "stops at v^2 / 2a")
	check_near(p.horizon, 0.5, 1.0e-6, "covers only the time until the stop")
	for i in p.rear.count:
		check(p.rear.positions[i].z <= 2.0 + 1.0e-6, "never behind the start")


func test_unreliable_acceleration_falls_back_to_constant_speed() -> void:
	for case in ["flag", "nan"]:
		var s: State = _state(10.0, 0.0, 4.0)
		if case == "flag":
			s.long_accel_reliable = false
		else:
			s.long_accel = NAN
		var p: Prediction = _predict(s)
		check(p.is_usable() and not p.acceleration_used, "valid, constant speed (%s)" % case)
		check_near(p.rear.distances[p.rear.count - 1], 20.0, 1.0e-6, "10 m/s for 2 s")


func test_validity_reasons_give_empty_paths() -> void:
	var cases: Array = [[_state(0.0), Prediction.Validity.TOO_SLOW], [_state(0.9), Prediction.Validity.TOO_SLOW]]
	var airborne: State = _state()
	airborne.airborne = true
	var fallen: State = _state()
	fallen.lean = 1.3
	var sliding: State = _state()
	sliding.velocity = Vector3(5.0, 0.0, -5.0)
	var backwards: State = _state()
	backwards.velocity = Vector3(0.0, 0.0, 5.0)
	var invalid: State = _state()
	invalid.valid = false
	cases.append_array([[airborne, Prediction.Validity.AIRBORNE], [fallen, Prediction.Validity.FALLEN], [sliding, Prediction.Validity.SLIDING],
		[backwards, Prediction.Validity.SLIDING], [invalid, Prediction.Validity.INVALID_STATE], [null, Prediction.Validity.INVALID_STATE]])
	for field in ["rear_contact", "front_contact", "heading", "velocity"]:
		var s: State = _state()
		s.set(field, Vector3(NAN, 0.0, 0.0))
		cases.append([s, Prediction.Validity.INVALID_STATE])
	for field in ["yaw_rate", "yaw_accel", "yaw_noise", "accel_noise", "lean", "lean_rate"]:
		var s: State = _state()
		s.set(field, INF)
		cases.append([s, Prediction.Validity.INVALID_STATE])
	var predictor = Predictor.new()
	for c in cases:
		predictor.predict(_state())  # a good one first: nothing of it may survive
		var p: Prediction = predictor.predict(c[0])
		check(p.validity == c[1], "validity %d expected %d" % [p.validity, c[1]])
		check(p.rear.count == 0 and p.front.count == 0 and p.confidence_at(0.5) == 0.0, "nothing fabricated")


func test_ordering_and_finiteness() -> void:
	for s in [_state(1.0), _state(8.0, 0.6, -2.0), _state(30.0, -0.2, 3.0), _state(60.0)]:
		var p: Prediction = _predict(s)
		check(p.is_usable(), "usable")
		for i in range(1, p.rear.count):
			check(p.rear.times[i] > p.rear.times[i - 1] and p.front.times[i] == p.rear.times[i], "times increase and match")
			check(p.rear.distances[i] > p.rear.distances[i - 1] and p.front.distances[i] > p.front.distances[i - 1], "distances increase")
			check(p.rear.positions[i].is_finite() and p.front.positions[i].is_finite(), "finite")
		check(p.rear.times[0] == 0.0 and p.rear.distances[p.rear.count - 1] <= 60.0 + 1.0e-6, "starts now, bounded length")


func test_confidence_contract() -> void:
	var calm: Prediction = _predict(_state(15.0))
	for i in calm.rear.count:
		check(calm.confidence[i] >= 0.0 and calm.confidence[i] <= 1.0, "in [0, 1]")
		check(i == 0 or calm.confidence[i] <= calm.confidence[i - 1] + 1.0e-12, "never rises with horizon")
	check(calm.confidence_at(2.0) <= 0.5 + 1.0e-9, "a long horizon is never graded high")
	check(calm.confidence_at(0.5) > 0.9, "a calm short horizon is")
	check(calm.confidence_at(2.5) == 0.0 and calm.confidence_at(-0.1) == 0.0, "nothing outside the covered time")
	var reference: float = calm.confidence_at(1.0)
	for change in [["yaw_accel", 1.0], ["yaw_noise", 0.2], ["accel_noise", 4.0], ["lean_rate", 0.5], ["long_accel_reliable", false],
			["wheel_lifted", true], ["history", 0.1]]:
		var s: State = _state(15.0)
		s.set(change[0], change[1])
		var p: Prediction = _predict(s)
		check(p.is_usable() and p.confidence_at(1.0) < reference, "%s lowers confidence but stays valid" % change[0])


func test_determinism() -> void:
	var a: Prediction = _predict(_state(12.0, 0.4, 1.0))
	var b: Prediction = _predict(_state(12.0, 0.4, 1.0))
	check(a.rear.positions == b.rear.positions and a.front.positions == b.front.positions and a.rear.times == b.rear.times
		and a.confidence == b.confidence, "identical results")


func test_paths_feed_the_horizon_sampler() -> void:
	var p: Prediction = _predict(_state(10.0, 0.2))
	var profile = Sampler.new().sample(Provider.new(), p.rear)
	check(profile != null and profile.count == p.rear.count, "every predicted point is sampled")


## Turns the bike's bodies into a given yaw rate without stepping (test writes to bodies are stimuli).
func test_filter_initialisation_step_response_and_reset() -> void:
	var rig = Rig.new(10.0)
	var reader = Reader.new()
	var chassis = rig.bike.chassis
	chassis.angular_velocity = Vector3(0.0, 0.2, 0.0)
	var s: State = reader.read(rig.bike, Rig.DT)
	var first: float = s.yaw_rate
	check_near(first, s.yaw_rate_raw, 0.0, "first sample is taken as measured")
	check(not s.long_accel_reliable and s.history == 0.0, "no acceleration without history")
	chassis.angular_velocity = Vector3(0.0, 0.6, 0.0)
	for i in 12:
		s = reader.read(rig.bike, Rig.DT)
	var expected: float = s.yaw_rate_raw + (first - s.yaw_rate_raw) * exp(-12.0 * Rig.DT / reader.yaw_filter_tau)
	check_near(s.yaw_rate, expected, 1.0e-6, "first-order low-pass step response")
	check(s.yaw_accel > 0.0 and s.yaw_noise > 0.0, "a changing yaw rate is visible")
	var before: float = s.yaw_rate
	s = reader.read(rig.bike, NAN)
	check(s.yaw_rate == before, "a non-finite step leaves the filter alone")
	reader.reset()
	s = reader.read(rig.bike, Rig.DT)
	check(s.yaw_rate == s.yaw_rate_raw and s.history == 0.0, "reset forgets the history")
	for i in 60:
		s = reader.read(rig.bike, Rig.DT)
	check(s.long_accel_reliable, "reliable after the warm-up")
	chassis.angular_velocity = Vector3(NAN, 0.0, 0.0)
	check(not reader.read(rig.bike, Rig.DT).valid, "non-finite measurement is invalid")
	chassis.angular_velocity = Vector3.ZERO
	s = reader.read(rig.bike, Rig.DT)
	check(s.valid and s.history == 0.0, "and the filters start again")
	check(not reader.read(null, Rig.DT).valid, "no assembly is invalid")


func _snapshot(rig) -> Array:
	var out: Array = [rig.world.constraints.size(), rig.world.bodies.size()]
	for b in rig.world.bodies:
		out.append_array([b.position, b.orientation, b.linear_velocity, b.angular_velocity, b.force_accumulator, b.torque_accumulator])
	for name in rig.rider.controller.actuators:
		var a = rig.rider.controller.actuators[name]
		out.append_array([a.kp, a.kd, a.max_torque, a.effective_kp, a.effective_kd])
	out.append_array([rig.rider.controller.pose.get("_cmd_angle").duplicate(), rig.rider.controller.pose.get("_cmd_quat").duplicate()])
	return out


func test_reading_and_predicting_do_not_change_the_simulation() -> void:
	var observed = Rig.new(12.0)  # reads after every step
	var untouched = Rig.new(12.0)
	var predictor = Predictor.new()
	for i in 120:
		observed.run(Rig.DT, Rig.hold(0.2, 0.0, 0.5))
		var before: Array = _snapshot(observed)
		check(predictor.predict(observed.reader.read(observed.bike, 0.0)).is_usable(), "usable")
		check(_snapshot(observed) == before, "read and predict change nothing")
		untouched.bike.controls.set_inputs(0.2, 0.0, 0.5)
		untouched.world.step()
	check(_snapshot(observed) == _snapshot(untouched), "the same trajectory, bit for bit, as without a predictor")


func test_commands_do_not_enter_the_prediction() -> void:
	var rig = Rig.new(12.0)
	rig.run(1.0, Rig.hold(0.3, 0.0, 0.4))
	var results: Array = []
	for command in [[0.3, 0.0, 0.4], [0.0, 1.0, -1.0], [1.0, 0.0, 1.0]]:
		rig.bike.controls.set_inputs(command[0], command[1], command[2])
		var p: Prediction = Predictor.new().predict(Reader.new().read(rig.bike, Rig.DT))
		results.append([p.rear.positions.duplicate(), p.front.positions.duplicate(), p.rear.times.duplicate(), p.confidence.duplicate()])
	check(results[0] == results[1] and results[0] == results[2], "same physical state, same prediction")


## Bounds state the required improvement over straight-line extrapolation; they are not fitted to measured values.
func test_physical_turn_beats_straight_line_for_both_wheels() -> void:
	var rig = Rig.new(15.0)
	rig.run(7.0, Rig.hold(0.15, 0.0, 0.6))
	var turning = rig.evaluate(Predictor.new(), 480, 600, [1.0])
	for s in rig.log:
		s.yaw_rate = 0.0
	var straight = rig.evaluate(Predictor.new(), 480, 600, [1.0])
	for wheel in ["rear", "front"]:
		check(Rig.rms(turning[1.0][wheel].horizontal) < 0.5 * Rig.rms(straight[1.0][wheel].horizontal), "%s: under half the straight-line error" % wheel)
		check(Rig.rms(turning[1.0][wheel].horizontal) < 0.5, "%s: within the confidence tolerance at 1 s" % wheel)


## The debug tap: samples every step, judges an older prediction against what happened, and applies no force.
func test_motion_tap_compares_and_changes_nothing() -> void:
	var watched = Rig.new(12.0)
	var control = Rig.new(12.0)
	var tap = MotionTap.new(watched.bike)
	watched.world.add_force_provider(tap)
	for i in 300:
		for rig in [watched, control]:
			rig.bike.controls.set_inputs(0.2, 0.0, 0.4)
			rig.world.step()
	check(_snapshot(watched) == _snapshot(control), "bit-identical with and without the tap")
	var old: Dictionary = tap.judged()
	check(tap.steps == 300 and not old.is_empty() and tap.steps - old.step >= 240, "one sample per step, reference 2 s old")
	for h in [0.5, 1.0, 2.0]:
		var e: Dictionary = tap.errors(old, h, Rig.DT)
		check(e.has("rear") and e.has("front") and e.rear >= 0.0 and e.front < 20.0, "errors at %.1f s" % h)
	check(tap.errors(old, 2.4, Rig.DT).is_empty(), "nothing beyond the horizon")


func test_perception_scene_shows_the_prediction() -> void:
	var scene = Scene.new()
	(Engine.get_main_loop() as SceneTree).root.add_child(scene)
	if scene.world == null:
		scene._ready()
	check(scene.world.force_providers.has(scene.motion_tap), "tap registered")
	for body in scene.world.bodies:
		if not body.is_static():
			body.linear_velocity = Vector3(0.0, 0.0, -10.0)
	for i in 60:
		scene.world.step()
	scene._update_perception()
	check(scene._panel.text.contains("Stage 3A") and scene._panel.text.contains("VALID, horizon"), "panel reports the prediction")
	check(scene._panel.text.contains("MANUAL test input"), "the manual probe is still there")
	var key: InputEventKey = InputEventKey.new()
	key.keycode = KEY_F7
	key.pressed = true
	scene._unhandled_input(key)
	scene._update_perception()
	check(not scene.prediction_view.visible and not scene._panel.text.contains("Stage 3A"), "[F7] hides it")
	scene.get_parent().remove_child(scene)
	scene.free()
