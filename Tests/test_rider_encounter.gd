extends "res://Tests/sim_test_case.gd"
## Rider intelligence Stage 3B-a: segment queries and the encounter estimator. Geometry tolerances are the assignment's
## (height 5 mm, edge 20 mm). Timing against measured tyre loads is in Tools/rider_encounter_eval.gd and test_h.

const Rig = preload("res://Tests/encounter_rig.gd")
const Shape = preload("res://Simulation/Scene/scene_shape.gd")
const Adapter = preload("res://Simulation/Scene/scene_layer_environment_adapter.gd")
const Provider = preload("res://Simulation/Rider/rider_environment_provider.gd")
const Sample = preload("res://Simulation/Rider/rider_surface_sample.gd")
const SegmentResult = preload("res://Simulation/Rider/rider_segment_result.gd")
const Estimator = preload("res://Simulation/Rider/rider_environment_encounter_estimator.gd")
const Encounter = preload("res://Simulation/Rider/rider_encounter.gd")
const Reader = preload("res://Simulation/Rider/rider_motion_reader.gd")
const Predictor = preload("res://Simulation/Rider/rider_trajectory_predictor.gd")


func _observe(rig, speed: float, yaw_rate: float = 0.0, now: float = 0.0) -> Estimator:
	var estimator: Estimator = Estimator.new()
	estimator.rear_footprint.half_width = 0.09
	estimator.update(rig.adapter, Rig.prediction(speed, yaw_rate), now, now)
	return estimator


func test_a_ramp_height_and_edges() -> void:
	for height in [0.03, 0.05, 0.08]:
		var rig = Rig.new()
		rig.bump(-6.0, height)
		var e: Estimator = _observe(rig, 8.0)
		check(e.events.size() == 1, "one compound event, got %d" % e.events.size())
		if e.events.size() == 1:
			var event: Encounter = e.events[0]
			check(event.status == Encounter.Status.KNOWN, "known: %s" % event.reasons)
			check(event.source_ids.size() == 2, "both wedges keep their own source id")
			for w in [event.front, event.rear]:
				check(w.present, "both wheels meet it")
				check_near(w.height, height, 0.005, "height")
				check_near(w.entry_position.z, -6.0, 0.02, "entry edge")
				check_near(w.exit_position.z, -6.5, 0.02, "exit edge")
		rig.free_nodes()


func test_b_tyre_footprint_and_narrow_objects() -> void:
	# [x of a 0.05 m wide object, front hit, rear hit]: it spans x +- 0.025; front corridor +-0.06, rear +-0.09.
	for case in [[0.0, true, true], [0.06, true, true], [-0.08, true, true], [0.10, false, true], [-0.10, false, true], [0.13, false, false], [-0.3, false, false]]:
		var rig = Rig.new()
		rig.bump(-6.0, 0.05, case[0], 0.05)
		var e: Estimator = _observe(rig, 8.0)
		var front: bool = e.events.size() == 1 and e.events[0].front.present
		var rear: bool = e.events.size() == 1 and e.events[0].rear.present
		check(front == case[1] and rear == case[2], "x = %s: front %s rear %s" % [case[0], front, rear])
		if not case[2]:
			check(e.horizon_status == Estimator.Horizon.CLEAR, "outside both footprints: clear")
		rig.free_nodes()


func test_c_short_object_between_path_points() -> void:
	# At 30 m/s the path points are 0.95 m apart; a 0.05 m long obstacle at many phases.
	for k in 12:
		var rig = Rig.new()
		var toe: float = -10.0 - 0.079 * k
		rig.add(Shape.Kind.BOX, 0.0, toe - 0.025, Vector3(1.0, 0.04, 0.05))
		var e: Estimator = _observe(rig, 30.0)
		check(e.events.size() == 1, "found at phase %d" % k)
		if e.events.size() == 1:
			check_near(e.events[0].front.entry_position.z, toe, 0.02, "entry edge at phase %d" % k)
			check_near(e.events[0].front.length, 0.05, 0.02, "length at phase %d" % k)
		rig.free_nodes()


func test_d_exact_against_column_sampling() -> void:
	# Rotated boxes and ramps: everything the dense column oracle finds lies inside the interval, and the interval is tight.
	var rng := RandomNumberGenerator.new()
	rng.seed = 7
	var checked: int = 0
	for k in 40:
		var rig = Rig.new()
		var kind: int = Shape.Kind.BOX if k % 2 == 0 else Shape.Kind.RAMP
		rig.add(kind, rng.randf_range(-0.2, 0.2), -2.0, Vector3(rng.randf_range(0.1, 0.6), rng.randf_range(0.03, 0.2), rng.randf_range(0.1, 0.6)), rng.randf_range(0.0, 360.0))
		var result: SegmentResult = SegmentResult.new()
		rig.adapter.query_segment(Vector3(0.0, 0.0, -1.0), Vector3(0.0, 0.0, -3.0), 0.09, -0.5, 1.0, 0.0, result)
		var low: float = INF
		var high: float = -INF
		var top: float = 0.0
		var sample: Sample = Sample.new()
		for i in 401:
			for j in 37:
				var s: float = i * 0.005
				rig.adapter.query(Vector3(-0.09 + j * 0.005, 0.0, -1.0 - s), 0.0, sample)
				if sample.surface != Sample.Surface.GROUND and sample.position.y > 1.0e-4:
					low = minf(low, s)
					high = maxf(high, s)
					top = maxf(top, sample.position.y)
		if high > -INF:
			checked += 1
			check(result.count == 1, "case %d found" % k)
			if result.count == 1:
				var i = result.intervals[0]
				check(i.s_enter <= low + 1.0e-4 and i.s_exit >= high - 1.0e-4, "case %d covers the oracle" % k)
				# The oracle is a 5 mm grid: a corner can fall between its points.
				check(low - i.s_enter < 0.02 and i.s_exit - high < 0.02, "case %d is tight (%s %s)" % [k, low - i.s_enter, i.s_exit - high])
				check(i.top >= top - 1.0e-4 and i.top - top < 0.005, "case %d height (%s %s)" % [k, i.top, top])
		rig.free_nodes()
	check(checked > 20, "enough cases intersect: %d" % checked)


func test_e_adjacent_and_separate_obstacles() -> void:
	var rig = Rig.new()
	rig.add(Shape.Kind.BOX, 0.0, -5.1, Vector3(1.0, 0.04, 0.2))
	rig.add(Shape.Kind.BOX, 0.0, -5.25, Vector3(1.0, 0.06, 0.2))  # overlaps the first
	rig.add(Shape.Kind.BOX, 0.0, -8.0, Vector3(1.0, 0.04, 0.2))
	var e: Estimator = _observe(rig, 8.0)
	check(e.events.size() == 2, "two events, got %d" % e.events.size())
	if e.events.size() == 2:
		check(e.events[0].source_ids.size() == 2 and e.events[1].source_ids.size() == 1, "sources preserved")
		check_near(e.events[0].height, 0.06, 0.005, "compound height is the highest")
		check_near(e.events[0].length, 0.35, 0.02, "compound length")
		check(e.events[0].id != e.events[1].id, "distinct identities")
	rig.free_nodes()


func test_f_validity_never_becomes_clear() -> void:
	var empty = Rig.new()
	var e: Estimator = _observe(empty, 8.0)
	check(e.horizon_status == Estimator.Horizon.CLEAR and e.events.is_empty(), "empty flat ground is clear")
	check(e.status_at(0.3) == Estimator.Horizon.UNKNOWN, "a stale observation is unknown")
	e.update(Provider.new(), Rig.prediction(8.0), 0.0, 0.0)
	check(e.horizon_status == Estimator.Horizon.UNKNOWN, "base provider: unknown")
	e.update(null, Rig.prediction(8.0), 0.0, 0.0)
	check(e.horizon_status == Estimator.Horizon.UNKNOWN, "no provider: unknown")
	e.update(empty.adapter, Rig.prediction(0.1), 0.0, 0.0)
	check(e.horizon_status == Estimator.Horizon.UNKNOWN, "unusable prediction: unknown")
	e.update(Adapter.new(null, empty.layer), Rig.prediction(8.0), 0.0, 0.0)
	check(e.horizon_status == Estimator.Horizon.UNKNOWN, "no ground: unknown")
	empty.free_nodes()

	var rig = Rig.new()
	var ball = rig.add(Shape.Kind.BALL, 0.0, -5.0, Vector3(0.3, 0.3, 0.3))
	e = _observe(rig, 8.0)
	check(e.horizon_status == Estimator.Horizon.UNKNOWN, "a ball is not described")
	check(e.events.size() == 1 and e.events[0].status == Encounter.Status.UNKNOWN, "and stays identifiable")
	check(e.events.size() == 1 and e.events[0].source_ids == [ball.body.get_instance_id()], "by its source")
	check(e.events.size() == 1 and not e.accepted(e.events[0], 0.0), "never accepted")
	rig.free_nodes()

	rig = Rig.new()
	rig.add(Shape.Kind.BOX, 0.0, -5.0, Vector3(0.6, 0.1, 0.3))  # dynamic, at rest, met in the future
	e = _observe(rig, 8.0)
	check(e.events.size() == 1 and e.events[0].status == Encounter.Status.KNOWN, "at rest and queried at time 0: known now")
	rig.free_nodes()

	rig = Rig.new()
	var moving = rig.add(Shape.Kind.BOX, 3.0, -5.0, Vector3(0.6, 0.1, 0.3))
	moving.body.linear_velocity = Vector3(-4.0, 0.0, 0.0)
	e = _observe(rig, 8.0)
	check(e.horizon_status == Estimator.Horizon.UNKNOWN, "something moving beside the path: not clear")
	rig.free_nodes()

	rig = Rig.new()
	rig.bump(-6.0, 0.05)
	e = _observe(rig, 8.0)
	check(e.accepted(e.events[0], 0.1) and not e.accepted(e.events[0], 0.25), "accepted only while fresh")
	e.update(rig.adapter, Rig.prediction(8.0), 0.0, 0.25)
	check(e.horizon_status == Estimator.Horizon.UNKNOWN and not e.accepted(e.events[0], 0.25), "a stale prediction creates nothing accepted")
	rig.free_nodes()


func test_f2_truncated_obstacle_and_missed_observation() -> void:
	var rig = Rig.new()
	var objects: Array = rig.bump(-15.8, 0.05)  # the front path ends 17.4 m ahead of the rear contact
	rig.add(Shape.Kind.BOX, 0.0, -17.4, Vector3(1.0, 0.04, 0.4))
	var e: Estimator = _observe(rig, 8.0)
	var last = e.events.back()
	check(last.front.truncated and last.status == Encounter.Status.UNKNOWN, "cut off by the path end: unknown")
	check(e.horizon_status == Estimator.Horizon.UNKNOWN, "and the horizon with it")
	rig.free_nodes()

	rig = Rig.new()
	objects = rig.bump(-8.0, 0.05)
	e = _observe(rig, 8.0)
	var id: int = e.events[0].id
	for o in objects:
		o.body.position.x += 5.0
	e.update(rig.adapter, Rig.prediction(8.0), 0.1, 0.1)
	check(e.events.is_empty(), "a path that no longer crosses it reports nothing")
	for o in objects:
		o.body.position.x -= 5.0
	e.update(rig.adapter, Rig.prediction(8.0), 0.2, 0.2)
	check(e.events.size() == 1 and e.events[0].observations == 1, "back again, agreement count restarted")
	check(e.events.size() == 1 and e.events[0].id != 0 and (e.events[0].id == id or absf(e.events[0].first_entry() - 1.0) > 0.35), "same identity when the time still agrees")
	rig.free_nodes()


func test_g_identity_and_absolute_time() -> void:
	# The machine advances 0.8 m between observations: same event, same absolute entry time, counted as agreeing.
	var rig = Rig.new()
	var objects: Array = rig.bump(-8.0, 0.05)
	var estimator: Estimator = Estimator.new()
	var id: int = -1
	var first: float = 0.0
	for k in 4:
		estimator.update(rig.adapter, Rig.prediction(8.0), 0.1 * k, 0.1 * k)
		check(estimator.events.size() == 1, "one event at observation %d" % k)
		var event: Encounter = estimator.events[0]
		if k == 0:
			id = event.id
			first = event.front.entry_time
		check(event.id == id, "stable identity")
		check(event.observations == k + 1, "agreeing observations %d, got %d" % [k + 1, event.observations])
		check_near(event.front.entry_time, first, 0.005, "absolute time")
		for o in objects:  # move the obstacle towards the fixed prediction origin instead of the machine
			o.body.position.z += 0.8
	rig.free_nodes()


func test_h_timing_and_isolation_in_motion() -> void:
	# The ridden machine at 8 m/s over the 0.05 m bump: estimator running at 10 Hz against a twin without it.
	var rigs: Array = [Rig.new(true), Rig.new(true)]
	for rig in rigs:
		rig.bump(-0.7 - 8.0 * 3.0, 0.05)  # the baseline experiment's 3 s approach
		for body in rig.world.bodies:
			if not body.body_name.begins_with("scene_"):
				body.linear_velocity = Vector3(0.0, 0.0, -8.0)
		for pair in [[rig.bike.front_wheel, rig.bike.config.front_wheel_radius], [rig.bike.rear_wheel, rig.bike.config.rear_wheel_radius]]:
			pair[0].angular_velocity = (pair[0].orientation * Vector3.RIGHT) * (-8.0 / pair[1])
	var reader = Reader.new()
	var predictor = Predictor.new()
	var estimator: Estimator = Estimator.new()
	estimator.front_footprint.radius = rigs[0].bike.config.front_wheel_radius
	estimator.rear_footprint.radius = rigs[0].bike.config.rear_wheel_radius
	estimator.rear_footprint.half_width = 0.09
	var predicted: Dictionary = {}
	var measured: Dictionary = {}
	var identical: bool = true
	for k in 432:
		for rig in rigs:
			rig.world.step()
		var rig = rigs[0]
		var now: float = rig.world.simulation_time
		var state = reader.read(rig.bike, rig.world.config.fixed_timestep)
		for rec in rig.layer._pairs:
			var wheel: String = "front" if rec.x.body == rig.bike.front_wheel else ("rear" if rec.x.body == rig.bike.rear_wheel else "")
			if rec.wheel and wheel != "" and not measured.has(wheel) and rec.slots[0].enabled and rec.slots[0].is_touching():
				measured[wheel] = now
		if k % 12 == 0:
			estimator.update(rig.adapter, predictor.predict(state), now, now)
			for event in estimator.events:
				for wheel in ["front", "rear"]:
					var w = event.get(wheel)
					if w.present and not w.held and not w.already_entered and w.entry_time >= 0.0:
						if not predicted.has(wheel):
							predicted[wheel] = []
						predicted[wheel].append([now, w.entry_time])
		for i in rig.world.bodies.size():
			var a = rig.world.bodies[i]
			var b = rigs[1].world.bodies[i]
			identical = identical and a.position == b.position and a.orientation == b.orientation \
					and a.linear_velocity == b.linear_velocity and a.angular_velocity == b.angular_velocity
	check(identical, "the estimator leaves every body bit-identical")
	_timing["measured"] = measured
	_timing["predicted"] = predicted
	_judge(1.0)
	for rig in rigs:
		rig.free_nodes()


## The assignment's mandatory limit over the full 1.5 s of lead. It is NOT met at this revision (up to 64 ms early between
## 1.0 and 1.5 s, see Tools/rider_encounter_eval.gd): the frozen Stage 3A predictor sets it. Kept failing, not relaxed.
func test_i_timing_to_one_and_a_half_seconds() -> void:
	if _timing.is_empty():
		test_h_timing_and_isolation_in_motion()
	_judge(1.5)


var _timing: Dictionary = {}


func _judge(max_lead: float) -> void:
	var measured: Dictionary = _timing.measured
	var predicted: Dictionary = _timing.predicted
	for wheel in ["front", "rear"]:
		check(measured.has(wheel) and predicted.has(wheel), "%s met and predicted" % wheel)
		if not (measured.has(wheel) and predicted.has(wheel)):
			continue
		var count: int = 0
		for p in predicted[wheel]:
			if measured[wheel] - p[0] <= max_lead and p[0] < measured[wheel]:
				count += 1
				check_near(p[1], measured[wheel], 0.04, "%s arrival predicted %.2f s ahead" % [wheel, measured[wheel] - p[0]])
		check(count >= 8, "%s: enough predictions judged, got %d" % [wheel, count])
