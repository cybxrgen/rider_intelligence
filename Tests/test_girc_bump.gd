extends "res://Tests/sim_test_case.gd"
## Stage 3 follow-up: standing readiness through the REAL SceneLayer adapter and encounter estimator (no synthetic event).
## Criteria taken from the Stage 3B-a evaluation: one identity per physical obstacle; observations with a lead of at most
## 1.0 s predict the first tyre load on the ramp within 40 ms (accepted timing envelope, front wheel).

const Rig = preload("res://Tests/girc_bump_rig.gd")
const UnknownProvider = preload("res://Simulation/Rider/rider_environment_provider.gd")


## Runs until `until` (s); `at` = {time: Callable(rig)}. Returns one record per new environment observation.
func _run(rig, until: float, at: Dictionary = {}, brake_from: float = INF) -> Array:
	var records: Array = []
	var pending: Array = at.keys()
	while rig.world.simulation_time < until:
		for t in pending.duplicate():
			if rig.world.simulation_time >= t:
				at[t].call(rig)
				pending.erase(t)
		var tasks = rig.step(0.12, 0.4 if rig.world.simulation_time >= brake_from else 0.0)
		if rig.world.step_count % 12 == 0:
			records.append({"t": tasks.timestamp, "e": tasks.event_readiness.duplicate(true), "stand": tasks.posture.stand,
				"rejected": tasks.diagnostics.prediction_eligibility.rejected.duplicate()})
	return records


var _timing: Dictionary = {}


## Kept separate from identity and gating so that a timing miss is visible as exactly that.
func test_a2_entry_timing_inside_the_accepted_envelope() -> void:
	if _timing.is_empty():
		test_a_approach_identity_and_readiness()
	for speed in _timing:
		check(_timing[speed][1] >= 8 and _timing[speed][0] <= 0.040,
			"timing envelope at %d m/s: worst %.4f s over %d observations" % [speed, _timing[speed][0], _timing[speed][1]])
	# The worst sampling phase found by Tools/girc_bump_timing.gd.
	var rig = Rig.new(5.0)
	rig.observer.environment_phase = 9
	var records := _run(rig, 3.4)
	var load_time: float = rig.first_load.get("front", NAN)
	var worst := 0.0
	for r in records:
		for ev in r.e.events:
			if ev.known and load_time - r.t > 0.0 and load_time - r.t <= 1.0:
				worst = maxf(worst, absf(r.t + ev.time_to_contact - load_time))
	check(worst <= 0.040, "timing envelope at 5 m/s, sampling phase 9: worst %.4f s" % worst)
	rig.free_nodes()


## The first accepted observation refuses the vertical-load forecast; readiness still waits for the third.
func test_g_first_observation_blocks_forecast_third_allows_readiness() -> void:
	var rig = Rig.new(12.0, 0.9)
	var observations: Dictionary = {}
	while rig.world.simulation_time < 0.8 and observations.size() < 3:
		var tasks = rig.step()
		var p = rig.observer.prediction
		if p.events.is_empty() or p.events[0].age > 1.0e-9:
			continue
		var n: int = p.events[0].observations
		var hazard: String = rig.observer.predictor_policy_hazard()
		observations[n] = [p.events[0].accepted, hazard, tasks.event_readiness.standing_readiness]
	for n in [1, 2, 3]:
		check(observations.has(n), "observation %d seen" % n)
		if observations.has(n):
			var o: Array = observations[n]
			check(o[0] and o[1] == "ground event on the path within the forecast window", "observation %d blocks: %s" % [n, o[1]])
			check(o[2] > 0.0 if n >= 3 else o[2] == 0.0, "readiness only at three (%d: %f)" % [n, o[2]])
	rig.free_nodes()


func test_h_off_path_and_far_events_do_not_block_unknown_does() -> void:
	var aside = Rig.new(8.0, 2.5)
	for o in aside.layer.objects:
		o.x += 4.0
		aside.layer.rebuild_object(o)
	var far = Rig.new(8.0, 2.5)
	for o in far.layer.objects:
		o.z -= 4.0  # about 3 s ahead: inside the path, outside the 1 s forecast window
		far.layer.rebuild_object(o)
	for pair in [["beside the path", aside], ["beyond the window", far]]:
		for i in 60:
			pair[1].step()
		check(pair[1].observer.predictor_policy_hazard() == "", "%s does not block (%s)" % [pair[0], pair[1].observer.predictor_policy_hazard()])
		pair[1].free_nodes()
	var unknown = Rig.new(8.0)
	unknown.observer.attach_environment(UnknownProvider.new())
	for i in 30:
		unknown.step()
	check("UNKNOWN" in unknown.observer.predictor_policy_hazard(), "unsupported environment is not clear")
	unknown.observer.attach_environment(unknown.adapter)
	for i in 30:
		unknown.step()
	unknown.observer.environment_stride = 1000000
	for i in 40:
		unknown.step()
	check("UNKNOWN" in unknown.observer.predictor_policy_hazard(), "stale environment is not clear")
	unknown.observer.attach_environment(null)
	for i in 3:
		unknown.step()
	check(unknown.observer.predictor_policy_hazard() == "", "no source attached: previous rule unchanged")
	unknown.free_nodes()


func test_a_approach_identity_and_readiness() -> void:
	for speed in [5.0, 8.0, 12.0]:
		var rig = Rig.new(speed)
		var records := _run(rig, 3.4)
		var load_time: float = rig.first_load.get("front", NAN)
		check(is_finite(load_time), "the tyre reached the bump at %d m/s" % speed)
		var ids: Dictionary = {}
		var worst := 0.0
		var near := 0
		var peak := 0.0
		var gated := true
		var rejects_vertical := true
		for r in records:
			for ev in r.e.events:
				ids[ev.identity] = true
				var lead: float = load_time - r.t
				if ev.known and lead > 0.0 and lead <= 1.0:
					worst = maxf(worst, absf(r.t + ev.time_to_contact - load_time))
					near += 1
				if ev.readiness > 0.0:
					gated = gated and ev.observations >= 3 and ev.usable
				# Within the longest vertical horizon the forecast is refused from the first accepted observation on.
				if ev.accepted and lead > 0.0 and lead <= 0.9:
					rejects_vertical = rejects_vertical and r.rejected.has("vertical_load")
			if r.e.standing_readiness == r.e.standing_readiness:
				peak = maxf(peak, r.e.standing_readiness)
		print("v=%d: identities %d, near observations %d, worst timing %.3f s, peak readiness %.2f" % [speed, ids.size(), near, worst, peak])
		check(ids.size() == 1, "one identity at %d m/s (%d)" % [speed, ids.size()])
		_timing[speed] = [worst, near]
		check(gated and peak > 0.2, "readiness only from a usable event, and it appears (%f)" % peak)
		check(rejects_vertical, "vertical-load forecast refused while the event is within its window")
		rig.free_nodes()


func test_b_clear_is_zero_and_unknown_is_unavailable() -> void:
	var clear = Rig.new(8.0, 2.5, false)
	var last: Dictionary = _run(clear, 1.5).back()
	check(last.e.environment == "CLEAR" and last.e.validity and last.e.standing_readiness == 0.0 and last.stand == 0.0, "CLEAR")
	clear.free_nodes()
	for kind in ["detached", "unsupported"]:
		var rig = Rig.new(8.0, 2.5, true, true, kind != "detached")
		if kind == "unsupported":
			rig.observer.attach_environment(UnknownProvider.new())
		var records := _run(rig, 2.0)
		var all_unknown := true
		for r in records:
			all_unknown = all_unknown and r.e.environment == "UNKNOWN" and not r.e.validity and is_nan(r.stand)
		check(all_unknown, kind + ": unavailable, never zero")
		rig.free_nodes()


func test_c_stale_observation() -> void:
	var rig = Rig.new(8.0)
	var records := _run(rig, 2.4, {1.9: func(r): r.observer.environment_stride = 1000000})
	var before: bool = records.any(func(r): return r.t < 1.9 and r.stand > 0.1)
	var after: Dictionary = records.back()
	check(before and after.e.environment == "UNKNOWN" and is_nan(after.stand), "stale observation withdraws readiness")
	rig.free_nodes()


func test_d_obstacle_that_moves_is_not_trusted() -> void:
	var rig = Rig.new(8.0)
	var shift := func(r):
		for o in r.layer.objects:
			o.z += 1.5
			r.layer.rebuild_object(o)
	var records := _run(rig, 2.1, {1.89: shift})
	var first_after: Array = records.filter(func(r): return r.t > 1.9 and not r.e.events.is_empty())
	check(not first_after.is_empty(), "still seen")
	if not first_after.is_empty():
		var ev: Dictionary = first_after[0].e.events[0]
		check(ev.observations < 3 and ev.readiness == 0.0, "agreement lost: %d observations" % ev.observations)
	rig.free_nodes()


func test_e_released_contacts_and_braking() -> void:
	for kind in ["grips", "pegs"]:
		var rig = Rig.new(8.0)
		var act := func(r):
			if kind == "grips":
				r.rider.release_grips()
			else:
				r.rider.release_feet()
		var records := _run(rig, 2.3, {1.9: act})
		var late: Array = records.filter(func(r): return r.t > 2.0)
		check(late.all(func(r): return not r.stand > 0.0), "no readiness with released " + kind)
		check(records.any(func(r): return r.t < 1.9 and r.stand > 0.1), "was ready before")
		rig.free_nodes()
	# Braking: at every step the stand objective is at most the braked target, or still falling at its 3 /s limit.
	var braked = Rig.new(8.0)
	var previous := 0.0
	var held := true
	var seen := 0
	while braked.world.simulation_time < 2.6:
		var tasks = braked.step(0.12, 0.4 if braked.world.simulation_time >= 1.8 else 0.0)
		var e: Dictionary = tasks.event_readiness
		var stand: float = tasks.posture.stand
		if e.validity and e.braking_factor < 0.999 and e.standing_readiness > 0.0:
			seen += 1
			held = held and stand <= maxf(e.standing_readiness * e.braking_factor, previous - 3.0 / 120.0) + 1.0e-6
		previous = stand if is_finite(stand) else 0.0
	check(seen > 0 and held, "braking reduces the stand objective (%d steps)" % seen)
	braked.free_nodes()


func test_f_environment_observation_is_read_only() -> void:
	var plain = Rig.new(8.0, 2.5, true, false)
	var watched = Rig.new(8.0)
	_run(watched, 2.9)
	while plain.world.simulation_time < 2.9:
		plain.step()
	for i in plain.world.bodies.size():
		var a = plain.world.bodies[i]
		var b = watched.world.bodies[i]
		check(a.position == b.position and a.orientation == b.orientation and a.linear_velocity == b.linear_velocity
			and a.angular_velocity == b.angular_velocity, "bit-identical body %d" % i)
	plain.free_nodes()
	watched.free_nodes()
