extends "res://Tests/sim_test_case.gd"
## The diagnostic snapshot equals the observer's objects; the tap + viewer + recording change neither physics nor planner
## outputs; recordings preserve the sampled data.

const Rig = preload("res://Tests/girc_bump_rig.gd")
const Tap = preload("res://Simulation/Debug/girc_tap.gd")
const View = preload("res://Simulation/Debug/girc_view.gd")
const Recorder = preload("res://Simulation/Debug/girc_recorder.gd")


func test_a_viewer_on_and_off_are_bit_identical() -> void:
	# Off: the headless observer called after each step. On: the tap inside the step, recording, plus the viewer.
	var off = Rig.new(8.0)
	var on = Rig.new(8.0, 2.5, true, false)
	var tap = Tap.new(on.bike, on.rider)
	tap.observer.attach_environment(on.adapter)
	on.world.add_force_provider(tap)
	var view = View.new()
	view.source = func(): return tap
	view.toggle_record()
	var direct: Array = []
	var tapped: Array = []
	for i in 301:
		if i < 300:
			var tasks = off.step()
			direct.append(str([tasks.balance, tasks.posture, tasks.bracing, tasks.support, tasks.event_readiness.standing_readiness]))
		on.bike.controls.set_inputs(0.12, 0.0, 0.0)
		on.world.step()  # step i+1 observes the state after step i
		if i > 0:
			var t = tap.observer.tasks
			tapped.append(str([t.balance, t.posture, t.bracing, t.support, t.event_readiness.standing_readiness]))
			if i % 12 == 0:
				view.refresh()
	var first_difference := -1
	for i in direct.size():
		if direct[i] != tapped[i]:
			first_difference = i
			break
	check(first_difference < 0, "identical planner outputs (first difference %d)" % first_difference)
	off.step()
	for i in off.world.bodies.size():
		var a = off.world.bodies[i]
		var b = on.world.bodies[i]
		check(a.position == b.position and a.orientation == b.orientation and a.linear_velocity == b.linear_velocity
			and a.angular_velocity == b.angular_velocity, "bit-identical body %d" % i)

	check(tap.recorder.samples.size() == 50, "20 Hz samples (%d)" % tap.recorder.samples.size())
	var snapshot: Dictionary = tap.observer.snapshot()
	var t = tap.observer.tasks
	check(snapshot.time == tap.observer.state.time and snapshot.time == t.timestamp, "one sample")
	check(snapshot.measured.forward_speed.value == tap.observer.state.forward_speed, "state value")
	check(str(snapshot.balance) == str(t.balance) and str(snapshot.bracing) == str(t.bracing), "task values")
	for f in snapshot.prediction.forecasts:
		var k: int = tap.observer.prediction.HORIZONS.find(f.horizon)
		check(str(f.value) == str(tap.observer.prediction.values[f.signal][k]), "forecast value %s@%s" % [f.signal, f.horizon])
	var kept: String = str(snapshot)
	on.world.step()
	check(str(snapshot) == kept, "a snapshot is an independent copy")

	# Review and export.
	view.review(10)
	check(view.shown.time == tap.recorder.samples[10].snapshot.time, "timeline shows the sample")
	var paths: Array = tap.recorder.export("user://girc_test_session")
	check(paths.size() == 2, "exported")
	if paths.size() == 2:
		var data: Dictionary = JSON.parse_string(FileAccess.get_file_as_string(paths[0]))
		check(data.samples.size() == 50, "all samples")
		var sample: Dictionary = data.samples[20].snapshot
		var source: Dictionary = tap.recorder.samples[20].snapshot
		check_near(sample.time, source.time, 1e-9, "time kept")
		check_near(sample.measured.forward_speed.value, source.measured.forward_speed.value, 1e-9, "value kept")
		var nulls: bool = Recorder.plain(NAN) == null
		check(nulls, "unavailable is null, not zero")
		check(FileAccess.get_file_as_string(paths[1]).split("\n", false).size() == 52, "csv: context, header, samples")
	view.free()
	off.free_nodes()
	on.free_nodes()


func test_b_states_are_distinguishable_and_buffer_is_bounded() -> void:
	check("INVALID" in View._tag(false, 1.0) and "UNAVAILABLE" in View._tag(true, NAN), "invalid / unavailable")
	check("ACTIVE" in View._tag(true, 0.5) and "inactive" in View._tag(true, 0.0), "active / inactive")
	var r = Recorder.new()
	r.start({})
	for i in Recorder.CAPACITY + 5:
		r.add({"time": i}, {})
	check(r.samples.size() == Recorder.CAPACITY and r.samples[0].snapshot.time == 5, "bounded")
