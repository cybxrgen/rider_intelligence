extends "res://Tests/sim_test_case.gd"
## Procedural engine audio (Stage 1): firing schedule, crank phase, engine operation, signal integrity and independence from
## the simulation. No audio device is used: the synthesizer is rendered directly.

const Synthesizer = preload("res://Simulation/Presentation/Audio/combustion_synthesizer.gd")
const Profile = preload("res://Simulation/Presentation/Audio/combustion_audio_profile.gd")
const R1Profile = preload("res://Simulation/Presentation/Audio/profiles/r1_cp4_audio_profile.gd")
const EngineAudio = preload("res://Simulation/Presentation/Audio/motorcycle_engine_audio.gd")
const MotorcycleBuilder = preload("res://Simulation/Motorcycle/motorcycle_builder.gd")
const MotorcyclePrototype = preload("res://Simulation/Motorcycle/motorcycle_prototype.gd")

const SR: float = 48000.0


func _synth(rpm: float, intensity: float = 1.0, profile = null):
	var s = Synthesizer.new()
	check(s.configure(R1Profile.create() if profile == null else profile, SR).is_empty(), "profile configures")
	s.record_events = true
	s.set_engine(rpm, intensity, true)
	return s


## Crank degrees between successive events, from the recorded sample times at a constant rpm.
func _intervals_deg(s, rpm: float) -> Array:
	var out: Array = []
	for i in range(1, s.event_times.size()):
		out.append((s.event_times[i] - s.event_times[i - 1]) * rpm * 6.0 / SR)
	return out


# ---------------------------------------------------------------- firing schedule

func test_r1_intervals_repeat_over_many_cycles() -> void:
	var rpm: float = 7321.0  # events fall between samples
	var s = _synth(rpm)
	s.render(48000)
	var expected: Array = [270.0, 180.0, 90.0, 180.0]
	var got: Array = _intervals_deg(s, rpm)
	check(got.size() > 200, "many events (%d)" % got.size())
	var worst: float = 0.0
	for i in got.size():
		worst = maxf(worst, absf(got[i] - expected[i % 4]))
	check(worst < 1.0e-6, "every interval matches, none missed or doubled at the wrap (worst %s deg)" % worst)
	check_near(s.event_times[0], 0.0, 1.0e-9, "the first event is at phase 0")


func test_even_four_is_representable() -> void:
	var s = _synth(6000.0, 1.0, Profile.new())
	s.render(9600)
	for v in _intervals_deg(s, 6000.0):
		check_near(v, 180.0, 1.0e-6, "even interval")


func test_invalid_schedules_are_rejected() -> void:
	var bad: Array = [
		func(p): p.firing_intervals_deg = PackedFloat64Array([270.0, 180.0, 90.0, 90.0]),
		func(p): p.firing_intervals_deg = PackedFloat64Array([360.0, 360.0]),
		func(p): p.firing_intervals_deg = PackedFloat64Array([360.0, 360.0, 0.0, 0.0]),
		func(p): p.firing_intervals_deg = PackedFloat64Array([NAN, 180.0, 180.0, 180.0]),
		func(p): p.firing_intervals_deg = PackedFloat64Array([450.0, -90.0, 180.0, 180.0]),
		func(p): p.duration_s = 0.0,
		func(p): p.harmonic_hz = PackedFloat64Array(),
	]
	for i in bad.size():
		var p = R1Profile.create()
		bad[i].call(p)
		check(not p.validate().is_empty(), "case %d is rejected" % i)
		check(not Synthesizer.new().configure(p, SR).is_empty(), "case %d does not configure" % i)
	check(R1Profile.create().validate().is_empty(), "the R1 profile is valid")


# ---------------------------------------------------------------- frequency and phase

func test_average_frequency_is_rpm_over_30() -> void:
	for rpm in [1300.0, 3000.0, 8000.0, 14500.0]:
		var s = _synth(rpm)
		for i in 750:
			s.render(256)  # 4 s in blocks
		check_near(float(s.event_count), rpm / 30.0 * 4.0, 2.0, "events in 4 s at %s rpm" % rpm)


func test_rpm_change_does_not_reset_the_phase() -> void:
	var s = _synth(3000.0)
	s.render(1000)
	var before: float = s.phase_deg()
	check_near(before, fposmod(1000 * 3000.0 * 6.0 / SR, 720.0), 1.0e-6, "phase after 1000 samples")
	s.set_engine(9000.0, 1.0, true)
	s.render(1)
	var moved: float = fposmod(s.phase_deg() - before, 720.0)
	check(moved > 3000.0 * 6.0 / SR - 1.0e-9 and moved < 9000.0 * 6.0 / SR, "phase continues, speed glides (%s deg)" % moved)


func test_split_rendering_equals_one_block() -> void:
	var a = _synth(5432.0)
	var b = _synth(5432.0)
	var whole: PackedFloat32Array = a.render(4096).duplicate()
	var parts: PackedFloat32Array = PackedFloat32Array()
	for i in 16:
		parts.append_array(b.render(256))
	check(whole == parts, "block boundaries do not matter; identical inputs give identical output")


func test_freeze_holds_the_crank() -> void:
	var s = _synth(4000.0)
	s.render(777)
	var phase: float = s.phase_deg()
	var events: int = s.event_count
	s.freeze()
	s.render(4800)
	var tail: PackedFloat32Array = s.render(4800)
	check_near(s.phase_deg(), phase, 1.0e-9, "no phase advance while frozen")
	check(s.event_count == events, "no events while frozen")
	for v in tail:
		if v != 0.0:
			check(false, "frozen output settles to silence")
			break


# ---------------------------------------------------------------- engine operation

func test_intensity_model() -> void:
	var p = R1Profile.create()
	var idle: float = p.combustion_intensity(0.0, 1300.0, 1300.0, 1.0, false)
	var overrun: float = p.combustion_intensity(0.0, 7000.0, 1300.0, 1.0, false)
	var half: float = p.combustion_intensity(0.5, 7000.0, 1300.0, 1.0, false)
	var full: float = p.combustion_intensity(1.0, 7000.0, 1300.0, 1.0, false)
	check(idle > 0.2, "audible idle with no throttle")
	check(overrun < 0.5 * idle, "closed-throttle deceleration is clearly weaker")
	check(half > idle and full > half, "throttle raises intensity")
	check(p.combustion_intensity(1.0, 7000.0, 1300.0, 1.0, true) == 0.0, "stalled engine is silent")
	var previous: float = full
	for k in range(1, 11):
		var v: float = p.combustion_intensity(1.0, 14300.0, 1300.0, 1.0 - 0.1 * k, false)
		check(v <= previous and previous - v < 0.15, "limiter reduces smoothly")
		previous = v
	check(previous == 0.0, "full limiter cut")


func test_stall_stops_events_and_restart_resumes() -> void:
	var s = _synth(1300.0)
	s.render(9600)
	var count: int = s.event_count
	s.set_engine(400.0, 0.0, false)
	s.render(9600)
	check(s.event_count == count, "no new events once stalled")
	s.set_engine(1300.0, 0.4, true)
	s.render(9600)
	check(s.event_count > count, "combustion resumes")


## Drives the real powertrain: idle, revving against the limiter, a stall in gear and the restart with the clutch pulled.
func test_real_drivetrain_states() -> void:
	var a = MotorcycleBuilder.build(MotorcyclePrototype.config_with_patches(), SimWorld.new())
	var audio = EngineAudio.new()
	var d = a.controls.drivetrain
	var run: Callable = func(seconds: float, throttle: float, clutch: float) -> float:
		var sq: float = 0.0
		var n: int = int(seconds * 120.0)
		for i in n:
			a.controls.set_inputs(throttle, 1.0, 0.0, clutch)
			a.world.step()
			audio.apply_engine_state(d)
			for v in audio.synth.render(400):
				sq += v * v
		return sqrt(sq / (n * 400.0))
	var idle: float = run.call(1.0, 0.0, 0.0)
	check(idle > 0.02, "idle is audible (rms %s)" % idle)
	var events: int = audio.synth.event_count
	run.call(1.0, 0.0, 0.0)
	check_near(float(audio.synth.event_count - events), d.engine_rpm() / 30.0, 4.0, "cadence follows engine_rpm() in neutral")
	a.controls.set_gear(6)
	run.call(1.0, 0.0, 0.0)  # brakes held, top gear, clutch released from idle: the engine is dragged down
	check(d.stalled, "the engine stalled")
	events = audio.synth.event_count
	check(run.call(0.5, 0.0, 0.0) < 1.0e-3, "a stalled engine is silent")
	check(audio.synth.event_count == events, "no events while stalled")
	run.call(0.1, 0.0, 1.0)
	a.controls.set_gear(0)
	run.call(1.0, 0.0, 1.0)
	check(not d.stalled and audio.synth.event_count > events, "restart with the clutch pulled")
	var open: float = run.call(2.5, 1.0, 0.0)
	check(d.engine_rpm() > 14000.0, "free revving reached the limiter region (%s)" % d.engine_rpm())
	check(open > idle, "full throttle is louder than idle (%s)" % open)
	events = audio.synth.event_count
	run.call(0.5, 1.0, 0.0)
	check_near(float(audio.synth.event_count - events), d.engine_rpm() / 60.0, 4.0, "cadence at the limiter")
	audio.free()


# ---------------------------------------------------------------- signal integrity

func test_samples_are_bounded_finite_and_without_dc() -> void:
	for rpm in [500.0, 1300.0, 6000.0, 12000.0, 15000.0]:
		var s = _synth(rpm)
		s.gain_target = EngineAudio.MAX_GAIN
		s.reset()
		s.set_engine(rpm, 1.0, true)
		s.render(4800)
		var sum: float = 0.0
		var peak: float = 0.0
		for v in s.render(96000):
			check_finite_sample(v)
			sum += v
			peak = maxf(peak, absf(v))
		check(peak > 0.1 and peak <= 1.0 and s.clipped_samples == 0, "peak %s at %s rpm, clipped %d" % [peak, rpm, s.clipped_samples])
		check(absf(sum / 96000.0) < 2.0e-3, "no DC at %s rpm (%s)" % [rpm, sum / 96000.0])


func check_finite_sample(v: float) -> void:
	if not is_finite(v):
		check(false, "non-finite sample")


func test_garbage_input_stays_silent_and_finite() -> void:
	var s = _synth(3000.0)
	s.set_engine(NAN, INF, true)
	s.gain_target = NAN
	for i in 20:
		for v in s.render(4800):
			check_finite_sample(v)
	s.set_engine(-500.0, -1.0, true)
	s.render(4800)
	check(is_finite(s.phase_deg()), "finite phase")


## Largest sample-to-sample step. Abrupt rpm, throttle, stall and enable changes must not exceed steady running by much.
func test_parameter_changes_do_not_click() -> void:
	var largest: Callable = func(block: PackedFloat32Array, last: float) -> float:
		var worst: float = 0.0
		for v in block:
			worst = maxf(worst, absf(v - last))
			last = v
		return worst
	var steady: float = 0.0
	for rpm in [1300.0, 3000.0, 6000.0, 9000.0, 12000.0]:
		var s = _synth(rpm)
		steady = maxf(steady, largest.call(s.render(48000), 0.0))
	var s = _synth(1300.0)
	var last: float = 0.0
	var worst: float = 0.0
	var changes: Array = [[12000.0, 1.0, true, 1.0], [1300.0, 0.1, true, 1.0], [9000.0, 1.0, false, 1.0], [9000.0, 1.0, true, 0.0], [3000.0, 1.0, true, 1.0]]
	for c in changes:
		s.set_engine(c[0], c[1], c[2])
		s.gain_target = c[3]
		var block: PackedFloat32Array = s.render(4800)
		worst = maxf(worst, largest.call(block, last))
		last = block[block.size() - 1]
	check(worst <= steady * 1.25, "largest step %s against %s steady" % [worst, steady])


# ---------------------------------------------------------------- simulation independence

func test_simulation_is_bit_identical_with_audio_running() -> void:
	var plain = MotorcycleBuilder.build(MotorcyclePrototype.config_with_patches(), SimWorld.new())
	var heard = MotorcycleBuilder.build(MotorcyclePrototype.config_with_patches(), SimWorld.new())
	var audio = EngineAudio.new()
	var differences: int = 0
	for i in 600:
		for a in [plain, heard]:
			if i == 120:
				a.controls.set_gear(1)
			if i == 420:
				a.controls.shift_up()
			var throttle: float = 0.8 if i > 60 else 0.0
			var clutch: float = clampf((240.0 - i) / 60.0, 0.0, 1.0) if i >= 100 else 0.0
			a.controls.set_inputs(throttle, 0.0, 0.0, clutch)
			a.world.step()
		audio.enabled = i % 200 < 150
		audio.apply_engine_state(heard.controls.drivetrain, i % 97 == 0)
		audio.synth.render(400)
		var bodies_a: Array = plain.bodies()
		var bodies_b: Array = heard.bodies()
		for k in bodies_a.size():
			var x = bodies_a[k]
			var y = bodies_b[k]
			if x.position != y.position or x.orientation != y.orientation or x.linear_velocity != y.linear_velocity or x.angular_velocity != y.angular_velocity:
				differences += 1
		var da = plain.controls.drivetrain
		var db = heard.controls.drivetrain
		if da.crank_rate != db.crank_rate or da.last_engine_torque != db.last_engine_torque or da.last_clutch_torque != db.last_clutch_torque or da.stalled != db.stalled:
			differences += 1
	check(audio.synth.event_count > 0, "the audio was running")
	check(differences == 0, "physical state identical (%d differences)" % differences)
	audio.free()


func test_missing_drivetrain_and_no_device_are_harmless() -> void:
	var audio = EngineAudio.new()
	audio.update(null, false)  # never entered the tree: no playback
	check(not audio.available, "no playback")
	audio.synth.render(4800)
	check(audio.synth.event_count == 0, "nothing fires without a drivetrain")
	audio.reset()
	audio.set_gain(99.0)
	check(audio.gain == EngineAudio.MAX_GAIN, "gain is limited")
	audio.free()
