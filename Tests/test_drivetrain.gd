extends "res://Tests/sim_test_case.gd"
## M2.6 simplified powertrain: Engine -> Clutch -> Gearbox -> Rear wheel. Expectations come from the published engine figures (998 cc CP4:
## 147.1 kW at 13,500 rpm, 112.4-113.3 N m at 11,500 rpm), from the torque / momentum bookkeeping documented in MotorcycleDrivetrain and
## DrivetrainClutchConstraint (every torque is an internal pair, so total angular momentum including the crank is conserved), and from the
## stated clutch capacity. Tolerances are stated where used.

const MotorcycleBuilder = preload("res://Simulation/Motorcycle/motorcycle_builder.gd")
const MotorcyclePrototype = preload("res://Simulation/Motorcycle/motorcycle_prototype.gd")
const DrivetrainSpec = preload("res://Simulation/Motorcycle/motorcycle_drivetrain_spec.gd")

const DT: float = 1.0 / 120.0
const RPM: float = TAU / 60.0
const PS_TO_KW: float = 0.73549875


func free_space():
	var c = MotorcyclePrototype.config_with_collision()
	c.ground = null
	c.front_tire = null
	c.rear_tire = null
	var world = SimWorld.new()
	world.config.gravity = Vector3.ZERO
	return MotorcycleBuilder.build(c, world)


## Total angular momentum of the bodies plus the crank's (the crank is a scalar rotor about the forward axis).
func total_momentum(a) -> Vector3:
	var d = a.controls.drivetrain
	return a.world.total_angular_momentum() + d.forward_axis() * (d.spec.engine_inertia * d.crank_rate)


# ---------------------------------------------------------------- engine figures

func test_engine_peak_torque_is_at_11500_rpm_within_the_published_range() -> void:
	var s = MotorcyclePrototype.drivetrain_spec()
	var best_rpm: float = 0.0
	var best: float = 0.0
	for k in range(500, 15001, 10):
		var t: float = s.wot_torque(float(k))
		if t > best:
			best = t
			best_rpm = float(k)
	check_near(best_rpm, 11500.0, 0.5, "maximum torque at 11,500 rpm (%s)" % best_rpm)
	check(best >= 112.4 - 1.0e-9 and best <= 113.3 + 1.0e-9, "peak torque %s N m inside the published 112.4-113.3 N m" % best)


func test_engine_peak_power_is_147_1_kw_200_ps_at_13500_rpm() -> void:
	var s = MotorcyclePrototype.drivetrain_spec()
	var best_rpm: float = 0.0
	var best: float = 0.0
	for k in range(500, 15001, 10):
		var p: float = s.power_kw(float(k))
		if p > best:
			best = p
			best_rpm = float(k)
	check_near(best_rpm, 13500.0, 0.5, "maximum power at 13,500 rpm (%s)" % best_rpm)
	check_near(best, 147.1, 0.05, "peak power %s kW" % best)
	check_near(best / PS_TO_KW, 200.0, 0.1, "= 200 PS (%s)" % (best / PS_TO_KW))
	check_near(s.wot_torque(0.0), 0.0, 0.0, "no torque at 0 rpm")


func test_spec_validation_rejects_bad_values() -> void:
	check(MotorcyclePrototype.drivetrain_spec().validate().is_empty(), "the prototype specification is valid")
	var cases: Array = [
		["empty torque table", func(s): s.torque_points = PackedFloat64Array(), "same size"],
		["non-increasing rpm", func(s): s.rpm_points[3] = s.rpm_points[2], "strictly increasing"],
		["negative torque", func(s): s.torque_points[0] = -1.0, "torque_points[0]"],
		["NaN inertia", func(s): s.engine_inertia = NAN, "engine_inertia"],
		["zero clutch capacity", func(s): s.clutch_max_torque = 0.0, "clutch_max_torque"],
		["bite order", func(s): s.clutch_bite_start = 0.9, "clutch_bite_start"],
		["efficiency above 1", func(s): s.efficiency = 1.1, "efficiency"],
		["no gears", func(s): s.gear_ratios = PackedFloat64Array(), "gear_ratios"],
		["bad initial gear", func(s): s.initial_gear = 9, "initial_gear"],
		["stall above idle", func(s): s.stall_rpm = 2000.0, "stall_rpm"],
		["limiter below idle", func(s): s.rev_limit_start_rpm = 1000.0, "rev limiter"],
		["overrun fraction", func(s): s.clutch_overrun_fraction = 2.0, "clutch_overrun_fraction"],
	]
	for item in cases:
		var s = MotorcyclePrototype.drivetrain_spec()
		item[1].call(s)
		var errors: PackedStringArray = s.validate()
		var found: bool = false
		for e in errors:
			if e.contains(item[2]):
				found = true
		check(found, "%s is rejected (%s)" % [item[0], errors])


func test_gear_ratios_and_clutch_engagement_curve() -> void:
	var s = MotorcyclePrototype.drivetrain_spec()
	check_near(s.total_ratio(0), 0.0, 0.0, "neutral connects nothing")
	check_near(s.total_ratio(1), (65.0 / 43.0) * 2.533 * (47.0 / 17.0), 1.0e-9, "first gear = primary x gear x final")
	for g in range(2, 7):
		check(s.total_ratio(g) < s.total_ratio(g - 1), "gear %d is taller than gear %d" % [g, g - 1])
	check_near(s.total_ratio(7), 0.0, 0.0, "no seventh gear")
	check_near(s.engagement(0.0), 1.0, 0.0, "released lever: fully engaged")
	check_near(s.engagement(1.0), 0.0, 0.0, "pulled lever: disengaged")
	var previous: float = 1.0
	for k in range(1, 101):
		var e: float = s.engagement(k / 100.0)
		check(e <= previous + 1.0e-12 and e >= 0.0, "engagement never increases with the lever (%s)" % e)
		previous = e
	check_near(s.engagement(0.5), 0.5, 1.0e-9, "midpoint of the bite zone = half capacity")


func test_engine_torque_follows_the_throttle_map_idle_limiter_and_stall() -> void:
	var a = free_space()
	var d = a.controls.drivetrain
	var s = d.spec
	for rpm in [3000.0, 8000.0, 11500.0]:
		var w: float = rpm * RPM
		check_near(d.engine_torque(w, 1.0, false), s.wot_torque(rpm), 1.0e-9, "throttle 1 at %s rpm = the full-throttle brake torque" % rpm)
		check_near(d.engine_torque(w, 0.0, false), -s.friction_magnitude(w), 1.0e-9, "throttle 0 at %s rpm = engine braking (friction)" % rpm)
		check_near(d.engine_torque(w, 0.5, false), 0.5 * s.wot_torque(rpm) - 0.5 * s.friction_magnitude(w), 1.0e-9, "part throttle at %s rpm: throttle T_wot - (1 - throttle) F" % rpm)
	check(d.engine_torque(1000.0 * RPM, 0.0, false) > 0.0, "below idle the idle controller adds net torque at closed throttle")
	check_near(d.engine_torque(1300.0 * RPM, 0.0, false), -s.friction_magnitude(1300.0 * RPM), 1.0e-9, "at idle speed the controller adds nothing")
	check(d.engine_torque(15000.0 * RPM, 1.0, false) < 0.0, "above the rev limiter there is no combustion torque, only friction")
	check_near(d.engine_torque(8000.0 * RPM, 1.0, true), -s.friction_magnitude(8000.0 * RPM), 1.0e-9, "stalled: friction only")


# ---------------------------------------------------------------- engine alone

func test_free_revving_matches_t_over_i_and_conserves_angular_momentum() -> void:
	var a = free_space()
	var d = a.controls.drivetrain
	d.crank_rate = 6000.0 * RPM
	a.controls.set_inputs(1.0, 0.0, 0.0, 1.0)
	var l0: Vector3 = total_momentum(a)
	var w0: float = d.engine_speed()
	var t0: float = d.engine_torque(w0, 1.0, false)
	a.world.step()
	check_near(d.engine_speed() - w0, DT * t0 / d.spec.engine_inertia, 0.05, "first step: delta w = dt T / I_e (reaction on the chassis moves the relative speed slightly)")
	check((total_momentum(a) - l0).length() < 0.02, "one step: total angular momentum incl. the crank is conserved (drift %s)" % (total_momentum(a) - l0).length())
	for k in 359:
		a.world.step()
	check(d.engine_rpm() > 10000.0, "full throttle revs the unloaded engine up quickly (%s rpm after 3 s)" % d.engine_rpm())
	check(d.engine_rpm() < d.spec.rev_limit_end_rpm + 5.0, "never beyond the rev limiter (%s rpm)" % d.engine_rpm())
	check(d.last_output_torque == 0.0, "the pulled-in clutch delivers no wheel torque")
	check_near(d.last_clutch_torque, 0.0, 0.0, "and transmits nothing")


func test_closed_throttle_decays_to_idle_and_holds_it() -> void:
	var a = free_space()
	var d = a.controls.drivetrain
	d.crank_rate = 3000.0 * RPM
	a.controls.set_inputs(0.0, 0.0, 0.0, 1.0)
	for k in 720:
		a.world.step()
	check(absf(d.engine_rpm() - d.spec.idle_rpm) < 150.0, "settles at idle (%s rpm vs %s)" % [d.engine_rpm(), d.spec.idle_rpm])
	check(not d.stalled, "does not stall")


func test_stall_and_restart() -> void:
	var a = free_space()
	var d = a.controls.drivetrain
	d.crank_rate = 300.0 * RPM
	d.begin_step(DT, 1.0, 0.0)
	check(d.stalled, "below stall speed the engine stalls")
	check(d.last_engine_torque <= 0.0, "a stalled engine only has friction (%s N m)" % d.last_engine_torque)
	d.set_gear(1)
	d.begin_step(DT, 1.0, 0.5)
	check(d.stalled, "stays stalled in gear with the clutch not fully pulled")
	d.begin_step(DT, 1.0, 1.0)
	check(not d.stalled, "restarts with the clutch pulled in")


# ---------------------------------------------------------------- clutch and gearbox

func test_locked_clutch_ties_engine_to_the_wheel_by_the_gear_ratio() -> void:
	var a = free_space()
	var d = a.controls.drivetrain
	d.set_gear(3)
	a.controls.set_inputs(0.4, 0.0, 0.0, 0.0)
	var l0: Vector3 = total_momentum(a)
	var max_torque: float = 0.0
	a.world.step()
	check((total_momentum(a) - l0).length() < 0.02, "one step: every torque of the powertrain is an internal pair (angular momentum drift %s)" % (total_momentum(a) - l0).length())
	for k in 239:
		a.world.step()
		max_torque = maxf(max_torque, absf(d.last_clutch_torque))
	var g: float = d.effective_ratio()
	check_near(g, d.spec.total_ratio(3), 1.0e-12, "ratio in force")
	check(absf(d.slip()) < 0.5, "locked: engine speed = G x wheel rate (slip %s rad/s)" % d.slip())
	check(d.engine_rpm() > d.spec.idle_rpm + 50.0, "the engine was pulled up by the throttle (%s rpm)" % d.engine_rpm())
	check(max_torque <= d.spec.clutch_max_torque * (1.0 + 1.0e-9), "never above the clutch capacity (%s of %s N m)" % [max_torque, d.spec.clutch_max_torque])
	check_near(d.last_output_torque, g * d.last_clutch_torque, 1.0e-9, "wheel torque = G x clutch torque")
	check(a.world.total_linear_momentum().length() < 1.0e-3, "and no net force")


func test_partial_lever_slips_at_exactly_the_reduced_capacity() -> void:
	var a = free_space()
	var d = a.controls.drivetrain
	d.set_gear(1)
	d.crank_rate = 9000.0 * RPM
	a.controls.set_inputs(1.0, 0.0, 0.0, 0.5)
	var expected: float = 0.5 * d.spec.clutch_max_torque
	var worst: float = 0.0
	for k in 3:
		a.world.step()
		worst = maxf(worst, absf(d.last_clutch_torque - expected))
	check(d.last_slip > 100.0, "the clutch slips (%s rad/s)" % d.last_slip)
	check(worst < 1.0e-6, "while slipping it transmits exactly the capacity at lever 0.5: %s N m (max deviation %s)" % [d.last_clutch_torque, worst])


func test_pulled_lever_and_neutral_transmit_nothing() -> void:
	for mode in ["lever", "neutral", "shifting"]:
		var a = free_space()
		var d = a.controls.drivetrain
		d.crank_rate = 9000.0 * RPM
		match mode:
			"lever":
				d.set_gear(2)
				a.controls.set_inputs(1.0, 0.0, 0.0, 1.0)
			"neutral":
				d.set_gear(0)
				a.controls.set_inputs(1.0, 0.0, 0.0, 0.0)
			"shifting":
				d.set_gear(2)
				d.request_gear(3)
				a.controls.set_inputs(1.0, 0.0, 0.0, 0.0)
		for k in 6:
			a.world.step()
		check(d.last_clutch_torque == 0.0 and d.last_output_torque == 0.0, "%s: nothing is transmitted" % mode)
		check(a.rear_wheel.angular_velocity.length() < 1.0e-9, "%s: the wheel is untouched" % mode)


func test_gear_change_takes_shift_time_and_is_range_checked() -> void:
	var a = free_space()
	var d = a.controls.drivetrain
	check(d.set_gear(2) and d.gear == 2, "immediate gear")
	check(not d.set_gear(7) and not d.set_gear(-1) and d.gear == 2, "out-of-range gears are refused")
	check(d.shift_up() and d.target_gear == 3 and d.gear == 2, "shift_up selects the target; the old gear is still engaged")
	check_near(d.effective_ratio(), 0.0, 0.0, "nothing is connected during the shift")
	a.controls.set_inputs(0.0, 0.0, 0.0, 0.0)
	for k in int(round(d.spec.shift_time / DT)) + 1:
		a.world.step()
	check(d.gear == 3 and d.shift_timer == 0.0, "gear 3 engaged after the shift time")
	check(d.shift_down() and d.shift_down() and d.shift_down() and d.target_gear == 0, "down to neutral")
	check(not d.shift_down(), "no gear below neutral")
	check(not a.controls.set_gear(9), "the controls refuse a bad gear too")


func test_wheel_driving_the_engine_is_limited_by_the_overrun_capacity() -> void:
	var a = free_space()
	var d = a.controls.drivetrain
	d.set_gear(3)
	d.crank_rate = 1300.0 * RPM
	var u: Vector3 = a.rear_wheel.orientation * Vector3.RIGHT
	a.rear_wheel.angular_velocity = -u * 200.0
	a.controls.set_inputs(0.0, 0.0, 0.0, 0.0)
	var most_negative: float = 0.0
	for k in 10:
		a.world.step()
		most_negative = minf(most_negative, d.last_clutch_torque)
	var limit: float = d.spec.clutch_max_torque * d.spec.clutch_overrun_fraction
	check(most_negative < -1.0, "the wheel drags the engine (engine braking, %s N m)" % most_negative)
	check(most_negative >= -limit * (1.0 + 1.0e-9), "never beyond the overrun capacity %s N m (got %s)" % [limit, most_negative])


# ---------------------------------------------------------------- integration

func test_builder_registers_and_removes_the_clutch_constraint() -> void:
	var a = MotorcycleBuilder.build(MotorcyclePrototype.config_with_collision())
	check(a != null and a.controls.drivetrain != null, "the prototype has a drivetrain")
	var found: bool = false
	for c in a.world.constraints:
		if c == a.controls.clutch_constraint:
			found = true
	check(found, "the clutch constraint is a member of the world")
	check(a.controls.clutch_constraint.body_a == a.chassis and a.controls.clutch_constraint.body_b == a.rear_wheel, "between the chassis and the rear wheel")
	check(a.controls.drivetrain.gear == 0 and absf(a.controls.drivetrain.engine_rpm() - 1300.0) < 1.0e-6, "starts in neutral at idle speed")
	var constraint = a.controls.clutch_constraint
	a.remove_controls()
	check(not a.world.constraints.has(constraint), "removing the controls removes the clutch constraint")
	# Without a drivetrain specification the throttle has no effect.
	var c2 = MotorcyclePrototype.config_with_collision()
	c2.controls.drivetrain = null
	var b = MotorcycleBuilder.build(c2)
	check(b.controls.drivetrain == null and b.controls.clutch_constraint == null, "no drivetrain without a specification")
	b.controls.set_inputs(1.0, 0.0, 0.0)
	for k in 60:
		b.world.step()
	check(absf(b.rear_wheel.angular_velocity.dot(b.rear_wheel.orientation * Vector3.RIGHT)) < 0.5, "and the throttle then does nothing")
	# An invalid specification is refused by the builder and leaves the world empty.
	var c3 = MotorcyclePrototype.config_with_collision()
	c3.controls.drivetrain.clutch_max_torque = -5.0
	var world = SimWorld.new()
	check(MotorcycleBuilder.build(c3, world) == null and world.bodies.is_empty(), "an invalid drivetrain specification builds nothing")


func test_aborted_step_restores_the_crank_state() -> void:
	var a = free_space()
	var d = a.controls.drivetrain
	d.set_gear(2)
	a.controls.set_inputs(1.0, 0.0, 0.0)
	for k in 5:
		a.world.step()
	var crank: float = d.crank_rate
	var stalled: bool = d.stalled
	d.begin_step(DT, 1.0, 0.0)
	check(d.crank_rate != crank, "the explicit engine step changed the state")
	a.controls.clutch_constraint.reset_warm_start()
	check(d.crank_rate == crank and d.stalled == stalled, "reset_warm_start() (called on every aborted step) restores it")
	check_near(a.controls.clutch_constraint.accumulated_impulse, 0.0, 0.0, "and clears the clutch impulse")


func test_clutch_dump_launch_spins_the_rear_wheel_and_lifts_the_front() -> void:
	var a = MotorcycleBuilder.build(MotorcyclePrototype.config_with_collision())
	var d = a.controls.drivetrain
	d.set_gear(1)
	a.controls.set_inputs(1.0, 0.0, 0.0, 1.0)
	var guard: int = 0
	while d.engine_rpm() < 9000.0 and guard < 1200:
		a.world.step()
		guard += 1
	check(d.engine_rpm() >= 9000.0 and a.chassis.linear_velocity.length() < 0.05, "revved to 9000 rpm at a standstill with the clutch in (%s rpm)" % d.engine_rpm())
	a.controls.set_inputs(1.0, 0.0, 0.0, 0.0)
	var front_lifted: bool = false
	var max_wheel_torque: float = 0.0
	for k in 360:
		a.world.step()
		max_wheel_torque = maxf(max_wheel_torque, absf(d.last_output_torque))
		if not a.front_tire.is_touching():
			front_lifted = true
	var v: float = -a.chassis.linear_velocity.z
	check(a.world.numerical_fault == "", "no numerical fault")
	check(v > 5.0, "the launch accelerates the machine (%s m/s)" % v)
	check(d.wheel_rate() * 0.31 > 1.5 * v, "the rear tyre is spinning: surface speed %s m/s vs ground speed %s (a burnout / slide)" % [d.wheel_rate() * 0.31, v])
	check(front_lifted, "the dump lifts the front wheel at least briefly")
	check(max_wheel_torque <= d.spec.clutch_max_torque * d.spec.total_ratio(1) * (1.0 + 1.0e-6), "wheel torque never above capacity x ratio (%s N m)" % max_wheel_torque)


func test_wheelie_with_a_grippier_surface() -> void:
	var c = MotorcyclePrototype.config_with_collision()
	c.ground.friction = 1.3
	var a = MotorcycleBuilder.build(c)
	var d = a.controls.drivetrain
	d.set_gear(2)
	a.controls.set_inputs(1.0, 0.0, 0.0, 1.0)
	var guard: int = 0
	while d.engine_rpm() < 9000.0 and guard < 1200:
		a.world.step()
		guard += 1
	a.controls.set_inputs(1.0, 0.0, 0.0, 0.0)
	var max_pitch: float = 0.0
	var lifted_steps: int = 0
	for k in 240:
		a.world.step()
		max_pitch = maxf(max_pitch, rad_to_deg(asin(clampf((a.chassis.orientation * Vector3.FORWARD).y, -1.0, 1.0))))
		if not a.front_tire.is_touching():
			lifted_steps += 1
	check(a.world.numerical_fault == "", "no numerical fault")
	check(max_pitch > 30.0 and lifted_steps > 60, "with mu = 1.3 a second-gear dump is a real wheelie (pitch %s deg, front wheel up for %d steps)" % [max_pitch, lifted_steps])


func test_climbing_through_the_gears_is_stable() -> void:
	var a = MotorcycleBuilder.build(MotorcyclePrototype.config_with_collision())
	var d = a.controls.drivetrain
	d.set_gear(1)
	var throttle: float = 0.0
	var top_rpm: float = 0.0
	for k in 1200:
		throttle = minf(1.0, throttle + 2.5 * DT)
		a.controls.set_inputs(throttle, 0.0, 0.0, 0.0)
		a.world.step()
		top_rpm = maxf(top_rpm, d.engine_rpm())
		if d.engine_rpm() > 12500.0 and d.target_gear < 6 and d.shift_timer == 0.0:
			d.shift_up()
	check(a.world.numerical_fault == "", "no numerical fault through five upshifts")
	check(d.target_gear == 6, "reached sixth gear (%d)" % d.target_gear)
	check(-a.chassis.linear_velocity.z > 20.0, "and the machine is fast (%s m/s)" % -a.chassis.linear_velocity.z)
	check(top_rpm < d.spec.rev_limit_end_rpm + 100.0, "the rev limiter holds (%s rpm)" % top_rpm)


func test_scene_input_helpers_ramp_the_levers_and_read_the_clutch_key() -> void:
	var scene = load("res://Scenes/motorcycle_test.gd")
	check_near(scene.ramp_toward(0.0, 1.0, 2.5, 8.0, 0.1), 0.25, 1.0e-12, "throttle rises at the up rate")
	check_near(scene.ramp_toward(1.0, 0.0, 2.5, 8.0, 0.1), 0.2, 1.0e-12, "and falls at the down rate")
	check_near(scene.ramp_toward(0.9, 1.0, 2.5, 8.0, 0.1), 1.0, 0.0, "never overshoots the target")
	check_near(scene.ramp_toward(0.05, 0.0, 2.5, 8.0, 0.1), 0.0, 0.0, "nor undershoots it")
	check_near(scene.clutch_target_from_keys(func(k): return k == KEY_SHIFT), 1.0, 0.0, "Left Shift pulls the lever in")
	check_near(scene.clutch_target_from_keys(func(k): return false), 0.0, 0.0, "released otherwise")
