extends "res://Tests/sim_test_case.gd"
## M2.5.2 basic direct controls (throttle, brake, steering) and the integrated motorcycle behaviour. Expectations are written here:
## torque directions from the axis convention (forward rolling = NEGATIVE rate about the wheel's +X axle), brake magnitudes from the
## documented cap min(command, I_red |w_rel| / dt). Tolerances are stated where used.

const MotorcycleBuilder = preload("res://Simulation/Motorcycle/motorcycle_builder.gd")
const MotorcyclePrototype = preload("res://Simulation/Motorcycle/motorcycle_prototype.gd")

const DT: float = 1.0 / 120.0
## Rate noise (rad/s) of a relative wheel spin: the swingarm / fork carrier is coupled to the rest of the machine through the hinge and the
## shock, which moves the relative rate by a few 1e-4 rad/s (measured 3.5e-4 at 20 rad/s initial spin); 5e-3 is 14x that and 0.025 % of the spin.
const NOISE: float = 5.0e-3


## Assembly without ground and tyres, zero gravity: the controls alone act (a free-space fixture for torque / momentum checks).
func free_space():
	var c = MotorcyclePrototype.config_with_collision()
	c.ground = null
	c.front_tire = null
	c.rear_tire = null
	var world = SimWorld.new()
	world.config.gravity = Vector3.ZERO
	return MotorcycleBuilder.build(c, world)


## The same free-space fixture with the lean PID inactive (zero static gains, no gain schedule: the steering torque is exactly zero).
func free_space_without_lean_pid():
	var c = MotorcyclePrototype.config_with_collision()
	c.ground = null
	c.front_tire = null
	c.rear_tire = null
	c.controls.steering_kp = 0.0
	c.controls.steering_ki = 0.0
	c.controls.steering_kd = 0.0
	c.controls.gain_schedule = null
	var world = SimWorld.new()
	world.config.gravity = Vector3.ZERO
	return MotorcycleBuilder.build(c, world)


func apply_once(a) -> void:
	for body in a.world.bodies:
		body.clear_accumulators()
	a.controls.apply_forces(DT, a.world.config)


func test_zero_inputs_apply_nothing_to_the_wheels() -> void:
	var a = free_space()
	apply_once(a)
	for body in a.bodies():
		check(body.force_accumulator == Vector3.ZERO, "%s: no force at zero input" % body.body_name)
		if body != a.chassis:
			check(body.torque_accumulator == Vector3.ZERO, "%s: no torque at zero input" % body.body_name)
	# The idling engine is the only torque: its internal pair acts between the crank (scalar state) and the chassis.
	var f: Vector3 = a.controls.drivetrain.forward_axis()
	check_vec3_near(a.chassis.torque_accumulator, f * (-a.controls.drivetrain.last_engine_torque), 1.0e-6, "the chassis only carries the engine's reaction")
	check(a.controls.last_front_brake_torque == 0.0 and a.controls.last_rear_brake_torque == 0.0, "reported brake torques are zero")


func test_throttle_opens_the_engine_and_applies_no_wheel_torque() -> void:
	var a = free_space()
	var d = a.controls.drivetrain
	var previous: float = -INF
	for t in [0.25, 0.5, 1.0]:
		check(a.controls.set_inputs(t, 0.0, 0.0), "valid input %s" % t)
		d.crank_rate = 8000.0 * TAU / 60.0
		apply_once(a)
		check(d.last_engine_torque > previous, "engine torque grows with the throttle (%s N m)" % d.last_engine_torque)
		previous = d.last_engine_torque
		check(d.last_engine_torque <= 112.5, "never above the engine's peak torque")
		check(a.rear_wheel.torque_accumulator == Vector3.ZERO, "throttle %s: nothing reaches the wheel before the clutch is solved (neutral, no direct axle torque)" % t)
		for body in a.bodies():
			check(body.force_accumulator == Vector3.ZERO, "%s: throttle applies no force" % body.body_name)
		check_vec3_near(a.chassis.torque_accumulator, d.forward_axis() * (-d.last_engine_torque), 1.0e-6, "the engine's reaction acts on the chassis")


func test_throttle_does_not_accelerate_the_chassis_directly() -> void:
	var a = free_space()
	a.controls.set_gear(1)
	a.controls.set_inputs(1.0, 0.0, 0.0)
	for k in 120:
		a.world.step()
	check(a.world.total_linear_momentum().length() < 1.0e-3, "internal torque pairs: total linear momentum stays zero (%s)" % a.world.total_linear_momentum())
	var spin: float = a.rear_wheel.angular_velocity.dot(a.rear_wheel.orientation * Vector3.RIGHT)
	check(spin < -1.0, "the rear wheel spins forward through the engine, clutch and gearbox (%s rad/s)" % spin)


func test_rear_torque_moves_the_motorcycle_only_through_the_tyre() -> void:
	var a = MotorcycleBuilder.build(MotorcyclePrototype.config_with_collision())
	a.controls.set_gear(1)
	a.controls.set_inputs(1.0, 0.0, 0.0)
	for k in 240:
		a.world.step()
	check(a.chassis.linear_velocity.z < -1.0, "forward (-Z) motion after 2 s (%s m/s)" % a.chassis.linear_velocity.z)
	check(a.rear_tire.longitudinal_force() > 0.0 or a.rear_tire.longitudinal_force() < 0.0, "the tyre carries a longitudinal force")
	check(a.world.numerical_fault == "", "no numerical fault")
	# Same run with the tyre force switched off: the wheel spins up but the motorcycle does not accelerate.
	var b = MotorcycleBuilder.build(MotorcyclePrototype.config_with_collision())
	b.set_tire_forces_enabled(false)
	b.controls.set_gear(1)
	b.controls.set_inputs(1.0, 0.0, 0.0)
	for k in 240:
		b.world.step()
	check(absf(b.chassis.linear_velocity.z) < 0.05, "without tyre traction there is no forward acceleration (%s m/s)" % b.chassis.linear_velocity.z)


func test_brake_opposes_both_wheel_spins_with_the_documented_magnitude() -> void:
	var a = free_space()
	for sign in [-1.0, 1.0]:
		for pair in [[a.front_wheel, a.fork_slider, MotorcyclePrototype.MAX_FRONT_BRAKE_TORQUE], [a.rear_wheel, a.swingarm, MotorcyclePrototype.MAX_REAR_BRAKE_TORQUE]]:
			for body in a.world.bodies:
				body.angular_velocity = Vector3.ZERO
			var u: Vector3 = pair[0].orientation * Vector3.RIGHT
			pair[0].angular_velocity = u * (sign * 30.0)
			a.controls.set_inputs(0.0, 1.0, 0.0)
			apply_once(a)
			var torque: float = pair[0].torque_accumulator.dot(u)
			check(torque * sign < 0.0, "%s spinning %s: brake torque opposes it (%s)" % [pair[0].body_name, sign, torque])
			var i_w: float = u.dot(pair[0].inertia_world * u)
			var i_c: float = u.dot(pair[1].inertia_world * u)
			var i_red: float = 1.0 / (1.0 / i_w + 1.0 / i_c)
			check_near(absf(torque), minf(pair[2], 0.5 * i_red * 30.0 / DT), 1.0e-3, "%s: magnitude = min(command, 1/2 I_red |w| / dt)" % pair[0].body_name)
			check_vec3_near(pair[1].torque_accumulator, -pair[0].torque_accumulator, 1.0e-4, "reaction on the carrier")
	# Half brake gives half the commanded torque (while below the stopping cap).
	a.rear_wheel.angular_velocity = (a.rear_wheel.orientation * Vector3.RIGHT) * -30.0
	a.front_wheel.angular_velocity = Vector3.ZERO
	a.controls.set_inputs(0.0, 0.5, 0.0)
	apply_once(a)
	check_near(absf(a.rear_wheel.torque_accumulator.dot(a.rear_wheel.orientation * Vector3.RIGHT)), 0.5 * MotorcyclePrototype.MAX_REAR_BRAKE_TORQUE, 1.0e-3, "brake 0.5 = half the maximum")
	check(a.front_wheel.torque_accumulator == Vector3.ZERO, "a stationary front wheel gets no torque")


func test_brake_cannot_reverse_a_wheel_or_inject_energy() -> void:
	# Fixture: the lean PID is switched off (zero gains, no schedule). This test isolates the brake; with the PID on, its steering torque couples
	# gyroscopically into the spinning front wheel's relative rate (up to ~0.035 rad/s per step) and would be mistaken for brake work.
	var a = free_space_without_lean_pid()
	var u: Vector3 = a.rear_wheel.orientation * Vector3.RIGHT
	a.rear_wheel.angular_velocity = -u * 20.0
	a.front_wheel.angular_velocity = -u * 20.0
	a.controls.set_inputs(0.0, 1.0, 0.0)
	var worst_growth: float = -INF
	var reversed: bool = false
	var last: Array = [20.0, 20.0]
	for k in 600:
		a.world.step()
		var now: Array = []
		for pair in [[a.rear_wheel, a.swingarm], [a.front_wheel, a.fork_slider]]:
			var rate: float = (pair[0].angular_velocity - pair[1].angular_velocity).dot(u)
			reversed = reversed or rate > NOISE
			now.append(absf(rate))
		for i in 2:
			worst_growth = maxf(worst_growth, now[i] - last[i])
		last = now
	check(not reversed, "the wheel rotation never reverses sign")
	check(worst_growth < NOISE, "|relative spin| never grows, so the brake does no positive work (worst step %s rad/s)" % worst_growth)
	check(absf(a.rear_wheel.angular_velocity.dot(u)) < 1.0, "the rear wheel is braked to (almost) rest")
	# A stationary motorcycle with the brake on stays put.
	var b = free_space()
	b.controls.set_inputs(0.0, 1.0, 0.0)
	apply_once(b)
	check(b.rear_wheel.torque_accumulator == Vector3.ZERO and b.front_wheel.torque_accumulator == Vector3.ZERO, "no torque on stationary wheels")


func test_throttle_and_brake_together_in_neutral_apply_only_the_brake_to_the_wheel() -> void:
	var a = free_space()
	var u: Vector3 = a.rear_wheel.orientation * Vector3.RIGHT
	a.rear_wheel.angular_velocity = -u * 30.0
	a.controls.set_inputs(0.5, 0.5, 0.0)
	apply_once(a)
	var brake: float = 0.5 * MotorcyclePrototype.MAX_REAR_BRAKE_TORQUE
	check_near(a.rear_wheel.torque_accumulator.dot(u), brake, 1.0e-3, "neutral: the wheel gets the opposing brake torque only (the throttle drives the engine, not the wheel)")


## Rolling start: every body at v (m/s) forward, wheels spinning at the rolling rate (test setup, not a control).
func rolling_machine(v: float):
	var a = MotorcycleBuilder.build(MotorcyclePrototype.config_with_collision())
	for body in a.bodies():
		body.linear_velocity = Vector3(0.0, 0.0, -v)
	for wheel in [a.front_wheel, a.rear_wheel]:
		wheel.angular_velocity = (wheel.orientation * Vector3.RIGHT) * (-v / 0.31)
	return a


func lean_left(a) -> float:
	var up_c: Vector3 = a.chassis.orientation.inverse() * Vector3.UP
	return atan2(up_c.x, up_c.y)


func test_steering_torque_is_an_internal_pair_with_the_counter_steering_sign() -> void:
	var a = free_space()
	var j = a.steering_joint
	a.controls.set_inputs(0.0, 0.0, 1.0)
	for body in a.world.bodies:
		body.clear_accumulators()
	a.controls.apply_forces(DT, a.world.config)
	var axis: Vector3 = j.world_axis_a()
	var t: float = a.controls.last_steering_torque
	# Upright, target lean LEFT: the bars are torqued to the RIGHT (negative about the steering axis) = counter-steering.
	check(t < 0.0 and absf(t) <= MotorcyclePrototype.MAX_STEERING_TORQUE + 1.0e-9, "target lean left at zero lean: torque to the right, within the bound (%s N m)" % t)
	check_vec3_near(a.steering.torque_accumulator, axis * t, 1.0e-9, "the torque acts on the steering assembly about the steering axis")
	check_vec3_near(a.chassis.torque_accumulator, -axis * t + a.controls.drivetrain.forward_axis() * (-a.controls.drivetrain.last_engine_torque), 1.0e-9, "and the reaction on the chassis (internal pair; plus the idling engine's own reaction)")
	check(not j.motor_enabled and j.motor_max_torque == 0.0, "the hinge motor is not used")
	var b = free_space()
	b.controls.set_inputs(0.0, 0.0, -1.0)
	b.controls.apply_forces(DT, b.world.config)
	check(b.controls.last_steering_torque > 0.0, "target lean right: torque to the left")


func test_lean_target_is_reached_through_counter_steering_and_stays_in_the_hinge_limits() -> void:
	var a = rolling_machine(10.0)
	var j = a.steering_joint
	check(j.limit_enabled and absf(j.upper_limit - MotorcyclePrototype.STEERING_LIMIT) < 1.0e-9, "the configured limits are on the steering hinge")
	a.controls.set_inputs(0.0, 0.0, 1.0)
	var min_angle: float = 0.0
	var peak_angle: float = 0.0
	for k in 360:
		a.world.step()
		if k < 60:
			min_angle = minf(min_angle, j.angle())
		peak_angle = maxf(peak_angle, absf(j.angle()))
	var target: float = MotorcyclePrototype.MAX_LEAN_ANGLE
	check(min_angle < -1.0e-4, "counter-steering: the bars first turn to the RIGHT (%s rad)" % min_angle)
	check(lean_left(a) > 0.0 and absf(lean_left(a) - target) < 0.1 * target, "the machine leans left to about the target (%s of %s rad)" % [lean_left(a), target])
	check(peak_angle <= MotorcyclePrototype.STEERING_LIMIT + 5.0e-3, "the steering stays inside the hinge limit (peak %s rad)" % peak_angle)
	check(a.world.numerical_fault == "", "no fault")


func test_zero_steering_input_is_a_target_lean_of_zero_not_a_release() -> void:
	var a = rolling_machine(10.0)
	a.controls.set_inputs(0.0, 0.0, 1.0)
	for k in 120:
		a.world.step()
	check(a.controls.last_steering_torque != 0.0 and a.controls.steering_pid.last_output != 0.0, "torque is commanded while the input is held")
	a.controls.set_inputs(0.0, 0.0, 0.0)
	# Documented neutral behaviour (header of motorcycle_controls.gd): the PID keeps running (no reset) and the lean target slews back to 0.
	for k in 120:
		a.world.step()
	check(absf(a.controls.last_lean_target) < 1.0e-9, "the lean target slews back to zero (%s rad)" % a.controls.last_lean_target)
	for body in a.world.bodies:
		body.clear_accumulators()
	a.controls.apply_forces(DT, a.world.config)
	check(absf(a.controls.last_steering_torque + a.controls.steering_pid.last_output) < 1.0e-9, "the steering torque is still the (negated) PID output: the PID was not released")
	check(not a.steering_joint.motor_enabled and a.steering_joint.motor_max_torque == 0.0, "no hinge motor holds the front end")
	check(a.world.numerical_fault == "", "no fault")

func test_controls_are_evaluated_once_per_fixed_step() -> void:
	var a = free_space()
	a.controls.set_gear(1)
	a.controls.set_inputs(1.0, 0.0, 0.0)
	var before: float = a.rear_wheel.angular_velocity.dot(a.rear_wheel.orientation * Vector3.RIGHT)
	var steps: int = a.world.advance(4.0 * DT)
	check(steps == 4, "four fixed steps ran")
	var after: float = a.rear_wheel.angular_velocity.dot(a.rear_wheel.orientation * Vector3.RIGHT)
	var b = free_space()
	b.controls.set_gear(1)
	b.controls.set_inputs(1.0, 0.0, 0.0)
	for k in 4:
		b.world.step()
	check(after == b.rear_wheel.angular_velocity.dot(b.rear_wheel.orientation * Vector3.RIGHT), "advance() over several steps = the same number of single steps: the torque acts at every fixed step")
	check(after < before - 0.1, "and it did spin the wheel up")


func test_input_validation_and_safe_removal() -> void:
	var a = free_space()
	a.controls.set_inputs(0.3, 0.2, -0.4)
	for bad in [[NAN, 0.0, 0.0], [1.5, 0.0, 0.0], [-0.1, 0.0, 0.0], [0.0, 1.1, 0.0], [0.0, NAN, 0.0], [0.0, 0.0, 2.0], [0.0, 0.0, INF]]:
		check(not a.controls.set_inputs(bad[0], bad[1], bad[2]), "input %s is refused" % [bad])
	check(a.controls.throttle == 0.3 and a.controls.brake == 0.2 and a.controls.steering == -0.4, "refused inputs leave the old values")
	a.controls.throttle = NAN
	check(not a.controls.validate().is_empty() and not a.world.step(), "an invalid value written directly stops the world instead of being simulated")
	a.controls.throttle = 0.0
	check(a.world.step(), "and stepping resumes when valid")
	a.world.remove_body(a.rear_wheel)
	check(not a.world.force_providers.has(a.controls), "removing a body drops the provider")
	check(a.world.step(), "the world keeps stepping")
	var b = free_space()
	b.controls.set_inputs(0.0, 0.0, 1.0)
	b.world.step()
	b.remove_controls()
	check(not b.steering_joint.motor_enabled and b.controls == null and b.world.force_providers.size() == 2, "assembly teardown releases the motor and the provider")


func test_integrated_fall_and_combined_inputs_are_stable() -> void:
	# Fall: a small lateral disturbance (no stabilizer exists); the machine topples onto its structural boxes and settles.
	var a = MotorcycleBuilder.build(MotorcyclePrototype.config_with_collision())
	for body in a.bodies():
		body.linear_velocity = Vector3(0.3, 0.0, 0.0)
	var box_contact_seen: Dictionary = {}
	var worst_gap: float = INF
	for k in 1200:
		a.world.step()
		for name in ["chassis", "steering", "fork_slider", "swingarm"]:
			if not a.active_box_contacts(name).is_empty():
				box_contact_seen[name] = true
		for c in a.all_box_contacts():
			if c.contact_active:
				worst_gap = minf(worst_gap, c.signed_gap())
	check(a.world.numerical_fault == "", "no numerical fault during the fall")
	check(a.chassis.position.y < 0.45 or not box_contact_seen.is_empty(), "the motorcycle fell (chassis height %s)" % a.chassis.position.y)
	check(box_contact_seen.has("chassis"), "structural parts touched the ground: %s" % [box_contact_seen.keys()])
	check(worst_gap > -0.02, "box penetration stays bounded (%s m)" % worst_gap)
	var speed: float = 0.0
	for body in a.bodies():
		speed = maxf(speed, body.linear_velocity.length())
	check(speed < 1.0, "after settling nothing moves fast (%s m/s)" % speed)
	# Combined inputs on a running machine: no instability.
	var b = MotorcycleBuilder.build(MotorcyclePrototype.config_with_collision())
	b.controls.set_gear(1)
	b.controls.set_inputs(1.0, 0.0, 0.0)
	for k in 240:
		b.world.step()
	var v_before: float = -b.chassis.linear_velocity.z
	check(v_before > 1.0, "throttle accelerates the motorcycle (%s m/s)" % v_before)
	b.controls.set_inputs(0.0, 1.0, 0.0, 1.0)  # brake with the clutch pulled in, as a rider does (a locked first gear keeps driving the wheel)
	for k in 120:
		b.world.step()
	var v_after: float = -b.chassis.linear_velocity.z
	check(v_after < v_before - 0.3, "braking reduces the forward speed (%s -> %s m/s)" % [v_before, v_after])
	b.controls.set_inputs(0.5, 0.3, 1.0, 0.5)
	for k in 120:
		b.world.step()
	check(b.world.numerical_fault == "" and b.chassis.position.is_finite(), "combined throttle, brake and steering run without numerical trouble")
	check(not b.steering_joint.motor_enabled and b.controls.last_steering_torque == 0.0, "without a rider the steering command drives no motor and applies no torque")
