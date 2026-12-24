extends "res://Tests/sim_test_case.gd"
## M3 Stage 3A.1: request limit / capacity envelope / achieved torque, the supported operating range and the runtime-state reset.

const MotorcyclePrototype = preload("res://Simulation/Motorcycle/motorcycle_prototype.gd")
const MotorcycleBuilder = preload("res://Simulation/Motorcycle/motorcycle_builder.gd")
const RiderBuilder = preload("res://Simulation/Rider/rider_builder.gd")
const RiderSpec = preload("res://Simulation/Rider/rider_spec.gd")
const RiderActuatorConfig = preload("res://Simulation/Rider/rider_actuator_config.gd")
const DT: float = 1.0 / 120.0


func _rig(muscle: bool = true) -> Dictionary:
	var world: SimWorld = SimWorld.new()
	var bike = MotorcycleBuilder.build(MotorcyclePrototype.config_with_patches(), world)
	var cfg = RiderActuatorConfig.new()
	cfg.experimental_muscle_elbow_r = muscle
	var spec: RiderSpec = RiderSpec.new()
	spec.steering_pose = false  # actuator-layer fixture: this test commands the joint targets itself
	spec.actuator_config = cfg
	var rider = RiderBuilder.build(bike, spec)
	check(rider != null, "the rider builds")
	return {"world": world, "bike": bike, "rider": rider, "controller": rider.controller, "actuator": rider.controller.actuators["elbow_r"]}


## Kinematic placement of the forearm (fixture only) at hinge angle `theta` with hinge rate `rate`.
func _place(rig: Dictionary, theta: float, rate: float = 0.0) -> void:
	var joint = rig.rider.joints["elbow_r"]
	var pivot: Vector3 = joint.world_anchor_a()
	var axis: Vector3 = joint.world_axis_a()
	var q: Quaternion = Quaternion(axis, theta - joint.angle())
	var fore = rig.rider.bodies["forearm_r"]
	fore.position = pivot + q * (fore.position - pivot)
	fore.orientation = (q * fore.orientation).normalized()
	fore.angular_velocity = axis * rate
	fore.linear_velocity = (axis * rate).cross(fore.position - pivot)


func test_request_limit_and_capacity_envelope_are_separate() -> void:
	var rig: Dictionary = _rig()
	var a = rig.actuator
	check_near(a.request_limit(), 45.0, 1.0e-9, "request limit = configured max torque")
	a.set_target_angle(0.3)
	a.apply(DT)
	check_near(a.output_limit(), maxf(a.flexor.torque_capacity, -a.extensor.torque_capacity), 1.0e-12, "envelope = the larger torque capacity")
	var at_rest: float = a.output_limit()
	_place(rig, 0.7)
	a.apply(DT)
	check(absf(a.output_limit() - at_rest) > 1.0, "the envelope follows geometry (%.2f / %.2f)" % [at_rest, a.output_limit()])
	var still: float = a.extensor.torque_capacity
	_place(rig, 0.7, -3.0)
	a.apply(DT)
	check(absf(a.extensor.torque_capacity - still) > 0.5, "the envelope follows the force-velocity multiplier")
	a.kp = 1.0e5
	_place(rig, 0.0)
	a.apply(DT)
	check(a.request_clamped and absf(a.desired_torque) == 45.0, "the request is clamped by the request limit, not the envelope")
	var pd = _rig(false).actuator
	check(pd.output_limit() == pd.max_torque and pd.request_limit() == pd.max_torque, "PD: both limits are max_torque")


func test_output_never_exceeds_the_envelope_including_reversals() -> void:
	var rig: Dictionary = _rig()
	var a = rig.actuator
	var worst: float = -INF
	var residual_seen: bool = false
	for k in 41:
		var theta: float = lerpf(rig.rider.joints["elbow_r"].lower_limit, rig.rider.joints["elbow_r"].upper_limit, k / 40.0)
		for rate in [-8.0, -2.0, 0.0, 2.0, 8.0]:
			_place(rig, theta, rate)
			for target in [-10.0, 10.0, -10.0]:
				a.set_target_angle(target, 0.0, false)
				for i in 3:
					a.apply(DT)
					worst = maxf(worst, a.output_magnitude() - a.output_limit())
					residual_seen = residual_seen or (a.flexor.tension > 0.0 and a.extensor.tension > 0.0)
	check(worst <= 1.0e-9, "|achieved| <= envelope everywhere (worst excess %s)" % worst)
	check(residual_seen, "reversals with both muscles residually active were exercised")


func test_controller_ratio_uses_the_envelope() -> void:
	var rig: Dictionary = _rig()
	rig.controller.pose.transition_joint("elbow_r", 0.5, 0.1)
	for i in 30:
		rig.world.step()
	for name in rig.controller.actuators:
		rig.controller.actuators[name].enabled = name == "elbow_r"
	rig.world.step()
	var a = rig.actuator
	check(a.output_limit() > 0.0, "a capacity exists")
	check_near(rig.controller.max_torque_ratio, a.output_magnitude() / a.output_limit(), 1.0e-9, "ratio = achieved / capacity")


func test_no_stale_capacity_when_disabled_or_invalid() -> void:
	var a = _rig().actuator
	a.set_target_angle(0.3)
	a.apply(DT)
	check(a.output_limit() > 0.0, "capacity while active")
	a.enabled = false
	a.apply(DT)
	check(a.output_limit() == 0.0 and a.output_magnitude() == 0.0 and a.flexor.torque_capacity == 0.0, "disabled: nothing reported")
	a.enabled = true
	a.apply(DT)
	a.extensor.max_force = -1.0
	a.apply(DT)
	check(a.output_limit() == 0.0 and a.output_magnitude() == 0.0 and a.extensor.torque_capacity == 0.0, "invalid: nothing reported")


func test_supported_range_boundaries_and_limiter() -> void:
	var rig: Dictionary = _rig()
	var a = rig.actuator
	var joint = rig.rider.joints["elbow_r"]
	var lo: float = a.supported_lower
	var hi: float = a.supported_upper
	check(a.range_valid and lo >= joint.lower_limit and hi < joint.upper_limit - 0.05, "range %.4f .. %.4f lies inside the hinge" % [lo, hi])
	check(a.limit_target_angle(10.0) == hi and a.limit_target_angle(-10.0) == lo, "targets are limited to it")
	a.set_target_angle(10.0)
	check(a.target_limited and a.target_angle == hi, "the limitation is flagged")
	for theta in [lo + 0.001, hi - 0.001]:
		_place(rig, theta)
		a.apply(DT)
		check(not a.outside_range and a.flexor.torque_capacity >= 15.0 - 0.01 and a.extensor.torque_capacity <= -15.0 + 0.01,
			"inside at %.4f: capacities %.2f / %.2f" % [theta, a.flexor.torque_capacity, a.extensor.torque_capacity])
	_place(rig, hi + 0.001)
	a.apply(DT)
	check(a.outside_range and a.fault_count == 0, "just outside is reported as a limitation, not a fault")
	check(a.limit_target_angle(10.0) == hi, "the range does not move with the current angle")


func test_full_range_sweep_never_reverses_and_recovers() -> void:
	var rig: Dictionary = _rig()
	var a = rig.actuator
	var joint = rig.rider.joints["elbow_r"]
	var bad: int = 0
	var unavailable_seen: bool = false
	var theta: float = joint.lower_limit
	while theta <= joint.upper_limit:
		_place(rig, theta)
		for sign_value in [1.0, -1.0]:
			a.reset_runtime_state()
			a.set_target_angle(theta + sign_value, 0.0, false)
			a.apply(DT)
			if a.generalized_torque * sign_value < -1.0e-9 or not is_finite(a.generalized_torque):
				bad += 1
			for m in [a.flexor, a.extensor]:
				if not m.geometry_ok:
					unavailable_seen = m.unavailable_reason == m.Unavailable.MOMENT_ARM and m.torque_capacity == 0.0
		theta += 0.005
	check(bad == 0, "no reversed or non-finite torque (%d)" % bad)
	check(unavailable_seen, "an unavailable muscle names its reason and has zero capacity")
	_place(rig, joint.upper_limit)
	a.reset_runtime_state()
	a.set_target_angle(joint.upper_limit - 1.0, 0.0, false)
	a.apply(DT)
	check(not a.flexor.geometry_ok and a.flexor.unavailable_reason == a.flexor.Unavailable.MOMENT_ARM and a.extensor.geometry_ok,
		"at the hinge's upper limit the flexor alone is off (its arm is below min_moment_arm)")
	check(a.outside_range and a.capacity_saturated and a.saturated, "loss of authority is reported")
	_place(rig, 0.0)
	a.apply(DT)
	check(not a.outside_range and a.flexor.geometry_ok and a.extensor.geometry_ok and a.output_limit() > 15.0, "recovers inside the range")
	check(rig.world.numerical_fault == "" and a.fault_count == 0, "no fault")


func test_reset_restores_the_documented_state() -> void:
	var rig: Dictionary = _rig()
	var a = rig.actuator
	a.set_target_angle(0.5)
	a.world_step = 1
	a.apply(DT)
	a.world_step = 2
	a.apply(DT)
	check(a.flexor.activation > 0.0 and a.flexor.pending_activation > a.flexor.activation, "active with a pending stage")
	a.fault_count = 3
	a.flexor.geometry_fault_count = 4
	rig.controller.reset_runtime_state()
	for m in [a.flexor, a.extensor]:
		check(m.activation == 0.0 and m.pending_activation == 0.0 and m.command == 0.0 and m.tension == 0.0 and m.torque_capacity == 0.0, "%s at rest" % m.muscle_name)
	check(a.output_magnitude() == 0.0 and a.output_limit() == 0.0 and a.desired_torque == 0.0 and a.commanded_torque == 0.0 and a.world_step == -1, "no output")
	check(a.fault_count == 3 and a.flexor.geometry_fault_count == 4 and a.target_angle > 0.0, "lifetime counters and targets survive")
	a.world_step = 9
	a.apply(DT)
	check(a.flexor.activation == 0.0, "the discarded stage is not committed later")


func _snapshot(world) -> Array:
	var bodies: Array = []
	for b in world.bodies:
		bodies.append([b.position, b.orientation, b.linear_velocity, b.angular_velocity])
	var impulses: Array = []
	for c in world.constraints:
		impulses.append(c.rows.map(func(row): return row.accumulated_impulse))
	return [bodies, impulses]


func _replay(rig: Dictionary, snap: Array, reset: bool = true) -> Array:
	for i in rig.world.bodies.size():
		var b = rig.world.bodies[i]
		b.position = snap[0][i][0]
		b.orientation = snap[0][i][1]
		b.linear_velocity = snap[0][i][2]
		b.angular_velocity = snap[0][i][3]
	for i in rig.world.constraints.size():
		for j in rig.world.constraints[i].rows.size():
			rig.world.constraints[i].rows[j].accumulated_impulse = snap[1][i][j]
	if reset:
		rig.controller.reset_runtime_state()
	var trace: Array = []
	for i in 60:
		rig.world.step()
		trace.append(rig.rider.joints["elbow_r"].angle())
	return trace


func test_reset_makes_a_restored_experiment_reproducible() -> void:
	var rig: Dictionary = _rig()
	for i in 40:
		rig.world.step()
	var snap: Array = _snapshot(rig.world)
	var first: Array = _replay(rig, snap)
	var second: Array = _replay(rig, snap)
	var worst: float = 0.0
	for i in first.size():
		worst = maxf(worst, absf(first[i] - second[i]))
	# Constraint-internal state outside bodies and row impulses (hinge angle tracker, grip timers, contact state) is not snapshotted: the all-PD
	# rider alone replays to 1.0e-3 rad. Measured here 2.9e-3 with the reset, 2.7e-2 without it.
	check(worst < 5.0e-3, "replay with reset differs by at most 5e-3 rad (measured %s)" % worst)
	var stale: Array = _replay(rig, snap, false)
	var stale_worst: float = 0.0
	for i in first.size():
		stale_worst = maxf(stale_worst, absf(first[i] - stale[i]))
	check(stale_worst > 1.0e-2, "without the reset the replay starts from another muscle state (%s)" % stale_worst)


func test_reset_leaves_the_pd_unchanged() -> void:
	var one: Dictionary = _rig(false)
	var two: Dictionary = _rig(false)
	for i in 40:
		one.world.step()
		two.controller.reset_runtime_state()
		two.world.step()
	check(one.rider.bodies["forearm_r"].position == two.rider.bodies["forearm_r"].position, "bit-identical")
