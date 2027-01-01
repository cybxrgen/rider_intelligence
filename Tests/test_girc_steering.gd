extends "res://Tests/sim_test_case.gd"
## GIRC steering effort: physical transfer (held motorcycle), controller signs and gating, mode isolation, live riding.

const Rig = preload("res://Tests/prediction_rig.gd")
const Hold = preload("res://Tests/muscle_rig.gd")
const Source = preload("res://Simulation/Rider/girc/rider_pose_source.gd")
const Generator = preload("res://Simulation/Rider/girc/girc_pose_generator.gd")
const Effort = preload("res://Simulation/Rider/girc/rider_steering_effort_controller.gd")
const Mapper = preload("res://Simulation/Rider/girc/rider_arm_effort_mapper.gd")
const State = preload("res://Simulation/Rider/girc/rider_dynamic_state.gd")
const Estimator = preload("res://Simulation/Rider/girc/motorcycle_state_estimator.gd")
const DT: float = 1.0 / 120.0


## Mean measured steering-axis moment (N m) with the motorcycle held and the arms solved for `offset`.
func _moment(offset: float, release: Array = []) -> float:
	var rig = Rig.new(0.0)
	Hold.hold_motorcycle(rig.world, rig.bike, rig.rider.controller)
	var g := Generator.new()
	g.setup(rig.rider)
	var st := _state(15.0)
	for side in release:
		rig.rider.grips[side].release("test")
		st.put("grip_held_" + side, false)
	var cmd := {"offset": 0.0}
	rig.rider.controller.target_generator = func(controller, dt: float) -> void:
		g.compute(st, null, 0.0, {}, dt)
		var joints: Dictionary = g.target.joints.duplicate()
		joints.merge(g.arm_solution(cmd.offset), true)
		for n in joints:
			controller.pose.set_continuous_target(n, joints[n], null, true)
	var total: float = 0.0
	for i in 360:
		cmd.offset = offset * clampf((i - 120) / 30.0, 0.0, 1.0)
		rig.world.step()
		if i >= 300:
			for side in ["right", "left"]:
				var grip = rig.rider.grips[side]
				if grip.gripped:
					total += Estimator.grip_torque_on_bar(grip, DT, rig.bike.steering_joint.world_anchor_a(),
						rig.bike.steering_joint.world_axis_a()) / 60.0
	for n in Generator.ARM_JOINTS:
		check(not rig.rider.controller.actuators[n].saturated, "%s not saturated at offset %s" % [n, offset])
	return total


func _state(speed: float, roll: float = 0.0, steering: float = 0.0) -> State:
	var s := State.new()
	s.time = 0.0
	s.put("orientation", Quaternion.IDENTITY)
	s.put("forward_speed", speed)
	s.put("roll", roll)
	s.put("angular_velocity", Vector3.ZERO)
	s.put("steering_angle", steering)
	s.put("steering_rate", 0.0)
	for f in ["grip_held_left", "grip_held_right", "peg_held_left", "peg_held_right", "front_contact", "rear_contact"]:
		s.put(f, true)
	return s


func test_a_arm_offset_gives_signed_mirrored_monotonic_moment() -> void:
	var zero := _moment(0.0)
	var values: Array = []
	for offset in [0.025, 0.05, 0.1]:
		var plus := _moment(offset)
		check_near(plus, -_moment(-offset), 0.5, "mirrored at %s" % offset)
		check_near(plus, 395.0 * offset, 0.05 * 395.0 * offset, "mapper gain at %s" % offset)
		values.append(plus)
	check(absf(zero) < 0.5 and values[0] > 0.0 and values[1] > values[0] and values[2] > values[1], "monotonic from zero")


func test_b_one_hand_still_responds_with_the_right_sign() -> void:
	var base := _moment(0.0, ["right"])
	check(_moment(0.05, ["right"]) > base + 4.0 and _moment(-0.05, ["right"]) < base - 4.0, "one-hand slope")
	check(_moment(0.05, ["right", "left"]) == 0.0, "no hands, no moment")


func test_c_controller_signs_countersteer_and_gating() -> void:
	var c := Effort.new()
	check(c.compute(_state(15.0), 0.0, 0.0, DT) == 0.0 and c.valid, "upright and straight: no effort")
	var left: float = c.compute(_state(15.0), 0.0, 1.0, DT)
	c.reset()
	var right: float = c.compute(_state(15.0), 0.0, -1.0, DT)
	check(left < 0.0 and right > 0.0 and absf(left + right) < 1.0e-9, "left command first pushes the bar right, mirrored")
	c.reset()
	check(c.compute(_state(15.0, 0.1), 0.0, 0.0, DT) > 0.0, "leaning left: bar towards the fall")
	for case in [[_state(2.0), 0.0], [_state(15.0), 1.0], [null, 0.0]]:
		c.reset()
		check(c.compute(case[0], case[1], 1.0, DT) == 0.0 and not c.valid, "gated: " + c.status)
	var airborne := _state(15.0)
	airborne.put("front_contact", false)
	check(c.compute(airborne, 0.0, 1.0, DT) == 0.0 and c.status == "wheel contact lost", "contact loss")
	check(absf(c.compute(_state(15.0, 1.0), 0.0, -1.0, DT)) <= c.max_effort, "bounded")


func test_d_mapper_bounds_and_limit_flags() -> void:
	var m := Mapper.new()
	m.compute(1000.0, true, true, false, 1.0)
	check(m.offset == m.max_offset and m.limited, "offset limit")
	m.reset()
	m.compute(20.0, false, true, false, 1.0)
	check(m.limited and m.hands == 1, "one hand is limited")
	m.compute(20.0, true, true, true, 1.0)
	check(m.limited, "saturated arm is limited")
	m.compute(0.0, true, true, false, DT)
	check(m.offset > 0.0, "withdrawal is rate limited")


func _drive(mode: int, steering_mode: int, command: float, seconds: float = 3.0) -> Dictionary:
	var rig = Rig.new(15.0)
	var source = Source.install(rig.rider)
	source.set_mode(mode)
	source.set_steering_mode(steering_mode)
	source.recording = true
	var fell: bool = false
	for i in roundi(seconds / DT):
		rig.bike.controls.set_inputs(0.0, 0.0, command if i >= 240 else 0.0)
		fell = not rig.world.step() or fell
	var bodies: Array = []
	for b in rig.world.bodies:
		bodies.append_array([b.position, b.orientation, b.linear_velocity, b.angular_velocity])
	var up: Vector3 = rig.bike.chassis.orientation.inverse() * Vector3.UP
	return {"bodies": str(bodies), "source": source, "rig": rig, "roll": atan2(up.x, up.y), "fell": fell}


func test_e_disabled_and_shadow_do_not_touch_physics() -> void:
	for mode in [Source.Mode.LEGACY, Source.Mode.GIRC_SHADOW, Source.Mode.GIRC_LIVE]:
		var off := _drive(mode, Source.SteeringMode.DISABLED, 0.5)
		var shadow := _drive(mode, Source.SteeringMode.SHADOW, 0.5)
		check(off.bodies == shadow.bodies, "shadow is bit identical in %s" % Source.MODE_NAMES[mode])
		check(shadow.source.effort.status != "idle", "shadow computes")
		if mode != Source.Mode.GIRC_LIVE:
			check(_drive(mode, Source.SteeringMode.LIVE, 0.5).bodies == off.bodies, "LIVE needs GIRC_LIVE pose")


func test_f_live_rides_straight_and_countersteers_both_ways() -> void:
	var straight := _drive(Source.Mode.GIRC_LIVE, Source.SteeringMode.LIVE, 0.0, 8.0)
	check(not straight.fell and absf(straight.roll) < 0.03, "upright, roll %.3f" % straight.roll)
	for command in [0.5, -0.5]:
		var turn := _drive(Source.Mode.GIRC_LIVE, Source.SteeringMode.LIVE, command, 6.0)
		check(not turn.fell and turn.roll * command > 0.0 and absf(turn.roll - 0.35 * command) < 0.04, "turn roll %.3f" % turn.roll)
		var first: float = 0.0
		for row in turn.source.rows.slice(240, 280):
			if absf(row.steering) > absf(first):
				first = row.steering
		check(first * command < 0.0, "bar first goes opposite (%.4f)" % first)
		check(turn.rig.bike.controls.last_steering_torque == 0.0, "no direct steering torque")
