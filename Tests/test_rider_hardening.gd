extends "res://Tests/sim_test_case.gd"
## M3 Stage 2.1 hardening of the active rider controller. Groups: A actuator validation (one rule set, run-time safety), B discrete transitions vs
## continuous targets, C the actuator contract, D the wrist / grip diagnosis. Everything here is deterministic. Tolerances are stated at each check;
## the numeric bounds of group D are measured values (see Documentation/PROJECT_STATE.md, "M3 Stage 2.1") with the margin noted next to them.
## The free prototype motorcycle topples after ~3 s, so integrated runs stay at 2.4 s (as in test_rider_active_control.gd).

const MotorcyclePrototype = preload("res://Simulation/Motorcycle/motorcycle_prototype.gd")
const MotorcycleBuilder = preload("res://Simulation/Motorcycle/motorcycle_builder.gd")
const RiderBuilder = preload("res://Simulation/Rider/rider_builder.gd")
const RiderSpec = preload("res://Simulation/Rider/rider_spec.gd")
const RiderController = preload("res://Simulation/Rider/rider_controller.gd")
const RiderActuator = preload("res://Simulation/Rider/rider_actuator.gd")
const RiderJointActuator = preload("res://Simulation/Rider/rider_joint_actuator.gd")
const RiderActuatorConfig = preload("res://Simulation/Rider/rider_actuator_config.gd")
const RiderPoseController = preload("res://Simulation/Rider/rider_pose_controller.gd")
const RiderBallJoint = preload("res://Simulation/Rider/rider_ball_joint.gd")
const HingeJoint = preload("res://Simulation/Solver/hinge_joint_constraint.gd")

const DT: float = 1.0 / 120.0
const ACTUATOR_KEYS: Array = ["kp", "kd", "max_torque", "stability_scale", "limit_margin"]
## [field, invalid value]: finite-but-invalid values (the old cheap check accepted the first four) and non-finite ones.
const INVALID_CASES: Array = [["kp", -1.0], ["kd", -0.1], ["max_torque", 0.0], ["max_torque", -5.0], ["stability_scale", 0.5], ["limit_margin", 0.6],
	["limit_margin", -0.01], ["kp", NAN], ["kd", INF], ["max_torque", NAN], ["max_torque", INF], ["stability_scale", NAN], ["limit_margin", NAN], ["kp", INF]]


# --- Rigs ---

func _rig(config = null) -> Dictionary:
	var world: SimWorld = SimWorld.new()
	var bike = MotorcycleBuilder.build(MotorcyclePrototype.config_with_patches(), world)
	var bodies_before: int = world.bodies.size()
	var spec: RiderSpec = RiderSpec.new()
	spec.steering_pose = false  # actuator-layer fixture: this test commands the joint targets itself
	spec.actuator_config = config
	var rider = RiderBuilder.build(bike, spec)
	return {"world": world, "bike": bike, "rider": rider, "bodies_before": bodies_before, "controller": rider.controller if rider != null else null}


func _ball_rig() -> Dictionary:
	var world: SimWorld = make_world()
	var parent: SimRigidBody = make_body(50.0, SimMassProperties.diagonal_inertia(Vector3(5.0, 5.0, 5.0)), Vector3.ZERO)
	var child: SimRigidBody = make_body(5.0, SimMassProperties.diagonal_inertia(Vector3(0.1, 0.12, 0.09)), Vector3(0.0, 0.3, 0.0))
	world.add_body(parent)
	world.add_body(child)
	var joint = RiderBallJoint.from_world(parent, child, Vector3(0.0, 0.1, 0.0), Vector3.UP, 2.9, 2.9)
	world.add_constraint(joint)
	var actuator = RiderJointActuator.create("test_ball", joint, {"kp": 20.0, "kd": 1.0, "max_torque": 40.0})
	return {"world": world, "parent": parent, "child": child, "joint": joint, "actuator": actuator}


func _hinge_rig() -> Dictionary:
	var world: SimWorld = make_world()
	var parent: SimRigidBody = make_body(50.0, SimMassProperties.diagonal_inertia(Vector3(5.0, 5.0, 5.0)), Vector3.ZERO)
	var child: SimRigidBody = make_body(2.0, SimMassProperties.diagonal_inertia(Vector3(0.05, 0.05, 0.05)), Vector3(0.0, 0.3, 0.0))
	world.add_body(parent)
	world.add_body(child)
	var joint = HingeJoint.from_world(parent, child, Vector3(0.0, 0.1, 0.0), Vector3.RIGHT, Vector3.UP)
	world.add_constraint(joint)
	var actuator = RiderJointActuator.create("test_hinge", joint, {"kp": 20.0, "kd": 1.0, "max_torque": 40.0})
	return {"world": world, "parent": parent, "child": child, "joint": joint, "actuator": actuator}


## Minimal contract implementation (no joint, no bodies): records what the pose controller writes.
class StubActuator extends "res://Simulation/Rider/rider_actuator.gd":
	var hinge: bool = false
	var writes: int = 0

	func coordinate_type() -> int:
		return Coordinate.HINGE if hinge else Coordinate.BALL

	func set_target_angle(angle: float, velocity: float = 0.0, limit: bool = true) -> float:
		writes += 1
		return super.set_target_angle(angle, velocity, limit)

	func set_target_orientation(orientation: Quaternion, angular_velocity: Vector3 = Vector3.ZERO, limit: bool = true) -> Quaternion:
		writes += 1
		return super.set_target_orientation(orientation, angular_velocity, limit)


func _stub(joint_name: String, hinge: bool):
	var stub = StubActuator.new()
	stub.joint_name = joint_name
	stub.hinge = hinge
	return stub


## Pose controller on three stubs: elbow_r (hinge), shoulder_r and lumbar (ball). Speed caps from the default config (elbow 3, shoulder 2.5, spine 1.5 rad/s).
func _pose() -> Dictionary:
	var stubs: Dictionary = {"elbow_r": _stub("elbow_r", true), "shoulder_r": _stub("shoulder_r", false), "lumbar": _stub("lumbar", false)}
	return {"pose": RiderPoseController.new(stubs.values()), "stubs": stubs}


func _rotation_angle(a: Quaternion, b: Quaternion) -> float:
	return RiderJointActuator.rotation_vector(b * a.inverse()).length()


# =====================================================================================================================================
# A. Actuator validation
# =====================================================================================================================================

func test_a1_one_rule_set_every_path_agrees() -> void:
	# The shared predicate, the dictionary validation (RiderActuatorConfig.validate) and the live actuator (validate / is_config_valid) must give the
	# same verdict for every value. Rules: kp, kd >= 0; max_torque > 0; stability_scale >= 1; limit_margin in [0, 0.5); all finite.
	var table: Array = [
		["kp", 0.0, true], ["kp", 8.0, true], ["kp", -1.0, false], ["kp", NAN, false], ["kp", INF, false], ["kp", -INF, false],
		["kd", 0.0, true], ["kd", -0.001, false], ["kd", NAN, false], ["kd", INF, false],
		["max_torque", 8.0, true], ["max_torque", 1.0e-9, true], ["max_torque", 0.0, false], ["max_torque", -1.0, false], ["max_torque", NAN, false], ["max_torque", INF, false],
		["stability_scale", 1.0, true], ["stability_scale", 4.0, true], ["stability_scale", 0.999, false], ["stability_scale", 0.0, false], ["stability_scale", NAN, false], ["stability_scale", INF, false],
		["limit_margin", 0.0, true], ["limit_margin", 0.05, true], ["limit_margin", 0.499, true], ["limit_margin", 0.5, false], ["limit_margin", -0.01, false], ["limit_margin", NAN, false], ["limit_margin", INF, false]]
	var rig: Dictionary = _ball_rig()
	var actuator = rig.actuator
	check(actuator.validate().is_empty() and actuator.is_config_valid(), "the fixture actuator starts valid")
	for row in table:
		var key: String = row[0]
		var value: float = row[1]
		var expected: bool = row[2]
		check(RiderActuatorConfig.value_ok(key, value) == expected, "value_ok(%s, %s) = %s" % [key, value, expected])
		var config = RiderActuatorConfig.new()
		if key == "limit_margin":
			config.limit_margin = value
		else:
			config.regions["elbow"][key] = value
		check(config.validate().is_empty() == expected, "RiderActuatorConfig.validate agrees for %s = %s (%s)" % [key, value, expected])
		var original: float = actuator.get(key)
		actuator.set(key, value)
		check(actuator.is_config_valid() == expected, "is_config_valid agrees for %s = %s" % [key, value])
		check(actuator.validate().is_empty() == expected, "validate() agrees for %s = %s" % [key, value])
		if not expected:
			var named: bool = false
			for message in actuator.validate():
				named = named or key in message
			check(named, "the message names '%s' (value %s)" % [key, value])
		actuator.set(key, original)
		check(actuator.is_config_valid() and actuator.validate().is_empty(), "restoring %s makes the actuator valid again (the cache follows the value)" % key)
	check(not RiderActuatorConfig.value_ok("kp", "8") and not RiderActuatorConfig.value_ok("kp", null), "a non-number is not a valid value")
	check(RiderActuatorConfig.value_ok("kp", 5), "an integer is a valid number")
	check(not RiderActuatorConfig.value_ok("no_such_key", 1.0), "an unknown key is not an actuator parameter")


func test_a2_construction_rejects_every_invalid_value() -> void:
	for case in INVALID_CASES:
		for build_hinge in [false, true]:
			var rig: Dictionary = _hinge_rig() if build_hinge else _ball_rig()
			var values: Dictionary = {"kp": 20.0, "kd": 1.0, "max_torque": 40.0, "stability_scale": 1.0}
			var margin: float = 0.05
			if case[0] == "limit_margin":
				margin = case[1]
			else:
				values[case[0]] = case[1]
			var made = RiderJointActuator.create("x", rig.joint, values, margin)
			check(made == null, "create() refuses %s = %s (%s joint)" % [case[0], case[1], "hinge" if build_hinge else "ball"])
	# Controller-level: an invalid configuration refuses the build and leaves nothing registered.
	var config = RiderActuatorConfig.new()
	config.regions["knee"]["kp"] = -3.0
	var rig2: Dictionary = _rig(config)
	check(rig2.rider == null, "a rider with a negative knee kp is refused")
	check(_providers_of_type(rig2.world).is_empty(), "no rider controller stays registered")
	check(rig2.world.bodies.size() == rig2.bodies_before, "and no rider body is left in the world (%d bodies, as before the build)" % rig2.bodies_before)


func _providers_of_type(world: SimWorld) -> Array:
	var found: Array = []
	for provider in world.force_providers:
		if provider is RiderController:
			found.append(provider)
	return found


func test_a3_runtime_modification_to_an_invalid_configuration_fails_safely() -> void:
	for build_hinge in [false, true]:
		for case in INVALID_CASES:
			var rig: Dictionary = _hinge_rig() if build_hinge else _ball_rig()
			var actuator = rig.actuator
			if build_hinge:
				actuator.set_target_angle(0.3)
			else:
				actuator.set_target_orientation(Quaternion(Vector3.RIGHT, 0.3))
			var label: String = "%s = %s (%s)" % [case[0], case[1], "hinge" if build_hinge else "ball"]
			check(actuator.apply(DT) and actuator.torque_magnitude != 0.0, "control: the valid actuator applies a torque (%s)" % label)
			rig.parent.clear_accumulators()
			rig.child.clear_accumulators()
			var faults_before: int = actuator.fault_count
			actuator.set(case[0], case[1])
			check(not actuator.is_config_valid(), "the edited configuration is invalid (%s)" % label)
			check(not actuator.apply(DT), "apply() returns false for %s" % label)
			# Exact zero: a negative kp / kd or a non-positive max_torque must not turn into a (possibly destabilising or NaN) torque.
			check(rig.child.torque_accumulator == Vector3.ZERO and rig.parent.torque_accumulator == Vector3.ZERO, "no torque reaches either body (%s)" % label)
			check(actuator.torque == Vector3.ZERO and actuator.torque_magnitude == 0.0 and not actuator.saturated, "the reported output is zero (%s)" % label)
			check(actuator.fault_count == faults_before + 1, "the step counts as a fault (%s)" % label)
			check(not actuator.validate().is_empty(), "validate() reports it (%s)" % label)


func test_a3b_a_recovered_configuration_resumes() -> void:
	var rig: Dictionary = _ball_rig()
	var actuator = rig.actuator
	actuator.set_target_orientation(Quaternion(Vector3.RIGHT, 0.3))
	actuator.kd = -2.0
	check(not actuator.apply(DT), "invalid: nothing applied")
	actuator.kd = 1.0
	check(actuator.apply(DT) and actuator.torque_magnitude > 0.0, "valid again: the torque is applied")


func test_a4_controller_validate_names_the_invalid_actuator_and_the_world_refuses() -> void:
	var rig: Dictionary = _rig()
	var controller = rig.controller
	var world: SimWorld = rig.world
	check(controller.validate().is_empty(), "the freshly built controller is valid")
	# A finite, negative gain: the former controller check (finite only) accepted it.
	controller.actuators["elbow_r"].kp = -50.0
	var errors: PackedStringArray = controller.validate()
	check(errors.size() == 1 and "elbow_r" in errors[0] and "kp" in errors[0], "exactly the invalid actuator and rule are reported: %s" % [errors])
	var before: Vector3 = rig.rider.bodies["torso"].position
	var steps_before: int = world.step_count
	check(not world.step(), "SimWorld refuses to step with one invalid actuator")
	check(world.step_count == steps_before and rig.rider.bodies["torso"].position == before, "the refused step changes nothing")
	controller.actuators["elbow_r"].kp = 150.0
	controller.actuators["knee_l"].max_torque = 0.0
	errors = controller.validate()
	check(errors.size() == 1 and "knee_l" in errors[0] and "max_torque" in errors[0], "a zero max_torque is reported by joint: %s" % [errors])
	controller.actuators["knee_l"].max_torque = 100.0
	check(controller.validate().is_empty() and world.step(), "valid again: the world steps")


func test_a5_an_invalid_actuator_does_not_affect_the_others() -> void:
	var results: Array = []
	for invalid in [false, true]:
		var rig: Dictionary = _rig()
		var controller = rig.controller
		if invalid:
			controller.actuators["elbow_r"].kp = -50.0
		# Command several joints so every actuator that may apply has an error to act on (no world step: the state is identical in both runs).
		controller.pose.transition_to_pose({"elbow_r": 0.4, "elbow_l": 0.4, "shoulder_l": Quaternion(Vector3.RIGHT, 0.3), "hip_r": Quaternion(Vector3.FORWARD, 0.2)}, 0.3)
		for i in 10:
			controller.apply_forces(DT, rig.world.config)
		var torques: Dictionary = {}
		for joint_name in controller.actuators:
			var a = controller.actuators[joint_name]
			torques[joint_name] = a.torque
		var finite: bool = true
		for body in rig.rider.bodies.values():
			finite = finite and body.torque_accumulator.is_finite()
		results.append({"torques": torques, "finite": finite, "faults": controller.actuators["elbow_r"].fault_count, "elbow_tq": controller.actuators["elbow_r"].torque_magnitude,
			"ratio": controller.max_torque_ratio, "bodies": rig.rider.bodies})
	check(results[0].faults == 0 and results[0].elbow_tq != 0.0, "control: the elbow applies a torque")
	check(results[1].faults == 10 and results[1].elbow_tq == 0.0, "the invalid elbow applies nothing and counts 10 faults")
	for joint_name in results[0].torques:
		if joint_name != "elbow_r":
			check(results[1].torques[joint_name] == results[0].torques[joint_name], "actuator '%s' is unaffected (identical torque)" % joint_name)
	check(results[1].finite and is_finite(results[1].ratio), "nothing non-finite reaches the bodies or the aggregates")
	check(results[0].torques["elbow_l"] != Vector3.ZERO or results[0].elbow_tq != 0.0, "the control run really produced torques on other joints")


func test_a6_pose_controller_guards_invalid_speed_and_time() -> void:
	# The pose controller must never get a zero / non-finite speed cap: it would divide by it. The config validates these (value_ok); this guards a config
	# handed in unchecked.
	var config = RiderActuatorConfig.new()
	config.regions["elbow"]["max_target_speed"] = 0.0
	config.regions["elbow"]["interpolation_time"] = NAN
	check(not config.validate().is_empty(), "the config reports both values")
	var stub = _stub("elbow_r", true)
	var pose = RiderPoseController.new([stub], config)
	check(pose.transition_joint("elbow_r", 0.5), "a transition is accepted")
	for i in 600:
		pose.advance(DT)
	check(is_finite(stub.target_angle) and absf(stub.target_angle - 0.5) < 1.0e-9, "it completes with the default speed / time (finite duration)")


# =====================================================================================================================================
# B. Discrete transitions vs continuous targets
# =====================================================================================================================================

func test_b1_a_discrete_transition_completes_with_the_minimum_jerk_profile() -> void:
	var rig: Dictionary = _pose()
	var pose = rig.pose
	var stub = rig.stubs["elbow_r"]
	var goal: float = 0.6
	var duration: float = 0.5
	check(pose.transition_to_pose({"elbow_r": goal}, duration) == 1 and pose.control_mode("elbow_r") == RiderPoseController.Mode.TRANSITION, "accepted, mode TRANSITION")
	var peak: float = 0.0
	var previous: float = 0.0
	var monotone: bool = true
	for i in 60:  # 0.5 s
		pose.advance(DT)
		peak = maxf(peak, stub.target_velocity)
		monotone = monotone and stub.target_angle >= previous - 1.0e-12
		# Closed form at the elapsed time t = (i + 1) dt: s(u) = 10u^3 - 15u^4 + 6u^5.
		var u: float = minf((i + 1) * DT / duration, 1.0)
		if i % 15 == 0:
			check_near(stub.target_angle, goal * u * u * u * (10.0 - 15.0 * u + 6.0 * u * u), 1.0e-9, "closed-form profile at step %d" % i)
		previous = stub.target_angle
	check(monotone, "monotone")
	check(stub.target_angle == goal and pose.control_mode("elbow_r") == RiderPoseController.Mode.HOLD and not pose.is_transitioning(), "ends exactly on the goal in mode HOLD")
	check_near(peak, 1.875 * goal / duration, 0.02 * 1.875 * goal / duration, "peak target speed = 1.875 delta / T (2 %: the grid samples the peak)")
	check(stub.target_velocity == 0.0, "the target velocity is zero at the end")


func test_b2_resubmitting_the_goal_every_step_does_not_restart_the_transition() -> void:
	var goal_q: Quaternion = Quaternion(Vector3(1.0, 0.5, 0.0).normalized(), 0.8)
	var reference: Dictionary = _pose()
	var resubmitted: Dictionary = _pose()
	reference.pose.transition_to_pose({"elbow_r": 0.5, "shoulder_r": goal_q}, 0.6)
	resubmitted.pose.transition_to_pose({"elbow_r": 0.5, "shoulder_r": goal_q}, 0.6)
	var identical: bool = true
	for i in 90:
		reference.pose.advance(DT)
		# A per-step caller of the DISCRETE operation (the old failure mode: every call reset the elapsed time).
		resubmitted.pose.transition_to_pose({"elbow_r": 0.5, "shoulder_r": goal_q}, 0.6)
		resubmitted.pose.advance(DT)
		identical = identical and resubmitted.stubs["elbow_r"].target_angle == reference.stubs["elbow_r"].target_angle \
			and resubmitted.stubs["shoulder_r"].target_orientation == reference.stubs["shoulder_r"].target_orientation \
			and resubmitted.stubs["elbow_r"].target_velocity == reference.stubs["elbow_r"].target_velocity
	check(identical, "the resubmitted transition is bit-identical to the undisturbed one for 90 steps")
	check(not resubmitted.pose.is_transitioning() and resubmitted.stubs["elbow_r"].target_angle == 0.5, "it completed on time")


func test_b3_continuous_updates_do_not_restart_or_interrupt_a_discrete_transition() -> void:
	var reference: Dictionary = _pose()
	var mixed: Dictionary = _pose()
	reference.pose.transition_joint("elbow_r", 0.6, 0.5)
	mixed.pose.transition_joint("elbow_r", 0.6, 0.5)
	var identical: bool = true
	var refused: int = 0
	for i in 60:
		reference.pose.advance(DT)
		# Per-step continuous updates: aimed at the joint in transition (refused) and at an unrelated joint (accepted).
		if not mixed.pose.set_continuous_target("elbow_r", 0.05 * i):
			refused += 1
		var accepted: bool = mixed.pose.set_continuous_target("lumbar", Quaternion(Vector3.RIGHT, 0.002 * i))
		if i % 20 == 0:
			check(accepted, "the unrelated joint accepts the update (step %d)" % i)
		mixed.pose.advance(DT)
		identical = identical and mixed.stubs["elbow_r"].target_angle == reference.stubs["elbow_r"].target_angle and mixed.stubs["elbow_r"].target_velocity == reference.stubs["elbow_r"].target_velocity
	check(refused == 60, "every continuous update of the joint in transition is refused (get false)")
	check(identical, "the transition is bit-identical to the undisturbed one")
	check(mixed.pose.control_mode("elbow_r") == RiderPoseController.Mode.HOLD and mixed.stubs["elbow_r"].target_angle == 0.6, "it completed on the goal")
	check(mixed.pose.control_mode("lumbar") == RiderPoseController.Mode.CONTINUOUS, "the other joint is CONTINUOUS")


func test_b4_a_continuously_changing_target_is_tracked_without_lag() -> void:
	# Hinge: sinusoid, amplitude 0.2 rad at 0.5 Hz (peak speed 0.63 rad/s, below the 3 rad/s cap): the target equals the command at every step, and
	# its velocity is the finite difference of the successive targets when none is given.
	var rig: Dictionary = _pose()
	var stub = rig.stubs["elbow_r"]
	var previous: float = stub.target_angle
	var worst_position: float = 0.0
	var worst_velocity: float = 0.0
	for i in 240:
		var t: float = i * DT
		var command: float = 0.2 * sin(TAU * 0.5 * t)
		var accepted: bool = rig.pose.set_continuous_target("elbow_r", command)
		if i == 0:
			check(accepted, "accepted")
		rig.pose.advance(DT)
		worst_position = maxf(worst_position, absf(stub.target_angle - command))
		worst_velocity = maxf(worst_velocity, absf(stub.target_velocity - (command - previous) / DT))
		previous = command
	check(worst_position < 1.0e-12, "the target equals the command (worst %s rad)" % worst_position)
	check(worst_velocity < 1.0e-9, "the estimated velocity is the finite difference of the targets (worst %s)" % worst_velocity)
	# Ball: rotation about X, the target follows within float32 round-off of the quaternion.
	var ball = rig.stubs["shoulder_r"]
	var worst_angle: float = 0.0
	for i in 240:
		var command_q: Quaternion = Quaternion(Vector3.RIGHT, 0.3 * sin(TAU * 0.5 * i * DT))
		rig.pose.set_continuous_target("shoulder_r", command_q)
		rig.pose.advance(DT)
		worst_angle = maxf(worst_angle, _rotation_angle(ball.target_orientation, command_q))
	check(worst_angle < 1.0e-6, "the orientation target follows (worst %s rad, float32 quaternion)" % worst_angle)
	check(rig.pose.control_mode("elbow_r") == RiderPoseController.Mode.CONTINUOUS and not rig.pose.is_transitioning(), "mode CONTINUOUS, no transition running")


func test_b5_target_velocity_is_propagated() -> void:
	var rig: Dictionary = _pose()
	var hinge = rig.stubs["elbow_r"]
	var ball = rig.stubs["shoulder_r"]
	# Explicit velocities pass through untouched while the target is reached within one step's slew allowance (cap * dt: 0.025 rad elbow, 0.0208 rad
	# shoulder), hinge: float; ball: Vector3 in the parent frame. (A farther command slews at the cap instead, see test_b6.)
	rig.pose.set_continuous_target("elbow_r", 0.01, 0.7)
	rig.pose.set_continuous_target("shoulder_r", Quaternion(Vector3.UP, 0.01), Vector3(0.0, 0.4, 0.0))
	rig.pose.advance(DT)
	check(hinge.target_velocity == 0.7 and hinge.target_angle == 0.01, "hinge: the explicit velocity reaches the actuator")
	check(ball.target_angular_velocity == Vector3(0.0, 0.4, 0.0), "ball: the explicit angular velocity reaches the actuator")
	# Estimated when omitted: a constant ramp of 0.5 rad/s gives exactly 0.5 rad/s.
	for i in 30:
		rig.pose.set_continuous_target("elbow_r", 0.1 + 0.5 * (i + 1) * DT)
		rig.pose.advance(DT)
	check_near(hinge.target_velocity, 0.5, 1.0e-9, "estimated hinge velocity of a ramp")
	for i in 30:
		rig.pose.set_continuous_target("shoulder_r", Quaternion(Vector3.UP, 0.05 + 0.4 * (i + 1) * DT))
		rig.pose.advance(DT)
	check_vec3_near(ball.target_angular_velocity, Vector3(0.0, 0.4, 0.0), 2.0e-4, "estimated angular velocity of a constant rotation (float32 quaternion)")
	# A velocity of the wrong type or non-finite is refused with nothing changed.
	check(not rig.pose.set_continuous_target("elbow_r", 0.2, Vector3.ZERO) and not rig.pose.set_continuous_target("shoulder_r", Quaternion.IDENTITY, 0.5) \
		and not rig.pose.set_continuous_target("elbow_r", 0.2, NAN) and not rig.pose.set_continuous_target("shoulder_r", Quaternion.IDENTITY, Vector3(INF, 0.0, 0.0)), "wrong-type and non-finite velocities are refused")
	# A transition drives the same fields: its velocity is the finite difference of its targets (existing behaviour, through the contract).
	var transition: Dictionary = _pose()
	transition.pose.transition_joint("elbow_r", 0.5, 0.6)
	var last: float = 0.0
	var worst: float = 0.0
	for i in 72:
		transition.pose.advance(DT)
		if i > 0 and i < 71:
			worst = maxf(worst, absf(transition.stubs["elbow_r"].target_velocity - (transition.stubs["elbow_r"].target_angle - last) / DT))
		last = transition.stubs["elbow_r"].target_angle
	# The profile velocity is evaluated at the END of the step, the finite difference is the mean over the step: they differ by at most dt/2 times the
	# peak acceleration 10/sqrt(3) delta / T^2 = 5.7735 * 0.5 / 0.6^2 = 8.02 rad/s^2, i.e. 0.0334 rad/s.
	check(worst < 0.0334 * 1.02, "transition velocity matches the finite difference to dt/2 * peak acceleration (worst %s rad/s, bound 0.0334)" % worst)


func test_b6_a_distant_continuous_command_slews_at_the_speed_cap_without_a_jump() -> void:
	var rig: Dictionary = _pose()
	var hinge = rig.stubs["elbow_r"]
	var ball = rig.stubs["lumbar"]
	var hinge_cap: float = 3.0  # default elbow max_target_speed
	var spine_cap: float = 1.5
	var previous: float = 0.0
	var previous_q: Quaternion = Quaternion.IDENTITY
	var worst_jump: float = 0.0
	var worst_rotation: float = 0.0
	var arrived: int = -1
	for i in 120:
		rig.pose.set_continuous_target("elbow_r", 1.0)  # 1 rad away: 3 rad/s * dt = 0.025 rad per step
		rig.pose.set_continuous_target("lumbar", Quaternion(Vector3.RIGHT, 0.4))
		rig.pose.advance(DT)
		worst_jump = maxf(worst_jump, absf(hinge.target_angle - previous))
		worst_rotation = maxf(worst_rotation, _rotation_angle(previous_q, ball.target_orientation))
		if arrived < 0 and hinge.target_angle == 1.0:
			arrived = i
		if i == 5:
			check_near(hinge.target_velocity, hinge_cap, 1.0e-9, "while slewing the target velocity is the cap")
			check_near(ball.target_angular_velocity.length(), spine_cap, 1.0e-6, "ball: the slew angular velocity is the cap")
		previous = hinge.target_angle
		previous_q = ball.target_orientation
	check(worst_jump <= hinge_cap * DT + 1.0e-12, "no step moves the hinge target by more than cap * dt (worst %s, bound %s)" % [worst_jump, hinge_cap * DT])
	check(worst_rotation <= spine_cap * DT + 1.0e-6, "no step rotates the ball target by more than cap * dt (worst %s)" % worst_rotation)
	check(arrived >= 0 and absf(arrived - (1.0 / (hinge_cap * DT))) < 2.0, "the hinge target arrives after about 1 / (cap dt) = %.1f steps (took %d)" % [1.0 / (hinge_cap * DT), arrived])
	check(hinge.target_angle == 1.0 and _rotation_angle(ball.target_orientation, Quaternion(Vector3.RIGHT, 0.4)) < 1.0e-6, "both reach the command")


func test_b7_retargeting_a_transition_is_smooth_for_both_coordinate_types() -> void:
	var rig: Dictionary = _pose()
	var hinge = rig.stubs["elbow_r"]
	var ball = rig.stubs["shoulder_r"]
	var cap_hinge: float = 3.0
	var cap_ball: float = 2.5
	rig.pose.transition_joint("elbow_r", 0.8, 0.5)
	rig.pose.transition_joint("shoulder_r", Quaternion(Vector3.RIGHT, 1.0), 0.5)
	var previous: float = 0.0
	var previous_q: Quaternion = Quaternion.IDENTITY
	var worst: float = 0.0
	var worst_q: float = 0.0
	for i in 150:
		if i == 20:
			rig.pose.transition_joint("elbow_r", -0.3, 0.5)  # reverse in the middle of the move
			rig.pose.transition_joint("shoulder_r", Quaternion(Vector3(0.0, 1.0, 1.0).normalized(), 0.9), 0.5)
		if i == 45:
			rig.pose.transition_joint("elbow_r", 0.4, 0.4)
		rig.pose.advance(DT)
		worst = maxf(worst, absf(hinge.target_angle - previous))
		worst_q = maxf(worst_q, _rotation_angle(previous_q, ball.target_orientation))
		previous = hinge.target_angle
		previous_q = ball.target_orientation
	check(worst <= cap_hinge * DT + 1.0e-9, "the hinge target never moves faster than its cap, also across the retargets (worst step %s, bound %s)" % [worst, cap_hinge * DT])
	check(worst_q <= cap_ball * DT + 1.0e-6, "the ball target never rotates faster than its cap (worst step %s)" % worst_q)
	check(hinge.target_angle == 0.4 and not rig.pose.is_transitioning("elbow_r"), "the last retarget completes exactly")
	check(_rotation_angle(ball.target_orientation, Quaternion(Vector3(0.0, 1.0, 1.0).normalized(), 0.9)) < 1.0e-6, "the ball retarget completes")


func test_b8_quaternion_interpolation_stays_continuous() -> void:
	# The double cover: the command alternates between q and -q (the same rotation); the target must not move.
	var rig: Dictionary = _pose()
	var ball = rig.stubs["shoulder_r"]
	var q: Quaternion = Quaternion(Vector3(1.0, 1.0, 0.0).normalized(), 0.6)
	rig.pose.set_continuous_target("shoulder_r", q)
	for i in 40:  # slew to it first (0.6 rad at 2.5 rad/s = 29 steps)
		rig.pose.advance(DT)
	check(_rotation_angle(ball.target_orientation, q) < 1.0e-6, "the target has arrived")
	var worst: float = 0.0
	for i in 20:
		rig.pose.set_continuous_target("shoulder_r", -q if i % 2 == 0 else q)
		var before: Quaternion = ball.target_orientation
		rig.pose.advance(DT)
		worst = maxf(worst, _rotation_angle(before, ball.target_orientation))
	check(worst < 1.0e-6, "q and -q commands give the same rotation (worst change %s rad)" % worst)
	# A transition through a sign-flipped goal takes the short way (existing behaviour kept) and has no jump.
	var transition: Dictionary = _pose()
	transition.pose.transition_joint("shoulder_r", Quaternion(Vector3.RIGHT, 0.3), 0.3)
	for i in 60:
		transition.pose.advance(DT)
	var before2: Quaternion = transition.stubs["shoulder_r"].target_orientation
	transition.pose.transition_joint("shoulder_r", -Quaternion(Vector3.RIGHT, 1.0), 0.5)
	var worst2: float = 0.0
	for i in 80:
		transition.pose.advance(DT)
		worst2 = maxf(worst2, _rotation_angle(before2, transition.stubs["shoulder_r"].target_orientation))
		before2 = transition.stubs["shoulder_r"].target_orientation
	check(worst2 <= 2.5 * DT + 1.0e-6, "no step of the sign-flipped transition exceeds the speed cap (worst %s)" % worst2)
	check(_rotation_angle(transition.stubs["shoulder_r"].target_orientation, Quaternion(Vector3.RIGHT, 1.0)) < 1.0e-6, "and it ends on the goal")


func test_b9_switching_between_transition_and_continuous_mode_is_as_documented() -> void:
	var rig: Dictionary = _pose()
	var pose = rig.pose
	var stub = rig.stubs["elbow_r"]
	var Mode = RiderPoseController.Mode
	check(pose.control_mode("elbow_r") == Mode.HOLD and pose.control_mode("no_such_joint") == -1, "initial mode HOLD; unknown joint -1")
	# HOLD -> CONTINUOUS.
	check(pose.set_continuous_target("elbow_r", 0.1) and pose.control_mode("elbow_r") == Mode.CONTINUOUS and pose.is_continuous("elbow_r"), "HOLD -> CONTINUOUS")
	pose.advance(DT)
	# CONTINUOUS -> TRANSITION: the discrete command takes control and starts from the CURRENT target (no jump).
	var before: float = stub.target_angle
	check(pose.transition_joint("elbow_r", 0.7, 0.5) and pose.control_mode("elbow_r") == Mode.TRANSITION, "CONTINUOUS -> TRANSITION by an explicit discrete command")
	check(stub.target_angle == before, "no change at the switch itself")
	pose.advance(DT)
	check(absf(stub.target_angle - before) < 3.0 * DT, "the move starts from the current target (no jump): moved %s" % absf(stub.target_angle - before))
	# TRANSITION: a continuous update is refused; take_control cancels at the current target.
	for i in 10:
		pose.advance(DT)
	var mid: float = stub.target_angle
	check(not pose.set_continuous_target("elbow_r", 0.0) and pose.control_mode("elbow_r") == Mode.TRANSITION, "TRANSITION refuses a continuous update")
	check(pose.is_transitioning("elbow_r") and stub.target_angle == mid, "and is untouched")
	check(pose.set_continuous_target("elbow_r", 0.0, null, true) and pose.control_mode("elbow_r") == Mode.CONTINUOUS and not pose.is_transitioning("elbow_r"), "take_control cancels the transition")
	check(stub.target_angle == mid, "at the current target (nothing jumped yet)")
	var cap_step: float = 3.0 * DT
	pose.advance(DT)
	check(absf(stub.target_angle - mid) <= cap_step + 1.0e-12, "then slews from there, not from the old goal (step %s)" % absf(stub.target_angle - mid))
	# CONTINUOUS -> HOLD.
	check(pose.release_continuous("elbow_r") and pose.control_mode("elbow_r") == Mode.HOLD and not pose.release_continuous("elbow_r"), "release_continuous -> HOLD (once)")
	var held: float = stub.target_angle
	for i in 5:
		pose.advance(DT)
	check(stub.target_angle == held and stub.target_velocity == 0.0, "HOLD keeps the target with zero velocity")
	# snap_posture -> HOLD for every named joint.
	pose.set_continuous_target("elbow_r", 0.3)
	pose.snap_posture({"elbow_r": 0.0})
	check(pose.control_mode("elbow_r") == Mode.HOLD and stub.target_angle == 0.0, "snap_posture puts the joint in HOLD at the value")
	# The two operations accept only valid input.
	check(not pose.set_continuous_target("no_such_joint", 0.1) and not pose.set_continuous_target("elbow_r", Quaternion.IDENTITY) and not pose.set_continuous_target("shoulder_r", 0.3) \
		and not pose.set_continuous_target("elbow_r", NAN) and not pose.set_continuous_target("shoulder_r", Quaternion(NAN, 0.0, 0.0, 1.0)), "unknown joints, wrong types and non-finite values are refused")
	check(pose.set_continuous_targets({"elbow_r": 0.2, "shoulder_r": Quaternion(Vector3.UP, 0.1), "nope": 1.0}, {"elbow_r": 0.1}) == 2, "set_continuous_targets counts the accepted joints")
	# The former names still work.
	check(pose.set_joint_target("lumbar", Quaternion(Vector3.RIGHT, 0.2), 0.3) and pose.set_posture({"lumbar": Quaternion(Vector3.RIGHT, 0.25)}, 0.3) == 1, "set_joint_target / set_posture still start transitions")


func test_b10_continuous_targets_are_limited_by_the_actuator_and_drive_a_real_rider() -> void:
	var rig: Dictionary = _rig()
	var controller = rig.controller
	var elbow = controller.actuators["elbow_r"]
	var upper: float = elbow.limit_target_angle(100.0)
	controller.pose.set_continuous_target("elbow_r", 100.0)
	controller.pose.advance(DT)
	check(elbow.target_limited and elbow.target_angle <= upper + 1.0e-9, "a continuous command beyond the hinge range is limited (%s <= %s)" % [elbow.target_angle, upper])
	# A real run: a slowly varying continuous elbow target is followed by the joint while the rest of the rider holds the neutral pose.
	var world: SimWorld = rig.world
	var worst: float = 0.0
	for i in 120:
		controller.pose.set_continuous_target("elbow_l", 0.15 * sin(TAU * 0.5 * i * DT) + 0.0)
		world.step()
		var a = controller.actuators["elbow_l"]
		a.measure()
		worst = maxf(worst, absf(a.actual_angle - a.target_angle))
	check(world.last_error == "" and worst < 0.4, "the elbow follows the continuously changing target through the real controller (worst error %s rad, bound 0.4; was 0.3 before the rider moved onto the saddle: the arms are more extended in the racing tuck)" % worst)
	check(controller.enabled_actuator_count() == 14 and rig.rider.hands_gripped() == 2, "the rest of the rider is intact")


# =====================================================================================================================================
# C. Actuator contract
# =====================================================================================================================================

func test_c1_the_joint_actuator_satisfies_the_contract_and_all_14_exist() -> void:
	var rig: Dictionary = _rig()
	var controller = rig.controller
	check(controller.actuator_count() == 14, "14 actuators")
	var hinges: int = 0
	var balls: int = 0
	for joint_name in controller.actuators:
		var a = controller.actuators[joint_name]
		check(a is RiderActuator, "'%s' is a RiderActuator" % joint_name)
		for method in ["coordinate_type", "is_hinge", "set_target_angle", "set_target_orientation", "limit_target_angle", "limit_target_orientation", "measure", "apply",
				"clear_output", "output_limit", "is_config_valid", "validate", "diagnostic"]:
			check(a.has_method(method), "'%s' implements %s" % [joint_name, method])
		check(a.joint_name == joint_name and a.output_limit() > 0.0, "'%s' identity and a positive output limit" % joint_name)
		if a.coordinate_type() == RiderActuator.Coordinate.HINGE:
			hinges += 1
			check(a.is_hinge() and a.kind == RiderJointActuator.Kind.HINGE and (joint_name.begins_with("elbow") or joint_name.begins_with("knee")), "'%s' is a hinge" % joint_name)
		else:
			balls += 1
			check(not a.is_hinge() and a.kind == RiderJointActuator.Kind.BALL, "'%s' is a ball" % joint_name)
	check(hinges == 4 and balls == 10, "4 hinge + 10 ball actuators (got %d + %d)" % [hinges, balls])
	check(RiderJointActuator.Kind.HINGE == RiderActuator.Coordinate.HINGE and RiderJointActuator.Kind.BALL == RiderActuator.Coordinate.BALL, "the legacy Kind values equal the contract's Coordinate values")
	var d: Dictionary = controller.actuators["elbow_l"].diagnostic()
	for key in ["joint", "kind", "enabled", "target", "actual", "error", "velocity_error", "torque", "max_torque", "saturated", "target_limited", "faults", "gain_limited", "effective_kp", "effective_kd", "config_valid"]:
		check(d.has(key), "diagnostic() has '%s'" % key)
	check(d["kind"] == "hinge" and d["config_valid"], "diagnostic content")


func test_c2_the_pose_controller_works_through_the_contract_only() -> void:
	var source: String = (load("res://Simulation/Rider/rider_pose_controller.gd") as GDScript).source_code
	check(not source.contains("rider_joint_actuator.gd") and not source.contains("RiderJointActuator."), "the pose controller does not reference the concrete joint actuator class")
	check(not source.contains(".kind"), "and does not read the implementation's `kind`")
	# It drives implementations that are not joint actuators at all (no joint, no bodies, no torque): hinge and ball stubs.
	var rig: Dictionary = _pose()
	check(rig.pose.joint_count() == 3 and rig.pose.has_joint("lumbar"), "three stub joints registered")
	check(rig.pose.transition_to_pose({"elbow_r": 0.4, "shoulder_r": Quaternion(Vector3.RIGHT, 0.4)}, 0.3) == 2, "transitions are accepted")
	for i in 60:
		rig.pose.advance(DT)
	check(rig.stubs["elbow_r"].target_angle == 0.4 and _rotation_angle(rig.stubs["shoulder_r"].target_orientation, Quaternion(Vector3.RIGHT, 0.4)) < 1.0e-6, "the stubs received the final targets")
	check(rig.stubs["elbow_r"].writes == 61 and rig.stubs["lumbar"].writes > 60, "every advance() wrote through set_target_* (elbow: 1 snap + 60 steps)")
	# The default contract object is safe: it applies nothing and reports itself invalid.
	var bare = RiderActuator.new()
	check(not bare.apply(DT) and not bare.is_config_valid() and not bare.validate().is_empty() and bare.output_limit() == 0.0, "an actuator that implements nothing does nothing and reports invalid")
	# The controller aggregates through output_limit(): an actuator list holding such an object never divides by zero.
	check(is_finite(bare.diagnostic()["max_torque"]), "its diagnostic is finite")


func test_c3_hinge_and_ball_behaviour_through_the_contract_is_unchanged() -> void:
	# Same numbers as the pre-refactor actuator tests: hinge PD value kp e + kd w_e and the ball torque, both equal and opposite.
	var hinge: Dictionary = _hinge_rig()
	var ha = hinge.actuator
	ha.set_target_angle(0.2, 0.0)
	check(ha.apply(DT), "hinge applies")
	check_near(ha.torque_magnitude, ha.effective_kp * 0.2, 1.0e-9, "hinge torque = effective kp * error at rest")
	check_vec3_near(hinge.child.torque_accumulator + hinge.parent.torque_accumulator, Vector3.ZERO, 1.0e-12, "equal and opposite")
	var ball: Dictionary = _ball_rig()
	var ba = ball.actuator
	ba.set_target_orientation(Quaternion(Vector3.RIGHT, 0.3))
	check(ba.apply(DT), "ball applies")
	check_near(ba.torque.length(), ba.effective_kp * 0.3, 1.0e-4, "ball torque = effective kp * rotation angle at rest (float32)")
	check_vec3_near(ball.child.torque_accumulator + ball.parent.torque_accumulator, Vector3.ZERO, 1.0e-12, "equal and opposite")
	check(RiderJointActuator.rotation_vector(Quaternion(Vector3.UP, 0.5)).is_equal_approx(Vector3.UP * 0.5), "the legacy RiderJointActuator.rotation_vector delegates to the shared math")


# =====================================================================================================================================
# D. Wrist / grip diagnosis (M3 Stage 2.1, Fix D)
# =====================================================================================================================================

func _neutral_run(wrist_actuator_off: bool) -> Dictionary:
	var config = RiderActuatorConfig.new()
	if wrist_actuator_off:
		config.overrides["wrist_r"] = {"kp": 0.0, "kd": 0.0}
		config.overrides["wrist_l"] = {"kp": 0.0, "kd": 0.0}
	var rig: Dictionary = _rig(config)
	var controller = rig.controller
	var rider = rig.rider
	var saturated: int = 0
	var torque_peak: float = 0.0
	var grip_peak: float = 0.0
	var anchor_peak: float = 0.0
	var late_wrist: float = 0.0
	var ratio_min: float = INF
	var ratio_max: float = 0.0
	for i in 288:  # 2.4 s
		rig.world.step()
		for side in ["r", "l"]:
			var wrist = controller.actuators["wrist_" + side]
			wrist.measure()
			saturated += 1 if wrist.saturated else 0
			torque_peak = maxf(torque_peak, absf(wrist.torque_magnitude))
		grip_peak = maxf(grip_peak, maxf(rider.grips["right"].last_force, rider.grips["left"].last_force))
		anchor_peak = maxf(anchor_peak, rider.max_anchor_error())
		if i >= 144:
			var elbow = controller.actuators["elbow_r"]
			elbow.measure()
			late_wrist = maxf(late_wrist, controller.actuators["wrist_r"].error_magnitude)
			if elbow.error_magnitude > 0.05:
				var ratio: float = rider.joints["wrist_r"].swing_angle() / elbow.error_magnitude
				ratio_min = minf(ratio_min, ratio)
				ratio_max = maxf(ratio_max, ratio)
	var main_worst: float = 0.0
	for joint_name in controller.actuators:
		if not joint_name.begins_with("wrist"):
			controller.actuators[joint_name].measure()
			main_worst = maxf(main_worst, controller.actuators[joint_name].error_magnitude)
	return {"rig": rig, "saturated": saturated, "torque_peak": torque_peak, "grip_peak": grip_peak, "anchor_peak": anchor_peak, "late_wrist": late_wrist,
		"ratio_min": ratio_min, "ratio_max": ratio_max, "main_worst": main_worst}


func test_d_the_wrist_error_is_set_by_the_grip_geometry_not_by_actuator_strength() -> void:
	# Diagnosis (full text in PROJECT_STATE.md): the hand is a rigid body pinned to the bar by a ball joint AT ITS COM (no grip torque) and to the forearm
	# by the wrist ball joint 5 cm away. With the grip point fixed the hand can only pivot about it, so the wrist angle is slaved to where the forearm's
	# wrist end is: a posture error of the arm is amplified by about (forearm length / wrist-to-grip distance) = 0.26 / 0.05 = 5.2.
	var on: Dictionary = _neutral_run(false)
	var off: Dictionary = _neutral_run(true)
	var rider = on.rig.rider
	var wrist = on.rig.controller.actuators["wrist_r"]
	# Geometry facts the explanation rests on.
	var lever: float = rider.joints["wrist_r"].local_anchor_b.length()
	check_near(lever, RiderSpec.HAND_LENGTH * 0.5, 1.0e-6, "the wrist anchor is 5 cm from the hand COM")
	check(rider.grips["right"].local_anchor_b.length() < 1.0e-6, "the grip anchor is the hand COM: the grip cannot apply a moment to the hand")
	var expected_ratio: float = float(RiderSpec.SEGMENTS["forearm"].size.y) / lever
	check_near(expected_ratio, 5.2, 1.0e-4, "forearm length / lever = 5.2 (float32 body sizes)")
	# The neutral posture is held (the Stage 2 criteria) and the wrist actuator is not saturated, not released, not overloading the grip.
	check(on.saturated == 0, "default: no wrist saturation (0 of 576 actuator-steps)")
	check(on.torque_peak < 0.9 * wrist.max_torque, "default: the wrist torque peak %.2f N m stays below 90 %% of the %.1f N m limit (measured 6.2)" % [on.torque_peak, wrist.max_torque])
	check(rider.hands_gripped() == 2 and on.grip_peak < 450.0, "default: both grips hold and the peak grip force %.0f N stays below half of the 900 N cap (measured 234)" % on.grip_peak)
	check(on.anchor_peak < 0.01, "default: joint anchors stay within 1 cm (measured 1.8 mm; %.4f m)" % on.anchor_peak)
	check(on.main_worst < 0.25, "default: every non-wrist joint stays within 0.25 rad (measured 0.14; %.3f)" % on.main_worst)
	check(on.late_wrist < 0.75, "default: the wrist error after 1.2 s is below 0.75 rad (measured 0.68 in the saddle posture, 0.44 in the former tank posture; %.3f)" % on.late_wrist)
	# The inertia clamp, not the configured gains, sets the wrist stiffness: the hand has ~4e-4 kg m^2.
	check(wrist.gain_limited and wrist.effective_kp < wrist.kp and wrist.effective_kd < 0.2 * wrist.kd, "default: the clamp cuts the wrist gains (kp %.1f -> %.2f, kd %.2f -> %.3f)" % [wrist.kp, wrist.effective_kp, wrist.kd, wrist.effective_kd])
	# Slaving: swing / elbow error is the geometric amplification; without the wrist actuator it approaches the full lever ratio and the wrist sits on its cone limit.
	check(on.ratio_min > 0.9 and on.ratio_max < 4.0, "default: wrist swing / elbow error in [0.9, 4.0] (measured 1.0 to 2.4 in the saddle posture; %.2f to %.2f)" % [on.ratio_min, on.ratio_max])
	check(off.ratio_min > 2.0 and off.ratio_max < 7.5, "wrist actuator off: wrist swing / elbow error in [2.0, 7.5], up to the lever ratio 5.2 (measured 4.7 to 6.2 in the former posture, 2.5 to 6.5 in the saddle posture; %.2f to %.2f)" % [off.ratio_min, off.ratio_max])
	check(off.torque_peak == 0.0 and off.late_wrist > 0.7, "wrist actuator off: no torque and the wrist rests on its 0.8 rad cone limit (measured 0.84; %.3f)" % off.late_wrist)
	check(on.late_wrist < 0.75 * off.late_wrist, "the actuator does reduce the error (%.3f against %.3f without it), at the price of a reaction on the arm" % [on.late_wrist, off.late_wrist])
	# Reaction through the lever: the torque the wrist applies reaches the arm as a force of tau / lever.
	check(on.torque_peak / lever > 100.0, "the peak wrist torque corresponds to a %.0f N force on the forearm through the 5 cm lever (> 100 N)" % (on.torque_peak / lever))
	check(on.rig.world.last_error == "" and off.rig.world.last_error == "", "no numerical fault in either run")
