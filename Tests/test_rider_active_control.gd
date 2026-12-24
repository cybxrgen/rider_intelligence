extends "res://Tests/sim_test_case.gd"
## M3 Stage 2 active rider controller: actuator math (equal and opposite, torque cap, shortest-path rotation error, no Euler angles), pose
## controller (smooth transitions), and the integrated rider on the prototype motorcycle (construction, posture holding, tracking, disturbance
## recovery, disable, cleanup). Tests A-H of the assignment are the test_a..test_h groups below.
##
## Fixture notes. The integrated tests use the FREE prototype motorcycle (a riderless / standing bike topples after ~3 s: PROJECT_STATE.md), so every
## run stays below ~2.5 s of simulated time. The three-axis shoulder test releases the grips first: a gripped hand is pinned to the bar by a
## constraint, which (correctly) prevents a free shoulder rotation. Tolerances are stated at each check and come from measurements of this rider
## (joint errors are in rad); none was relaxed to make a check pass.

const MotorcyclePrototype = preload("res://Simulation/Motorcycle/motorcycle_prototype.gd")
const MotorcycleBuilder = preload("res://Simulation/Motorcycle/motorcycle_builder.gd")
const RiderBuilder = preload("res://Simulation/Rider/rider_builder.gd")
const RiderSpec = preload("res://Simulation/Rider/rider_spec.gd")
const RiderController = preload("res://Simulation/Rider/rider_controller.gd")
const RiderJointActuator = preload("res://Simulation/Rider/rider_joint_actuator.gd")
const RiderActuatorConfig = preload("res://Simulation/Rider/rider_actuator_config.gd")
const RiderBallJoint = preload("res://Simulation/Rider/rider_ball_joint.gd")
const HingeJoint = preload("res://Simulation/Solver/hinge_joint_constraint.gd")

const DT: float = 1.0 / 120.0
const HINGES: Array = ["elbow_r", "elbow_l", "knee_r", "knee_l"]
## Everything except the wrists: the wrist carries the grip load through its cone limit (see RiderActuatorConfig / the docs).
const MAIN_JOINTS: Array = ["lumbar", "neck", "shoulder_r", "shoulder_l", "elbow_r", "elbow_l", "hip_r", "hip_l", "knee_r", "knee_l", "ankle_r", "ankle_l"]
const TRUNK_CHAIN: Array = ["lumbar", "neck", "hip_r", "hip_l", "knee_r", "knee_l", "shoulder_r", "shoulder_l"]


# --- Rigs ---

func _rig(active: bool = true, config = null) -> Dictionary:
	var world: SimWorld = SimWorld.new()
	var bike = MotorcycleBuilder.build(MotorcyclePrototype.config_with_patches(), world)
	var provider_count: int = world.force_providers.size()
	var spec: RiderSpec = RiderSpec.new()
	spec.active_control = active
	spec.actuator_config = config
	var rider = RiderBuilder.build(bike, spec)
	return {"world": world, "bike": bike, "rider": rider, "controller": rider.controller if rider != null else null, "providers_before": provider_count}


## Two free bodies (heavy parent, light child) joined by a ball joint with a wide cone, zero gravity, for pure actuator math.
func _ball_rig(cone: float = 2.9) -> Dictionary:
	var world: SimWorld = make_world()
	var parent: SimRigidBody = make_body(50.0, SimMassProperties.diagonal_inertia(Vector3(5.0, 5.0, 5.0)), Vector3.ZERO)
	var child: SimRigidBody = make_body(5.0, SimMassProperties.diagonal_inertia(Vector3(0.1, 0.12, 0.09)), Vector3(0.0, 0.3, 0.0))
	world.add_body(parent)
	world.add_body(child)
	var joint = RiderBallJoint.from_world(parent, child, Vector3(0.0, 0.1, 0.0), Vector3.UP, cone, cone)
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


func _chain_error(controller, names: Array) -> float:
	var worst: float = 0.0
	for joint_name in names:
		var actuator = controller.actuators[joint_name]
		actuator.measure()
		worst = maxf(worst, actuator.error_magnitude)
	return worst


func _frame_positions(rider, bike) -> Dictionary:
	var inverse: Transform3D = bike.chassis.get_transform().affine_inverse()
	var result: Dictionary = {}
	for body_name in rider.bodies:
		result[body_name] = inverse * rider.bodies[body_name].position
	return result


func _max_deviation(start: Dictionary, now: Dictionary) -> float:
	var worst: float = 0.0
	for body_name in start:
		worst = maxf(worst, (now[body_name] - start[body_name]).length())
	return worst


func _count(world: SimWorld, controller) -> int:
	var count: int = 0
	for provider in world.force_providers:
		if provider == controller:
			count += 1
	return count


# --- Actuator math (no rider) ---

func test_actuator_rotation_vector_is_shortest_path_and_has_no_euler_singularity() -> void:
	for angle in [0.0, 1.0e-9, 1.0e-4, 0.5, 1.5, 3.0, 3.1415]:
		var axis: Vector3 = Vector3(0.3, -0.5, 0.8).normalized()
		var q: Quaternion = Quaternion(axis, angle)
		check_near(RiderJointActuator.rotation_vector(q).length(), angle, 1.0e-5, "rotation vector length = angle for %s rad" % angle)
		check_near(RiderJointActuator.rotation_vector(-q).length(), angle, 1.0e-5, "q and -q describe the same rotation (%s rad)" % angle)
		check_vec3_near(RiderJointActuator.rotation_vector(-q), RiderJointActuator.rotation_vector(q), 1.0e-5, "no sign discontinuity of q (%s rad)" % angle)
	# A rotation of 190 deg about an axis is the shortest path of 170 deg the other way.
	var around: Vector3 = Vector3.UP
	var long_way: Vector3 = RiderJointActuator.rotation_vector(Quaternion(around, deg_to_rad(190.0)))
	check_vec3_near(long_way, -around * deg_to_rad(170.0), 1.0e-4, "190 deg about +Y is 170 deg about -Y (shortest path)")
	# Around 180 deg the error DIRECTION flips at the exact antipode (unavoidable for any shortest-path law) but its MAGNITUDE is continuous.
	var below: float = RiderJointActuator.rotation_vector(Quaternion(around, deg_to_rad(179.0))).length()
	var above: float = RiderJointActuator.rotation_vector(Quaternion(around, deg_to_rad(181.0))).length()
	check_near(below, deg_to_rad(179.0), 1.0e-4, "179 deg is a 179 deg error")
	check_near(above, deg_to_rad(179.0), 1.0e-4, "181 deg is also a 179 deg error: the magnitude is continuous across 180 deg")
	# Pitch 90 deg: the gimbal-lock pose of an XYZ Euler decomposition is an ordinary rotation here.
	var gimbal: Quaternion = Quaternion.from_euler(Vector3(0.3, PI * 0.5, 0.2))
	var expected: float = (gimbal if gimbal.w >= 0.0 else -gimbal).get_angle()
	check_near(RiderJointActuator.rotation_vector(gimbal).length(), expected, 1.0e-4, "rotation vector at Euler pitch = 90 deg")


func test_actuator_ball_torque_is_equal_and_opposite_torque_limited_and_sign_invariant() -> void:
	var rig: Dictionary = _ball_rig()
	var actuator = rig.actuator
	var target: Quaternion = Quaternion(Vector3(0.6, 0.3, 0.74).normalized(), 0.8)
	actuator.set_target_orientation(target)
	check(actuator.apply(DT), "an enabled actuator applies a torque")
	check_vec3_near(rig.child.torque_accumulator, -rig.parent.torque_accumulator, 1.0e-6, "torque on the child = - torque on the parent")
	check(rig.child.torque_accumulator.length() > 0.1, "a non-zero error produces a torque")
	check(rig.child.torque_accumulator.length() <= actuator.max_torque + 1.0e-6, "torque magnitude <= max_torque")
	check_vec3_near(rig.child.force_accumulator, Vector3.ZERO, 1.0e-9, "a pure torque: no force on the child")
	var first: Vector3 = rig.child.torque_accumulator
	# The negated quaternion is the same target: the same torque.
	rig.child.clear_accumulators()
	rig.parent.clear_accumulators()
	actuator.set_target_orientation(-target, Vector3.ZERO, false)
	actuator.apply(DT)
	check_vec3_near(rig.child.torque_accumulator, first, 1.0e-5, "q and -q produce the same torque (no sign discontinuity)")
	# Saturation: a huge error is cut to max_torque, direction kept.
	rig.child.clear_accumulators()
	rig.parent.clear_accumulators()
	actuator.kp = 1.0e6
	actuator.apply(DT)
	check(actuator.saturated, "saturation is reported")
	check_near(rig.child.torque_accumulator.length(), actuator.max_torque, 1.0e-3, "saturated torque magnitude = max_torque")
	check(rig.child.torque_accumulator.normalized().dot(first.normalized()) > 0.99, "saturation keeps the torque direction")
	# Disabled: nothing.
	rig.child.clear_accumulators()
	rig.parent.clear_accumulators()
	actuator.enabled = false
	check(not actuator.apply(DT), "a disabled actuator applies nothing")
	check_vec3_near(rig.child.torque_accumulator, Vector3.ZERO, 0.0, "disabled: zero torque on the child")
	check_vec3_near(rig.parent.torque_accumulator, Vector3.ZERO, 0.0, "disabled: zero torque on the parent")
	check(actuator.torque_magnitude == 0.0 and not actuator.saturated, "disabled: zero reported torque")


func test_actuator_ball_joint_follows_a_three_dimensional_target() -> void:
	for axis in [Vector3.RIGHT, Vector3.UP, Vector3.BACK, Vector3(1.0, 1.0, 1.0).normalized()]:
		var rig: Dictionary = _ball_rig()
		var actuator = rig.actuator
		actuator.set_target_orientation(Quaternion(axis, 1.0))
		for i in 360:
			actuator.apply(DT)
			rig.world.step()
		actuator.measure()
		check(rig.world.numerical_fault == "", "no numerical fault for axis %s" % axis)
		check(actuator.error_magnitude < 0.02, "ball joint reaches a 1 rad target about %s (error %s)" % [axis, actuator.error_magnitude])
		check(rig.joint.linear_error().length() < 0.005, "the anchor constraint holds while actuated (%s m)" % rig.joint.linear_error().length())


func test_actuator_hinge_pd_sign_limits_and_equal_and_opposite() -> void:
	var rig: Dictionary = _hinge_rig()
	var actuator = rig.actuator
	actuator.set_target_angle(0.5)
	actuator.apply(DT)
	check(rig.child.torque_accumulator.dot(rig.joint.world_axis_a()) > 0.0, "a positive angle error gives a positive torque about the hinge axis")
	check_vec3_near(rig.child.torque_accumulator, -rig.parent.torque_accumulator, 1.0e-6, "hinge torque is equal and opposite")
	check_near(rig.child.torque_accumulator.length(), minf(actuator.kp * 0.5, actuator.max_torque), 1.0e-3, "torque = kp * error when the gains need no clamp (exact PD value)")
	rig.child.clear_accumulators()
	rig.parent.clear_accumulators()
	actuator.max_torque = 3.0
	actuator.apply(DT)
	check_near(rig.child.torque_accumulator.length(), 3.0, 1.0e-4, "hinge torque clamped to max_torque")
	check(actuator.saturated, "hinge saturation reported")
	actuator.max_torque = 40.0
	for i in 360:
		actuator.apply(DT)
		rig.world.step()
	check_near(rig.joint.angle(), 0.5, 0.02, "the hinge reaches its target")
	check(rig.world.numerical_fault == "", "no numerical fault")


func test_actuator_gain_clamp_keeps_a_tiny_inertia_stable() -> void:
	# A 0.4 kg hand-like body with kp / kd far beyond what one 120 Hz step can integrate explicitly.
	var world: SimWorld = make_world()
	var parent: SimRigidBody = make_body(20.0, SimMassProperties.diagonal_inertia(Vector3(2.0, 2.0, 2.0)), Vector3.ZERO)
	var hand: SimRigidBody = make_body(0.4, SimMassProperties.diagonal_inertia(Vector3(4.0e-4, 4.0e-4, 4.0e-4)), Vector3(0.0, 0.1, 0.0))
	world.add_body(parent)
	world.add_body(hand)
	var joint = RiderBallJoint.from_world(parent, hand, Vector3(0.0, 0.05, 0.0), Vector3.UP, 2.0, 2.0)
	world.add_constraint(joint)
	var actuator = RiderJointActuator.create("hand", joint, {"kp": 400.0, "kd": 40.0, "max_torque": 50.0})
	actuator.set_target_orientation(Quaternion(Vector3.RIGHT, 0.5))
	var peak: float = 0.0
	for i in 480:
		actuator.apply(DT)
		world.step()
		peak = maxf(peak, hand.angular_velocity.length())
	check(actuator.gain_limited, "the gains were limited by the hand's inertia")
	check(actuator.effective_kd < actuator.kd and actuator.effective_kp < actuator.kp, "effective gains are below the configured ones")
	# The clamped natural frequency is ~1 / dt (120 rad/s), so a 0.5 rad error legitimately gives a peak speed of order 0.4 * 120 * 0.5 = 24 rad/s;
	# an unclamped explicit law with these gains diverges (kd dt / I = 100). Bounded and settling is the criterion.
	check(world.numerical_fault == "" and peak < 40.0, "bounded (peak angular speed %.1f rad/s)" % peak)
	actuator.measure()
	check(actuator.error_magnitude < 0.02 and hand.angular_velocity.length() < 0.05, "and it settles on the target (error %.4f rad, speed %.4f rad/s)" % [actuator.error_magnitude, hand.angular_velocity.length()])


func test_actuator_limits_keep_targets_inside_the_joint_range() -> void:
	var rig: Dictionary = _ball_rig(0.6)
	var actuator = rig.actuator
	var stored: Quaternion = actuator.set_target_orientation(Quaternion(Vector3.RIGHT, 1.5))
	check(actuator.target_limited, "an out-of-cone target is reported as limited")
	var st: Vector2 = rig.joint.swing_twist_of_relative(stored * actuator.rest_rotation())
	check(st.x <= 0.6 - actuator.limit_margin + 1.0e-3, "the stored target is inside the cone less the margin (swing %s)" % st.x)
	check(stored.dot(Quaternion(Vector3.RIGHT, 1.5)) < 0.99 and stored.angle_to(Quaternion.IDENTITY) > 0.0, "it keeps the direction of the request, scaled down")
	var hinge_rig: Dictionary = _hinge_rig()
	hinge_rig.joint.limit_enabled = true
	hinge_rig.joint.lower_limit = -0.5
	hinge_rig.joint.upper_limit = 1.0
	var hinge_actuator = hinge_rig.actuator
	check_near(hinge_actuator.set_target_angle(2.0), 1.0 - hinge_actuator.limit_margin, 1.0e-6, "hinge target clamped inside the upper limit less the margin")
	check_near(hinge_actuator.set_target_angle(-2.0), -0.5 + hinge_actuator.limit_margin, 1.0e-6, "hinge target clamped inside the lower limit less the margin")
	check(hinge_actuator.target_limited, "hinge limiting reported")
	var before: float = hinge_actuator.target_angle
	hinge_actuator.set_target_angle(NAN)
	check(hinge_actuator.target_angle == before, "a non-finite target is rejected")


func test_actuator_non_finite_state_gives_zero_torque() -> void:
	var rig: Dictionary = _ball_rig()
	var actuator = rig.actuator
	actuator.set_target_orientation(Quaternion(Vector3.RIGHT, 0.5))
	actuator.kp = NAN
	check(not actuator.apply(DT), "a non-finite gain applies nothing")
	check_vec3_near(rig.child.torque_accumulator, Vector3.ZERO, 0.0, "and no torque reaches the body")
	var config: RiderActuatorConfig = RiderActuatorConfig.new()
	config.regions["elbow"]["kp"] = -1.0
	check(not config.validate().is_empty(), "a negative gain fails the configuration check")
	var bad_override: RiderActuatorConfig = RiderActuatorConfig.new()
	bad_override.overrides["not_a_joint"] = {"kp": 1.0}
	check(not bad_override.validate().is_empty(), "an override of an unknown joint fails the configuration check")


# --- A: construction ---

func test_a_construction_actuator_count_association_and_single_registration() -> void:
	var rig: Dictionary = _rig()
	var rider = rig.rider
	var controller = rig.controller
	check(rider != null and controller != null, "an active rider has a controller")
	if rider == null or controller == null:
		return
	check(controller.actuator_count() == 14 and controller.enabled_actuator_count() == 14, "14 actuators, all enabled (one per joint of the 15-body rider)")
	var hinge_count: int = 0
	var ball_count: int = 0
	for joint_name in rider.joints:
		var actuator = controller.get_actuator(joint_name)
		check(actuator != null, "joint '%s' has an actuator" % joint_name)
		if actuator == null:
			continue
		check(actuator.joint == rider.joints[joint_name], "'%s' actuator references its joint (identity)" % joint_name)
		check(actuator.body_parent == rider.joints[joint_name].body_a and actuator.body_child == rider.joints[joint_name].body_b, "'%s' actuator references the joint's parent and child bodies" % joint_name)
		if actuator.kind == RiderJointActuator.Kind.HINGE:
			hinge_count += 1
			check(joint_name in HINGES, "only the elbows and knees are hinge actuators")
		else:
			ball_count += 1
	check(hinge_count == 4 and ball_count == 10, "4 hinge actuators (elbows, knees) and 10 three-axis actuators (lumbar, neck, shoulders, wrists, hips, ankles)")
	check(controller.pose.joint_count() == 14, "the pose controller covers the same 14 joints")
	check(_count(rig.world, controller) == 1, "the controller is registered exactly once")
	check(rig.world.force_providers.size() == rig.providers_before + 1, "the rider adds exactly one force provider (no per-actuator providers)")
	check(controller.attach() and controller.attach() and _count(rig.world, controller) == 1, "attach() is idempotent: still one registration")
	check(controller.is_attached(), "is_attached")
	check(rig.world.preflight(), "the world accepts the controller (validate passes)")
	# Initial pose: the neutral target is the generated pose, so there is no initial error and no first-step jolt.
	check(controller.posture_error() < 1.0e-4, "initial posture error is ~0 (%s rad)" % controller.posture_error())
	for joint_name in rider.joints:
		var actuator = controller.get_actuator(joint_name)
		if actuator.kind == RiderJointActuator.Kind.BALL:
			var relative: Quaternion = actuator.body_parent.orientation.inverse() * actuator.body_child.orientation
			check(absf(relative.dot(actuator.rest_rotation())) > 1.0 - 1.0e-6, "'%s' neutral rotation equals the generated relative orientation" % joint_name)
	# Passive mode and invalid configuration.
	var passive: Dictionary = _rig(false)
	check(passive.controller == null and passive.rider != null, "a passive rider has no controller")
	check(passive.world.force_providers.size() == passive.providers_before, "and registers no force provider")
	var world: SimWorld = SimWorld.new()
	var bike = MotorcycleBuilder.build(MotorcyclePrototype.config_with_patches(), world)
	var bad: RiderActuatorConfig = RiderActuatorConfig.new()
	bad.regions["elbow"]["kp"] = -5.0
	var spec: RiderSpec = RiderSpec.new()
	spec.actuator_config = bad
	var bodies_before: int = world.bodies.size()
	var providers_before: int = world.force_providers.size()
	check(RiderBuilder.build(bike, spec) == null, "an invalid actuator configuration refuses the build")
	check(world.bodies.size() == bodies_before and world.force_providers.size() == providers_before, "and leaves nothing registered")


func test_a_actuators_write_only_torque_accumulators() -> void:
	var rig: Dictionary = _rig()
	var controller = rig.controller
	for i in 60:
		rig.world.step()
	controller.pose.set_joint_target("elbow_r", 0.6)
	controller.pose.set_joint_target("hip_l", Quaternion(Vector3.RIGHT, -0.3))
	var snapshot: Dictionary = {}
	for body_name in rig.rider.bodies:
		var body = rig.rider.bodies[body_name]
		snapshot[body_name] = [body.position, body.orientation, body.linear_velocity, body.angular_velocity, body.force_accumulator]
	controller.apply_forces(DT, rig.world.config)
	var torque_applied: bool = false
	var net_torque: Vector3 = Vector3.ZERO
	for body_name in rig.rider.bodies:
		var body = rig.rider.bodies[body_name]
		var s: Array = snapshot[body_name]
		check(body.position == s[0] and body.orientation == s[1], "'%s': pose untouched by the controller (no teleport)" % body_name)
		check(body.linear_velocity == s[2] and body.angular_velocity == s[3], "'%s': velocities untouched by the controller" % body_name)
		check(body.force_accumulator == s[4], "'%s': no force added, torque only" % body_name)
		torque_applied = torque_applied or body.torque_accumulator.length() > 0.0
		net_torque += body.torque_accumulator
	check(torque_applied, "the controller does add torque")
	check_vec3_near(net_torque, Vector3.ZERO, 1.0e-3, "the net torque of all actuator pairs is zero (equal and opposite)")


# --- B: neutral posture maintenance ---

func test_b_neutral_posture_is_maintained_by_torque_and_not_by_passive_chance() -> void:
	var rig: Dictionary = _rig()
	var passive: Dictionary = _rig(false)
	var rider = rig.rider
	var controller = rig.controller
	var start: Dictionary = _frame_positions(rider, rig.bike)
	var passive_start: Dictionary = _frame_positions(passive.rider, passive.bike)
	var saturated_steps: int = 0
	var ratio_sum: float = 0.0
	var ratio_steps: int = 0
	for i in 288:  # 2.4 s
		rig.world.step()
		passive.world.step()
		if i >= 168:  # the last second
			ratio_steps += 1
			ratio_sum += controller.max_torque_ratio
			if controller.saturated_count > 0:
				saturated_steps += 1
	check(rig.world.numerical_fault == "" and passive.world.numerical_fault == "", "no numerical fault")
	var worst: float = _chain_error(controller, MAIN_JOINTS)
	check(worst < 0.25, "every non-wrist joint is within 0.25 rad of its neutral target after 2.4 s (worst %.3f; measured ~0.19, the elbow)" % worst)
	check(_chain_error(controller, ["wrist_r", "wrist_l"]) < 0.6, "the wrists stay inside 0.6 rad (cone limit 0.8; they carry the grip load, measured ~0.45)")
	var deviation: float = _max_deviation(start, _frame_positions(rider, rig.bike))
	var passive_deviation: float = _max_deviation(passive_start, _frame_positions(passive.rider, passive.bike))
	check(deviation < 0.10, "every segment stays within 10 cm of its seated position in the chassis frame (%.3f m)" % deviation)
	check(passive_deviation > 2.0 * deviation, "the passive rider drifts much further (%.3f m vs %.3f m): the posture is held by the actuators" % [passive_deviation, deviation])
	check(rider.hands_gripped() == 2 and rider.feet_attached() == 2, "hands and feet still attached (the actuators do not fight the attachments)")
	check(rider.max_anchor_error() < 0.01, "joint anchors hold (%.1f mm)" % (rider.max_anchor_error() * 1000.0))
	check(ratio_sum / ratio_steps < 0.5, "no excessive sustained torque: mean of the peak torque / limit ratio %.2f over the last second" % (ratio_sum / ratio_steps))
	check(saturated_steps <= int(0.05 * ratio_steps), "saturation in at most 5%% of the last second's steps (%d of %d)" % [saturated_steps, ratio_steps])


# --- C: elbow tracking ---

func test_c_elbow_target_tracking_and_torque_cap() -> void:
	var rig: Dictionary = _rig()
	var controller = rig.controller
	for i in 90:
		rig.world.step()
	var elbow = controller.get_actuator("elbow_r")
	var start_angle: float = elbow.joint.angle()
	var target: float = 0.5
	var start_error: float = absf(target - start_angle)
	check(controller.pose.set_joint_target("elbow_r", target), "the elbow target is accepted")
	var worst_torque: float = 0.0
	for i in 150:
		rig.world.step()
		worst_torque = maxf(worst_torque, absf(elbow.torque_magnitude))
	var final_error: float = absf(target - elbow.joint.angle())
	check(final_error < 0.5 * start_error and final_error < 0.2, "the elbow moved toward the target (error %.3f -> %.3f rad)" % [start_error, final_error])
	check(worst_torque <= elbow.max_torque + 1.0e-6, "torque stayed within max_torque (%.1f of %.0f N m)" % [worst_torque, elbow.max_torque])
	check(rig.world.numerical_fault == "", "no numerical fault")
	# A tight cap is honoured and reported.
	var capped: Dictionary = _rig()
	var capped_elbow = capped.controller.get_actuator("elbow_l")
	capped_elbow.max_torque = 2.0
	var capped_worst: float = 0.0
	capped.controller.pose.set_joint_target("elbow_l", 0.8)
	var saw_saturation: bool = false
	for i in 120:
		capped.world.step()
		capped_worst = maxf(capped_worst, absf(capped_elbow.torque_magnitude))
		saw_saturation = saw_saturation or capped_elbow.saturated
	check(capped_worst <= 2.0 + 1.0e-6 and saw_saturation, "a 2 N m cap is never exceeded and saturation is reported (peak %.2f)" % capped_worst)


# --- D: three-axis rotational tracking ---
## Each run stays below ~2.3 s of simulated time (the free bike topples after ~3 s). The grips are released first: a gripped hand is pinned to the
## bar by a constraint, which correctly prevents a free shoulder rotation.

func test_d_shoulder_follows_targets_about_three_axes() -> void:
	var results: Array = []
	for axis in [Vector3.RIGHT, Vector3.UP, Vector3.BACK]:  # one fresh run per axis: independent, each below the topple time
		var rig: Dictionary = _rig()
		for i in 90:  # 0.75 s: the suspension sag has settled
			rig.world.step()
		rig.rider.release_grips()
		var shoulder = rig.controller.get_actuator("shoulder_r")
		rig.controller.pose.set_joint_target("shoulder_r", Quaternion(axis, 0.4), 0.3)
		for i in 108:  # 0.3 s transition + 0.6 s hold
			rig.world.step()
		shoulder.measure()
		var actual: Vector3 = RiderJointActuator.rotation_vector(shoulder.actual_orientation)
		check(shoulder.error_magnitude < 0.12, "shoulder reaches 0.4 rad about %s (error %.3f; measured <= 0.07 after a longer hold)" % [axis, shoulder.error_magnitude])
		check(actual.length() > 0.0 and actual.normalized().dot(axis) > 0.9, "the rotation is about the commanded axis %s (dot %.3f)" % [axis, actual.normalized().dot(axis)])
		check_near(actual.length(), 0.4, 0.1, "the rotation angle about %s is ~0.4 rad" % axis)
		check(rig.world.numerical_fault == "", "no numerical fault about %s" % axis)
		results.append(actual)
	check(results[0].distance_to(results[1]) > 0.3 and results[1].distance_to(results[2]) > 0.3, "the three axes give three distinct orientations")


func test_d_shoulder_follows_a_combined_orientation() -> void:
	var rig: Dictionary = _rig()
	for i in 90:  # 0.75 s: the suspension sag has settled
		rig.world.step()
	rig.rider.release_grips()
	var shoulder = rig.controller.get_actuator("shoulder_r")
	rig.controller.pose.set_joint_target("shoulder_r", Quaternion(Vector3(1.0, 1.0, 0.0).normalized(), 0.5), 0.3)
	for i in 108:  # same transition and hold as the single-axis runs
		rig.world.step()
	shoulder.measure()
	check(shoulder.error_magnitude < 0.12, "a two-axis orientation is tracked (error %.3f)" % shoulder.error_magnitude)
	check(rig.world.numerical_fault == "", "no numerical fault")


func test_d_request_beyond_the_cone_is_limited_and_stable() -> void:
	var rig: Dictionary = _rig()
	for i in 90:  # 0.75 s: the suspension sag has settled
		rig.world.step()
	rig.rider.release_grips()
	var shoulder = rig.controller.get_actuator("shoulder_r")
	rig.controller.pose.set_joint_target("shoulder_r", Quaternion(Vector3.RIGHT, 3.0), 0.5)
	check(shoulder.target_limited, "a target beyond the swing cone is limited")
	var worst: float = 0.0
	for i in 120:
		rig.world.step()
		worst = maxf(worst, absf(shoulder.torque_magnitude))
	shoulder.measure()
	check(rig.world.numerical_fault == "" and worst <= shoulder.max_torque + 1.0e-6, "the torque cap holds and the simulation stays stable (peak %.1f N m)" % worst)
	check(shoulder.error_magnitude < 0.2, "the limited target is still followed (error %.3f)" % shoulder.error_magnitude)


func test_d_hip_follows_a_small_target_with_the_foot_attached() -> void:
	var rig: Dictionary = _rig()
	for i in 60:
		rig.world.step()
	var hip = rig.controller.get_actuator("hip_l")
	hip.measure()
	var start_error: float = hip.error_magnitude
	rig.controller.pose.set_joint_target("hip_l", Quaternion(Vector3.RIGHT, -0.15), 0.4)
	for i in 120:
		rig.world.step()
	hip.measure()
	check(hip.error_magnitude < 0.2, "the left hip follows a small target against the foot attachment (error %.3f; started at %.3f)" % [hip.error_magnitude, start_error])
	check(hip.actual_orientation.angle_to(Quaternion.IDENTITY) > 0.02, "and it actually moved (%.3f rad from neutral)" % hip.actual_orientation.angle_to(Quaternion.IDENTITY))
	check(rig.world.numerical_fault == "" and rig.rider.feet_attached() == 2, "stable, both feet still on the pegs")


# --- E: disturbance recovery ---

func test_e_disturbance_recovery_emerges_from_torque() -> void:
	var rig: Dictionary = _rig()
	var passive: Dictionary = _rig(false)
	var controller = rig.controller
	var measure_only = RiderController.create(passive.rider)  # never attached: reads the passive rider against the same neutral target
	for i in 90:
		rig.world.step()
		passive.world.step()
	var before: float = _chain_error(controller, TRUNK_CHAIN)
	var impulse: Vector3 = Vector3(-10.0, 0.0, 0.0)
	rig.rider.bodies["torso"].apply_angular_impulse(impulse)
	passive.rider.bodies["torso"].apply_angular_impulse(impulse)
	var peak: float = 0.0
	var worst_torque_ratio: float = 0.0
	var last_position: Vector3 = rig.rider.bodies["pelvis"].position
	var worst_step: float = 0.0
	for i in 120:
		rig.world.step()
		passive.world.step()
		peak = maxf(peak, _chain_error(controller, TRUNK_CHAIN))
		worst_torque_ratio = maxf(worst_torque_ratio, controller.max_torque_ratio)
		worst_step = maxf(worst_step, rig.rider.bodies["pelvis"].position.distance_to(last_position))
		last_position = rig.rider.bodies["pelvis"].position
	var after: float = _chain_error(controller, TRUNK_CHAIN)
	check(rig.world.numerical_fault == "", "stable: no numerical fault")
	check(peak > before + 0.05, "the disturbance really displaced the posture (before %.3f, peak %.3f rad)" % [before, peak])
	check(after < 0.6 * peak, "the error decreased after the disturbance (peak %.3f -> %.3f rad after 1 s)" % [peak, after])
	check(after < before + 0.06, "the posture is back near its pre-disturbance error (%.3f vs %.3f)" % [after, before])
	check(worst_torque_ratio <= 1.0 + 1.0e-6, "torque never exceeded a limit")
	check(worst_step < 0.05, "no pose jump: the pelvis never moved more than %.3f m in one step" % worst_step)
	# The same impulse on the passive rider: no actuator, no recovery.
	var passive_error: float = _chain_error(measure_only, TRUNK_CHAIN)
	check(passive_error > 1.0 and passive_error > 5.0 * after, "the passive rider does not recover (%.2f rad vs %.3f active): recovery comes from the actuators" % [passive_error, after])
	measure_only.release()


# --- F: disable behaviour ---

func test_f_disable_stops_torque_and_keeps_passive_constraints() -> void:
	var rig: Dictionary = _rig()
	var rider = rig.rider
	var controller = rig.controller
	for i in 60:
		rig.world.step()
	check(controller.max_torque_ratio > 0.0, "an enabled controller applies torque")
	var steps_before: int = controller.step_count
	controller.set_enabled(false)
	check(not controller.enabled, "controller reports disabled")
	var worst_ratio: float = 0.0
	var worst_error: float = 0.0
	for i in 150:
		rig.world.step()
		for actuator in controller.actuators.values():
			worst_ratio = maxf(worst_ratio, absf(actuator.torque_magnitude))
		worst_error = maxf(worst_error, rider.max_anchor_error())
	check(controller.step_count == steps_before, "a disabled controller is not evaluated (step counter unchanged)")
	check(worst_ratio == 0.0, "every reported actuator torque is zero while disabled")
	check(controller.diagnostics().saturated == 0 and controller.diagnostics().max_torque_ratio == 0.0, "diagnostics report no torque")
	check(rig.world.numerical_fault == "", "no numerical fault")
	check(worst_error < 0.03, "passive joint constraints keep working (worst anchor error %.1f mm)" % (worst_error * 1000.0))
	check(rider.hands_gripped() >= 1 and rider.feet_attached() >= 1, "the grips and pegs keep holding")
	var limit_overshoot: float = 0.0
	for joint in rider.joints.values():
		if joint.has_method("swing_angle"):
			limit_overshoot = maxf(limit_overshoot, joint.swing_angle() - joint.cone_half_angle)
	check(limit_overshoot < 0.3, "the passive joint limits still hold (overshoot %.3f rad)" % limit_overshoot)
	check(_chain_error(controller, TRUNK_CHAIN) > 0.3, "and the posture is no longer actively held (the rider sags to %.2f rad)" % _chain_error(controller, TRUNK_CHAIN))
	controller.set_enabled(true)
	for i in 5:
		rig.world.step()
	check(controller.step_count > steps_before, "re-enabling resumes the control")
	# One actuator off: only that joint stops.
	var other: Dictionary = _rig()
	other.controller.get_actuator("lumbar").enabled = false
	other.controller.get_actuator("hip_r").enabled = true
	for i in 30:
		other.world.step()
	check(other.controller.get_actuator("lumbar").torque_magnitude == 0.0, "a disabled actuator applies no torque")
	check(other.controller.enabled_actuator_count() == 13, "13 of 14 actuators enabled")
	check(other.controller.get_actuator("hip_r").torque_magnitude != 0.0, "the others keep working")


# --- G: runtime target transitions ---

func test_g_transitions_are_smooth_and_continuous() -> void:
	var rig: Dictionary = _rig()
	var controller = rig.controller
	var pose = controller.pose
	var elbow = controller.get_actuator("elbow_r")
	var shoulder = controller.get_actuator("shoulder_r")
	# Pose controller only: no world steps, so the sampled targets are exactly the interpolation.
	var duration: float = 0.5
	var goal_angle: float = 0.5
	var goal_q: Quaternion = Quaternion(Vector3(0.4, 0.2, 0.9).normalized(), 0.6)
	check(pose.set_posture({"elbow_r": goal_angle, "shoulder_r": goal_q}, duration) == 2, "both targets accepted")
	var previous_angle: float = elbow.target_angle
	var previous_q: Quaternion = shoulder.target_orientation
	var worst_angle_step: float = 0.0
	var worst_q_step: float = 0.0
	var monotone: bool = true
	var first_angle_step: float = -1.0
	var velocity_ok: bool = true
	var speed_cap: float = RiderActuatorConfig.DEFAULTS["elbow"]["max_target_speed"]
	var steps: int = int(ceil(duration / DT)) + 20
	for i in steps:
		pose.advance(DT)
		var step_angle: float = elbow.target_angle - previous_angle
		if first_angle_step < 0.0:
			first_angle_step = absf(step_angle)
		worst_angle_step = maxf(worst_angle_step, absf(step_angle))
		monotone = monotone and step_angle >= -1.0e-9
		worst_q_step = maxf(worst_q_step, previous_q.angle_to(shoulder.target_orientation))
		if i > 2 and i < steps - 25:
			velocity_ok = velocity_ok and absf(elbow.target_velocity * DT - step_angle) < 0.35 * maxf(absf(step_angle), 1.0e-4) + 5.0e-4
		previous_angle = elbow.target_angle
		previous_q = shoulder.target_orientation
	# Peak speed of the minimum-jerk profile is 1.875 * delta / T.
	var peak_step: float = 1.875 * absf(goal_angle - 0.0) / duration * DT
	check(worst_angle_step <= peak_step * 1.05, "elbow target never steps faster than the profile peak (%.4f <= %.4f rad/step)" % [worst_angle_step, peak_step])
	check(first_angle_step < 0.1 * peak_step, "the transition starts with ~zero velocity (first step %.5f rad)" % first_angle_step)
	check(monotone, "the elbow target is monotone")
	check(velocity_ok, "the commanded target velocity matches the finite difference of the target")
	check_near(elbow.target_angle, goal_angle, 1.0e-6, "the elbow target ends exactly on the goal")
	check(absf(shoulder.target_orientation.dot(goal_q)) > 1.0 - 1.0e-6, "the shoulder target ends exactly on the goal orientation")
	check(worst_q_step <= 1.875 * 0.6 / duration * DT * 1.05, "the shoulder orientation target never jumps (worst %.4f rad/step)" % worst_q_step)
	check(not pose.is_transitioning(), "no transition left running")
	check(speed_cap >= 1.875 * goal_angle / duration, "the test duration respects max_target_speed (otherwise the pose controller would stretch it)")
	# Re-targeting in the middle of a transition starts from the CURRENT target: no jump.
	pose.set_joint_target("elbow_r", 0.0, 0.4)
	for i in 20:
		pose.advance(DT)
	var mid: float = elbow.target_angle
	pose.set_joint_target("elbow_r", 0.9, 0.4)
	pose.advance(DT)
	check(absf(elbow.target_angle - mid) < 0.01, "changing the goal mid-transition makes no jump (%.4f rad)" % absf(elbow.target_angle - mid))
	# The default duration is stretched so that the target never exceeds max_target_speed.
	pose.snap_posture(pose.neutral_posture())
	pose.set_joint_target("lumbar", Quaternion(Vector3.RIGHT, 0.3))
	var lumbar = controller.get_actuator("lumbar")
	var last: Quaternion = lumbar.target_orientation
	var fastest: float = 0.0
	for i in 400:
		pose.advance(DT)
		fastest = maxf(fastest, last.angle_to(lumbar.target_orientation) / DT)
		last = lumbar.target_orientation
	check(fastest <= RiderActuatorConfig.DEFAULTS["spine"]["max_target_speed"] * 1.02, "the default transition respects max_target_speed (%.2f rad/s)" % fastest)
	# Disabled pose control freezes the targets; unknown joints and wrong types are refused.
	pose.enabled = false
	pose.set_joint_target("elbow_r", 0.2, 0.4)
	var frozen: float = elbow.target_angle
	for i in 10:
		pose.advance(DT)
	check(elbow.target_angle == frozen, "a disabled pose controller leaves the targets where they are")
	pose.enabled = true
	check(not pose.set_joint_target("no_such_joint", 1.0), "an unknown joint is refused")
	check(not pose.set_joint_target("elbow_r", Quaternion.IDENTITY) and not pose.set_joint_target("shoulder_r", 0.3), "a value of the wrong type is refused")
	check(not pose.set_joint_target("elbow_r", NAN), "a non-finite value is refused")
	# Targets are joint-relative: turning the whole bike changes nothing about them.
	var before: Dictionary = pose.current_posture()
	rig.bike.chassis.orientation = Quaternion(Vector3.BACK, 0.5) * rig.bike.chassis.orientation
	pose.advance(DT)
	var after_posture: Dictionary = pose.current_posture()
	var same: bool = true
	for joint_name in before:
		var a = before[joint_name]
		var b = after_posture[joint_name]
		same = same and (absf(a - b) < 1.0e-2 if a is float else absf(a.dot(b)) > 0.999)
	check(same, "the posture targets are joint-relative: a rotated motorcycle does not change them")


func test_g_target_generator_hook_receives_the_motorcycle_state() -> void:
	var rig: Dictionary = _rig()
	var controller = rig.controller
	var seen: Array = [0, Quaternion.IDENTITY]
	controller.target_generator = func(c, _dt: float) -> void:
		seen[0] += 1
		seen[1] = c.chassis_orientation()
	for i in 3:
		rig.world.step()
	check(seen[0] == 3, "the generator runs once per fixed step")
	check(seen[1] == rig.bike.chassis.orientation or seen[1].angle_to(rig.bike.chassis.orientation) < 0.05, "and can read the chassis orientation")
	controller.target_generator = Callable()
	rig.world.step()
	check(seen[0] == 3, "a cleared generator is not called")


# --- H: cleanup ---

func test_h_cleanup_unregisters_everything() -> void:
	var rig: Dictionary = _rig()
	var world: SimWorld = rig.world
	var controller = rig.controller
	var rider = rig.rider
	var actuator = controller.get_actuator("elbow_r")
	for i in 10:
		world.step()
	rider.remove()
	check(_count(world, controller) == 0 and world.force_providers.size() == rig.providers_before, "no force provider of the rider remains (%d, expected %d)" % [world.force_providers.size(), rig.providers_before])
	check(rider.controller == null, "the assembly dropped its controller")
	check(controller.actuators.is_empty() and controller.actuator_count() == 0 and controller.pose == null, "the controller dropped its actuators and pose controller")
	check(controller.assembly == null and controller.world == null and controller.motorcycle == null, "and its references to the assembly, world and motorcycle")
	check(not controller.is_attached() and not controller.validate().is_empty(), "a released controller is detached and no longer valid")
	check(rider.bodies.is_empty() and rider.joints.is_empty(), "the rider's bodies and joints are gone")
	check(world.bodies.size() == 6 + 1 and world.preflight(), "only the motorcycle's six bodies and the ground remain and the world still runs")
	for i in 10:
		world.step()
	check(world.numerical_fault == "", "stepping after the removal is fine")
	check(actuator.body_child != null, "(an outside reference to an actuator does not crash)")
	# Removing a rider body drops the provider through the world's own rule.
	var second: Dictionary = _rig()
	var second_controller = second.controller
	second.world.remove_body(second.rider.bodies["pelvis"])
	check(_count(second.world, second_controller) == 0, "removing a rider body drops the controller from the world")
	# A failed build leaves no provider behind.
	var world3: SimWorld = SimWorld.new()
	var bike3 = MotorcycleBuilder.build(MotorcyclePrototype.config_with_patches(), world3)
	var providers: int = world3.force_providers.size()
	var spec: RiderSpec = RiderSpec.new()
	spec.hip_z = 5.0  # the pose cannot be built
	check(RiderBuilder.build(bike3, spec) == null and world3.force_providers.size() == providers, "a rider that cannot be built registers no provider")
