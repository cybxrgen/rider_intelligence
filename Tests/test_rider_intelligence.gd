extends "res://Tests/sim_test_case.gd"
## Contracts of the layered rider pose generator: observer is read-only, gain schedules come from the built gains, unreachable
## targets are reported, released limbs are handled and references stay finite. Behaviour itself is in test_rider_steering_pose.gd.

const MotorcyclePrototype = preload("res://Simulation/Motorcycle/motorcycle_prototype.gd")
const MotorcycleBuilder = preload("res://Simulation/Motorcycle/motorcycle_builder.gd")
const RiderBuilder = preload("res://Simulation/Rider/rider_builder.gd")


func _rig() -> Dictionary:
	var world: SimWorld = SimWorld.new()
	var bike = MotorcycleBuilder.build(MotorcyclePrototype.config_with_patches(), world)
	var rider = RiderBuilder.build(bike)
	return {"world": world, "bike": bike, "rider": rider}


func _body_state(world) -> PackedByteArray:
	var record: Array = []
	for body in world.bodies:
		record.append_array([body.position, body.orientation, body.linear_velocity, body.angular_velocity])
	return var_to_bytes(record)


func test_observer_and_generator_do_not_write_bodies() -> void:
	var rig: Dictionary = _rig()
	rig.world.step()
	var before: PackedByteArray = _body_state(rig.world)
	rig.rider.steering_pose.update(rig.rider.controller, 1.0 / 120.0)
	check(_body_state(rig.world) == before, "generating references leaves every body untouched")


func test_gain_schedule_uses_the_built_gains() -> void:
	var rig: Dictionary = _rig()
	var controller = rig.rider.controller
	var knee = controller.get_actuator("knee_r")
	var kp: float = knee.kp
	var kd: float = knee.kd
	for i in 5:
		check(controller.apply_gain_schedule("knee_r", 1.5, 1.2), "accepted")
	check_near(knee.kp, kp * 1.5, 1e-9, "kp does not accumulate")
	check_near(knee.kd, kd * 1.2, 1e-9, "kd does not accumulate")
	for bad in [NAN, INF, -1.0]:
		check(not controller.apply_gain_schedule("knee_r", bad, 1.0), "refused %s" % bad)
	check_near(knee.kp, kp * 1.5, 1e-9, "a refused schedule writes nothing")
	check(not controller.apply_gain_schedule("elbow_r", 1.0, 1.0), "an unregistered joint is refused")


func test_reachable_neutral_pose_and_unreachable_diagnostic() -> void:
	var rig: Dictionary = _rig()
	var pose = rig.rider.steering_pose
	rig.world.step()
	check_near(pose.manifold.target.max_reach_error, 0.0, 1e-9, "the built pose is reachable")
	# Test fixture: move a peg target out of the leg's reach.
	pose.manifold.limbs[2].ankle += Vector3(0.0, -2.0, 0.0)
	pose.update(rig.rider.controller, 1.0 / 120.0)
	check(pose.manifold.target.reach_error[2] > 0.5, "the unreachable leg is reported (%s m)" % pose.manifold.target.reach_error[2])
	check(pose.manifold.target.max_reach_error == pose.manifold.target.reach_error[2], "and is the maximum")


func test_released_grip_releases_only_its_limb() -> void:
	var rig: Dictionary = _rig()
	rig.world.step()
	rig.rider.grips["right"].release("test")
	rig.world.step()
	var target = rig.rider.steering_pose.manifold.target
	check(target.released[0] and not target.released[1], "right arm released, left arm still driven")
	check(not rig.rider.controller.pose.is_continuous("elbow_r"), "the released elbow left continuous control")
	check(rig.rider.controller.pose.is_continuous("elbow_l"), "the other elbow did not")


func test_references_stay_finite_with_extreme_commands() -> void:
	var rig: Dictionary = _rig()
	for body in rig.world.bodies:
		body.linear_velocity = Vector3(0.0, 0.0, -40.0)
	rig.bike.controls.set_inputs(1.0, 1.0, 1.0)
	var target = rig.rider.steering_pose.manifold.target
	for i in 240:
		if not rig.world.step():
			check(false, "simulation fault")
			return
		for joint_name in target.joints:
			if not is_finite(target.joints[joint_name]) if target.joints[joint_name] is float else not target.joints[joint_name].is_finite():
				check(false, "non-finite reference for %s at step %d" % [joint_name, i])
				return
	check(true, "all references finite over 240 steps")
