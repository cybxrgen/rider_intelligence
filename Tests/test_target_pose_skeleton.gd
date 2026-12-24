extends "res://Tests/sim_test_case.gd"
## Rider target-pose debug skeleton: its forward kinematics must agree with the physical joints, and it must not touch the simulation.

const MotorcyclePrototype = preload("res://Simulation/Motorcycle/motorcycle_prototype.gd")
const MotorcycleBuilder = preload("res://Simulation/Motorcycle/motorcycle_builder.gd")
const RiderBuilder = preload("res://Simulation/Rider/rider_builder.gd")
const Skeleton = preload("res://Simulation/Debug/target_pose_skeleton.gd")


func _rig() -> Dictionary:
	var world: SimWorld = SimWorld.new()
	var bike = MotorcycleBuilder.build(MotorcyclePrototype.config_with_patches(), world)
	var rider = RiderBuilder.build(bike)
	var view = Skeleton.new()
	view.setup(rider)
	return {"world": world, "bike": bike, "rider": rider, "view": view}


## Largest distance (m) between the target segments and the bodies.
func _worst(rig: Dictionary) -> float:
	var chassis = rig.bike.chassis
	var inv: Quaternion = chassis.orientation.inverse()
	var target: Dictionary = rig.view.target_transforms()
	var worst: float = 0.0
	for body_name in rig.rider.bodies:
		worst = maxf(worst, target[body_name].origin.distance_to(inv * (rig.rider.bodies[body_name].position - chassis.position)))
	return worst


func test_at_construction_the_target_skeleton_is_the_physical_rider() -> void:
	var rig: Dictionary = _rig()
	check(rig.view.target_transforms().size() == rig.rider.bodies.size(), "every segment has a target")
	check(_worst(rig) < 0.001, "neutral targets give the built pose (%s m)" % _worst(rig))
	rig.view.free()


func test_measured_joint_values_reproduce_the_bodies() -> void:
	# Fed with the ACTUAL joint values the kinematics must give the actual bodies: this pins the ball and hinge sign conventions.
	var rig: Dictionary = _rig()
	rig.bike.controls.set_inputs(0.15, 0.0, 1.0)
	for i in 240:
		rig.world.step()
	rig.rider.steering_pose.has_target_pelvis = false  # root at the measured pelvis
	for joint_name in rig.rider.controller.actuators:
		var actuator = rig.rider.controller.actuators[joint_name]
		var joint = rig.rider.joints[joint_name]
		if actuator.is_hinge():
			actuator.target_angle = joint.angle()
		else:
			actuator.target_orientation = joint.body_a.orientation.inverse() * joint.body_b.orientation * actuator.rest_rotation().inverse()
	# Bounds the joint anchor drift accumulated along a chain.
	check(_worst(rig) < 0.03, "kinematics match the bodies (%s m)" % _worst(rig))
	rig.view.free()


func test_the_view_does_not_change_the_simulation() -> void:
	var plain: Dictionary = _rig()
	var watched: Dictionary = _rig()
	watched.view.set_enabled(true)
	for i in 120:
		plain.world.step()
		watched.world.step()
		watched.view.update_view(1.0)
	for body_name in plain.rider.bodies:
		check(plain.rider.bodies[body_name].position == watched.rider.bodies[body_name].position, "%s identical" % body_name)
	plain.view.free()
	watched.view.free()
