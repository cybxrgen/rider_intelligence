extends "res://Tests/sim_test_case.gd"
## Rider steering by movement (RiderSteeringPose) on the prototype motorcycle with tyre patches, launched at speed. Bounds are loose envelopes
## around measured behaviour: counter-steer first, lean follows the command, returns upright, grips hold, no steering motor or steering torque.

const MotorcyclePrototype = preload("res://Simulation/Motorcycle/motorcycle_prototype.gd")
const MotorcycleBuilder = preload("res://Simulation/Motorcycle/motorcycle_builder.gd")
const RiderBuilder = preload("res://Simulation/Rider/rider_builder.gd")


func _launch(speed: float) -> Dictionary:
	var world: SimWorld = SimWorld.new()
	var bike = MotorcycleBuilder.build(MotorcyclePrototype.config_with_patches(), world)
	var rider = RiderBuilder.build(bike)
	for body in world.bodies:
		body.linear_velocity = Vector3(0.0, 0.0, -speed)
	for pair in [[bike.front_wheel, bike.config.front_wheel_radius], [bike.rear_wheel, bike.config.rear_wheel_radius]]:
		pair[0].angular_velocity = (pair[0].orientation * Vector3.RIGHT) * (-speed / pair[1])
	return {"world": world, "bike": bike, "rider": rider}


func _lean(bike) -> float:
	var up: Vector3 = bike.chassis.orientation.inverse() * Vector3.UP
	return atan2(up.x, up.y)


## Runs `seconds` with a constant command; returns the extreme bar angles seen.
func _ride(rig: Dictionary, steering: float, seconds: float) -> Vector2:
	var extremes: Vector2 = Vector2.ZERO
	rig.bike.controls.set_inputs(0.15, 0.0, steering)
	for i in int(seconds * 120.0):
		if not rig.world.step():
			check(false, "simulation fault")
			break
		var angle: float = rig.bike.steering_joint.angle()
		extremes = Vector2(minf(extremes.x, angle), maxf(extremes.y, angle))
	return extremes


func test_counter_steer_lean_and_return_both_sides() -> void:
	for side in [1.0, -1.0]:
		var rig: Dictionary = _launch(15.0)
		_ride(rig, 0.0, 2.0)
		check(absf(_lean(rig.bike)) < 0.02, "rides upright at zero command (%s)" % _lean(rig.bike))
		var onset: Vector2 = _ride(rig, side, 0.3)
		var opposite: float = -onset.x if side > 0.0 else onset.y
		check(opposite > 0.004, "side %s: the bar first turns away from the commanded side (%s rad)" % [side, opposite])
		check(not rig.bike.steering_joint.motor_enabled, "no steering motor")
		check(rig.bike.controls.last_steering_torque == 0.0, "no direct steering torque")
		_ride(rig, side, 3.7)
		check_near(_lean(rig.bike), side * 0.35, 0.08, "side %s: leans as commanded" % side)
		_ride(rig, 0.0, 4.0)
		check(absf(_lean(rig.bike)) < 0.07, "side %s: comes back upright (%s)" % [side, _lean(rig.bike)])
		check(rig.rider.hands_gripped() == 2, "both hands still on the bar")


func test_arms_are_not_a_spring_on_the_steering() -> void:
	var rig: Dictionary = _launch(15.0)
	var pose = rig.rider.steering_pose
	pose.drive_gain = 0.0
	pose.hand_damping = 0.0
	rig.world.step()
	check_near(pose.bar_target, rig.bike.steering_joint.angle(), 0.005, "with no steering drive the arm targets sit on the bar itself")


func test_released_hands_return_to_the_neutral_arm_targets() -> void:
	var rig: Dictionary = _launch(15.0)
	_ride(rig, 1.0, 0.5)
	rig.rider.release_grips()
	_ride(rig, 1.0, 1.0)
	var controller = rig.rider.controller
	check_near(controller.pose.current_target("elbow_r"), 0.0, 1.0e-6, "elbow target back to neutral")
	check(not controller.pose.is_continuous("elbow_r"), "the arm is no longer driven")


func test_fixed_posture_option_keeps_neutral_targets() -> void:
	var world: SimWorld = SimWorld.new()
	var bike = MotorcycleBuilder.build(MotorcyclePrototype.config_with_patches(), world)
	var spec = load("res://Simulation/Rider/rider_spec.gd").new()
	spec.steering_pose = false
	var rider = RiderBuilder.build(bike, spec)
	check(rider.steering_pose == null and not rider.controller.target_generator.is_valid(), "no generator")


# ---- Body posture ----

## Steps with the given inputs; returns the largest hand-grip force.
func _drive(rig: Dictionary, throttle: float, brake: float, steering: float, seconds: float) -> Dictionary:
	rig.bike.controls.set_inputs(throttle, brake, steering)
	var peak: float = 0.0
	for i in int(seconds * 120.0):
		if not rig.world.step():
			check(false, "simulation fault")
			break
		for grip in rig.rider.grips.values():
			peak = maxf(peak, grip.last_force)
	return {"peak": peak}


## Torso offset along the chassis +X (the rider's right) from where it started, m.
func _torso_x(rig: Dictionary) -> float:
	return (rig.bike.chassis.orientation.inverse() * (rig.rider.bodies["torso"].position - rig.bike.chassis.position)).x


func test_hard_braking_lowers_the_grip_peak() -> void:
	var peaks: Array = []
	for adaptive in [false, true]:
		var rig: Dictionary = _launch(25.0)
		if not adaptive:
			var pose = rig.rider.steering_pose
			pose.brake_pelvis_pitch = 0.0
			pose.brake_torso_extension = 0.0
			pose.brake_pelvis_back = 0.0
			pose.brake_arm_reach = 0.0
			pose.elbow_flare = 0.0
			pose.gain_scale_min = 1.0
			pose.gain_scale_max = 1.0
		_drive(rig, 0.15, 0.0, 0.0, 2.0)
		var result: Dictionary = _drive(rig, 0.0, 0.8, 0.0, 2.0)
		peaks.append(result.peak)
		check(rig.rider.hands_gripped() == 2, "both hands on the bar")
	# Measured 179 N against about 229 N.
	check(peaks[1] < 0.9 * peaks[0], "grip peak %s N against %s N without the braking posture" % [peaks[1], peaks[0]])


func test_the_trunk_goes_outside_when_slow_and_inside_when_fast() -> void:
	# Left turn (steering +): inside is -X. Measured about +0.04 m at 6 m/s and -0.07 m at 15 m/s.
	for case in [[6.0, 1.0], [15.0, -1.0]]:
		var rig: Dictionary = _launch(case[0])
		_drive(rig, 0.15, 0.0, 0.0, 2.0)
		var start: float = _torso_x(rig)
		_drive(rig, 0.15, 0.0, 1.0, 3.0)
		var moved: float = _torso_x(rig) - start
		check(moved * case[1] > 0.02, "%s m/s: torso moved %s m" % [case[0], moved])
		check(rig.rider.controller.validate().is_empty(), "controller valid after gain modulation")


# ---- Always-on, predictive posture ----

func test_a_held_control_does_not_pose_the_rider_by_itself() -> void:
	# At rest nothing is measured: a held brake must not keep a bracing pose.
	var world: SimWorld = SimWorld.new()
	var bike = MotorcycleBuilder.build(MotorcyclePrototype.config_with_patches(), world)
	var rider = RiderBuilder.build(bike)
	bike.controls.set_inputs(0.0, 1.0, 0.0)
	for i in 240:
		world.step()
	check(absf(rider.steering_pose.effective_accel.z) < 0.2, "held brake at rest: %s m/s^2" % rider.steering_pose.effective_accel.z)


func test_braces_without_any_input_when_slowing() -> void:
	var rig: Dictionary = _launch(22.0)
	rig.bike.controls.set_gear(3)
	_drive(rig, 0.0, 0.0, 0.0, 3.0)
	var z: float = rig.rider.steering_pose.effective_accel.z
	check(z < -0.2, "coasting deceleration is felt: %s m/s^2" % z)


func test_brake_release_relaxes_progressively() -> void:
	var rig: Dictionary = _launch(22.0)
	_drive(rig, 0.15, 0.0, 0.0, 1.0)
	_drive(rig, 0.0, 0.6, 0.0, 1.5)
	var braced: float = rig.rider.steering_pose.effective_accel.z
	_drive(rig, 0.0, 0.0, 0.0, 0.1)
	var after: float = rig.rider.steering_pose.effective_accel.z
	check(braced < -1.5 and after < 0.4 * braced, "still partly braced 0.1 s after release: %s from %s" % [after, braced])


func test_counterbalances_a_lean_without_steering_input() -> void:
	var rig: Dictionary = _launch(5.0)
	_drive(rig, 0.1, 0.0, 0.0, 1.0)
	# Roll the whole machine and rider about the ground line (+ = left).
	var roll: Vector3 = Vector3.BACK * 0.35
	for body in rig.world.bodies:
		if body != rig.bike.ground:
			body.linear_velocity += roll.cross(Vector3(body.position.x, body.position.y, 0.0))
			body.angular_velocity += roll
	_drive(rig, 0.1, 0.0, 0.0, 0.1)
	var pose = rig.rider.steering_pose
	# Lean + is left, so the high side is +X.
	check(pose.lean_demand > 0.02, "lean is predicted: %s" % pose.lean_demand)
	check(pose.target_pelvis.origin.x > 0.002, "pelvis target moves to the high side: %s" % pose.target_pelvis.origin.x)


func test_braking_posture_grows_with_speed_and_extends_the_elbows() -> void:
	# Change from the cruising posture at each speed: upright when slow (arms already long), crouched when fast.
	var extended: Array = []
	for speed in [6.0, 28.0]:
		var rig: Dictionary = _launch(speed)
		_drive(rig, 0.15, 0.0, 0.0, 2.0)
		var cruising: float = rig.rider.joints["elbow_r"].angle()
		_drive(rig, 0.0, 0.8, 0.0, 0.6)
		extended.append(cruising - rig.rider.joints["elbow_r"].angle())
		check(rig.rider.hands_gripped() == 2, "both hands on the bar at %s m/s" % speed)
	check(extended[1] > extended[0] + 0.3, "elbows extend more from cruise when fast: %s rad" % str(extended))


# ---- Tuck and low-speed counter-lean ----

func _trunk_from_vertical(rig: Dictionary) -> float:
	var up: Vector3 = rig.bike.chassis.orientation.inverse() * (rig.rider.bodies["torso"].orientation * Vector3.UP)
	return absf(atan2(up.z, up.y))


func test_the_rider_tucks_in_as_speed_rises() -> void:
	var angles: Array = []
	for speed in [6.0, 20.0, 32.0]:
		var rig: Dictionary = _launch(speed)
		_drive(rig, 0.15, 0.0, 0.0, 1.5)
		angles.append(_trunk_from_vertical(rig))
	check(angles[1] > angles[0] + 0.1 and angles[2] > angles[1] + 0.1, "trunk from vertical %s rad" % str(angles))


func test_slow_turns_lean_further_and_recover() -> void:
	for speed in [6.0, 7.0, 10.0]:
		var rig: Dictionary = _launch(speed)
		_drive(rig, 0.12, 0.0, 0.0, 1.5)
		_drive(rig, 0.12, 0.0, 1.0, 3.0)
		# The command alone allows 0.35 rad; measured 0.44 to 0.48. Fades out below 5 m/s.
		var held: float = _lean(rig.bike)
		check(held > 0.39 and held < 0.55, "%s m/s: held lean %s" % [speed, held])
		_drive(rig, 0.12, 0.0, 0.0, 3.0)
		check(absf(_lean(rig.bike)) < 0.07, "%s m/s: back upright %s" % [speed, _lean(rig.bike)])
		check(rig.rider.hands_gripped() == 2, "both hands on the bar")


func test_a_low_max_lean_setting_does_not_amplify_the_posture() -> void:
	var travel: Array = []
	for degrees in [5.0, 20.0]:
		var rig: Dictionary = _launch(5.0)
		rig.bike.controls.spec.max_lean_angle = deg_to_rad(degrees)
		_drive(rig, 0.15, 0.0, 0.0, 1.5)
		var pose = rig.rider.steering_pose
		var previous: float = pose.target_pelvis.origin.x
		var total: float = 0.0
		for i in 600:
			rig.bike.controls.set_inputs(0.15, 0.0, 1.0 if i < 300 else -1.0)
			rig.world.step()
			total += absf(pose.target_pelvis.origin.x - previous)
			previous = pose.target_pelvis.origin.x
		travel.append(total)
	check(travel[0] < travel[1], "pelvis travel %s m at 5 and 20 degrees" % str(travel))
