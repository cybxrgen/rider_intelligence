extends "res://Tests/sim_test_case.gd"
## GIRC Stage 1 on the real motorcycle and rider: read-only, free fall (g_app = 0), tyre/support telemetry, grip torque sign.

const Estimator = preload("res://Simulation/Rider/girc/motorcycle_state_estimator.gd")
const Load = preload("res://Simulation/Rider/girc/gravito_inertial_load_estimator.gd")
const Prototype = preload("res://Simulation/Motorcycle/motorcycle_prototype.gd")
const Builder = preload("res://Simulation/Motorcycle/motorcycle_builder.gd")
const RiderBuilder = preload("res://Simulation/Rider/rider_builder.gd")
const Grip = preload("res://Simulation/Rider/rider_grip_constraint.gd")


func _rig() -> Dictionary:
	var world: SimWorld = SimWorld.new()
	var bike = Builder.build(Prototype.config_with_patches(), world)
	return {"world": world, "bike": bike, "rider": RiderBuilder.build(bike)}


func test_a_observation_changes_nothing() -> void:
	var plain := _rig()
	var watched := _rig()
	var e := Estimator.new()
	var l := Load.new()
	for i in 90:
		plain.world.step()
		watched.world.step()
		var s = e.read(watched.bike, watched.rider)
		l.update_rider_points(watched.bike, watched.rider)
		l.estimate(s)
	for i in plain.world.bodies.size():
		var p = plain.world.bodies[i]
		var w = watched.world.bodies[i]
		check(p.position == w.position and p.orientation == w.orientation and p.linear_velocity == w.linear_velocity
			and p.angular_velocity == w.angular_velocity, "bit-identical pose and velocity, body %d" % i)


func test_b_telemetry_on_the_ground() -> void:
	var rig := _rig()
	var e := Estimator.new()
	var l := Load.new()
	var before = e.read(rig.bike, rig.rider)
	check(not before.is_valid("front_normal_load") and not before.is_valid("seat_load"), "no impulses before a step")
	var front: float = 0.0
	var rear: float = 0.0
	var vertical: float = 0.0
	var n: int = 0
	for i in 180:
		rig.world.step()
		var s = e.read(rig.bike, rig.rider)
		l.update_rider_points(rig.bike, rig.rider)
		l.estimate(s)
		if i >= 60:
			front += s.front_normal_load
			rear += s.rear_normal_load
			vertical += l.vertical
			n += 1
	var weight: float = (rig.bike.total_mass() + rig.rider.total_mass()) * 9.81
	# 15 %: the rider and suspension are still settling on a free-standing bike.
	check_near((front + rear) / n, weight, 0.15 * weight, "tyre loads carry bike plus rider")
	check_near(vertical / n, 9.81, 1.0, "about 1 g")
	var s = e.state
	for field in ["front_contact", "rear_contact", "seat_load", "grip_load_right", "peg_load_left", "rider_steering_torque"]:
		check(s.is_valid(field), "available: " + field)
	check(s.seat_load > 0.0, "pelvis rests on the seat")


func test_c_free_fall_has_no_apparent_gravity() -> void:
	var world: SimWorld = SimWorld.new()
	var config = Prototype.config()
	config.ground = null
	var bike = Builder.build(config, world)
	var e := Estimator.new()
	var l := Load.new()
	for i in 3:
		world.step()
		l.estimate(e.read(bike))
	check(l.valid, "valid")
	# Internal spring forces move the chassis relative to the whole-bike COM; the initial preload is small.
	check(l.magnitude < 9.81 * 0.5, "far below 1 g in free fall (got %s)" % l.magnitude)
	check(not e.state.is_valid("front_contact") and not e.state.is_valid("seat_load"), "no ground, no rider: unavailable")


func test_d_grip_torque_sign_and_value() -> void:
	# Static bar; a 2 kg hand hangs 0.3 m to the RIGHT of a vertical steering axis through the origin, pulled FORWARD
	# by gravity: pulling the right bar end forwards turns the bars LEFT (+).
	var world: SimWorld = make_world(Vector3(0, 0, -10))
	var bar := make_static()
	var hand := make_sphere(2.0, 0.05, Vector3(0.3, 0, 0))
	world.add_body(bar)
	world.add_body(hand)
	var grip = Grip.from_world(bar, hand, hand.position, hand.position, 400.0, 0.04, 0.1)
	world.add_constraint(grip)
	run_steps(world, 30)
	var torque: float = Estimator.grip_torque_on_bar(grip, world.config.fixed_timestep, Vector3.ZERO, Vector3.UP)
	check_near(torque, 0.3 * 20.0, 0.05, "r x F about the axis")


## The segment formula (chassis state plus measured relative motion) against each rider body's own world acceleration,
## sample by sample over 0.5 s. The difference is the O(dt) error of composing backward differences in a turning frame.
func test_e_segment_apparent_gravity_matches_body_motion() -> void:
	var rig := _rig()
	var e := Estimator.new()
	var l := Load.new()
	var previous: Dictionary = {}
	var worst: float = 0.0
	var squares: float = 0.0
	var samples: int = 0
	for i in 120:
		rig.world.step()
		var s = e.read(rig.bike, rig.rider)
		l.update_rider_points(rig.bike, rig.rider)
		l.estimate(s)
		if i == 0:
			check(not l.valid, "no load from one sample")
		for name in rig.rider.bodies:
			var v: Vector3 = rig.rider.bodies[name].linear_velocity
			if i >= 60:
				var truth: Vector3 = rig.bike.chassis.orientation.inverse() * (rig.world.config.gravity - (v - previous[name]) / rig.world.config.fixed_timestep)
				var error: float = (l.point(name).apparent_gravity - truth).length()
				worst = maxf(worst, error)
				squares += error * error
				samples += 1
			previous[name] = v
	var rms: float = sqrt(squares / samples)
	print("segment g_app error per sample: rms %f max %f m/s^2" % [rms, worst])
	check(l.relative_complete and l.support_valid, "complete support set")
	check(rms < 0.25 and worst < 1.0, "per-sample segment error (rms %f max %f)" % [rms, worst])
