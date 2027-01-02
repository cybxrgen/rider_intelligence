extends "res://Tests/sim_test_case.gd"
## Stage 4A lateral observability: frames and signs, contact sourcing, mass bookkeeping, and that observing changes nothing.

const Obs = preload("res://Simulation/Rider/girc/rider_lateral_observer.gd")
const Rig = preload("res://Tests/prediction_rig.gd")
const Source = preload("res://Simulation/Rider/girc/rider_pose_source.gd")

const Q := Quaternion(0.0, 0.0, 0.0, 1.0)


func test_a_seat_coordinates_and_signs() -> void:
	var origin := Vector3(0, 0.23, -0.065)
	check_vec3_near(Obs.seat_coordinates(Vector3.ZERO, Q, origin, Vector3(0.1, 0.33, -0.065)), Vector3(0.1, 0.1, 0), 1e-6, "+x right")
	var turned := Quaternion(Vector3.UP, 2.0) * Quaternion(Vector3.BACK, 0.7) * Quaternion(Vector3.RIGHT, 0.2)
	var shift := Vector3(30, 2, -11)
	var local := Vector3(-0.12, 0.31, 0.2)
	check_vec3_near(Obs.seat_coordinates(shift, turned, origin, shift + turned * local), local - origin, 1e-5,
		"independent of world placement")


func test_b_relative_velocity_removes_translation_and_rotation() -> void:
	var q := Quaternion(Vector3.UP, 1.1) * Quaternion(Vector3.BACK, 0.6)
	var x := Vector3(5, 1, -3)
	var v := Vector3(2, 0, -20)
	var w := q * Vector3(0.1, 0.4, 2.0)
	var p: Vector3 = x + q * Vector3(0.05, 0.5, 0.1)
	var carried: Vector3 = v + w.cross(p - x)
	check_vec3_near(Obs.seat_velocity(x, q, v, w, p, carried), Vector3.ZERO, 1e-5, "moving with the seat is zero")
	check_vec3_near(Obs.seat_velocity(x, q, v, w, p, carried + q * Vector3(0.3, 0, 0)), Vector3(0.3, 0, 0), 1e-5, "sliding right")


func test_c_roll_angles() -> void:
	for roll in [-1.4, -0.3, 0.0, 0.8, 1.4]:
		var q := Quaternion(Vector3.UP, 3.0) * Quaternion(Vector3.BACK, roll)
		check_near(Obs.horizon_roll(q * Vector3.RIGHT), roll, 1e-5, "horizon roll %s, any heading" % roll)
		check_near(Obs.chassis_roll(Quaternion(Vector3.BACK, roll) * Vector3.RIGHT), roll, 1e-5, "chassis roll")
	check_near(Obs.chassis_roll(Quaternion(Vector3.BACK, 3.13) * Vector3.RIGHT), 3.13, 1e-4, "near the wrap")
	check(is_nan(Obs.horizon_roll(Vector3.UP)), "undefined is NAN")


func test_d_built_rider_neutral_and_mass() -> void:
	var rig = Rig.new(0.0, 0)
	var o := Obs.new(rig.rider)
	var s: Dictionary = o.sample(rig.bike, rig.rider)
	check_near(o.half_width, 0.18, 1e-6, "region from the chassis box")
	check_near(s.pelvis_dx, 0.0, 1e-6, "seated reference")
	check_near(s.torso_chassis_roll, 0.0, 1e-5, "torso level in the built pose")
	check(s.pelvis_over_seat and s.seat_spheres_over_face == 2, "on the seat")
	check(s.support_state == "UNKNOWN" and is_nan(s.seat_normal_n) and is_nan(s.lat_accel_left), "nothing solved: NAN, not zero")
	# Move the pelvis 0.12 m to the right: one sphere leaves the face; the COM moves by the pelvis' mass share only.
	var pelvis = rig.rider.bodies.pelvis
	pelvis.position += rig.bike.chassis.orientation * Vector3(0.12, 0, 0)
	var moved: Dictionary = Obs.new(null).sample(rig.bike, rig.rider)
	check(not moved.has("pelvis_x"), "no reference: rider fields absent")
	o._last_time = NAN
	s = o.sample(rig.bike, rig.rider)
	check_near(s.pelvis_dx, 0.12, 1e-5, "displacement")
	check_near(s.margin_right, 0.06, 1e-4, "margin")
	check(s.seat_spheres_over_face == 1, "one sphere beyond the edge")
	var total := 0.0
	for body in rig.rider.bodies.values():
		total += body.mass
	check_near(s.com_dx, 0.12 * pelvis.mass / total, 1e-5, "rider COM from segment masses")
	check_near(s.com_dx_pelvis + s.com_dx_trunk + s.com_dx_arms + s.com_dx_legs, s.com_dx, 1e-5, "parts add up")


func test_e_contact_comes_from_the_solver_not_from_distance() -> void:
	var rig = Rig.new(0.0, 0)
	var o := Obs.new(rig.rider)
	for i in 60:
		rig.world.step()
	var s: Dictionary = o.sample(rig.bike, rig.rider)
	var solver := 0.0
	for c in rig.rider.contacts:
		if c.collider_name == "chassis" and c.segment_name == "pelvis" and c.contact_active:
			solver += c.normal_impulse() / rig.world.config.fixed_timestep
	check(s.support_state == "PELVIS_LOADED" and solver > 50.0, "seated: loaded (%f N)" % solver)
	check_near(s.seat_normal_n, solver, 1e-3, "newtons from the impulses")
	check(s.seat_friction_use <= 1.0001, "inside the friction cone")
	# Same geometry, contacts switched off: close to the seat but no support.
	for c in rig.rider.contacts:
		if c.collider_name == "chassis" and c.segment_name == "pelvis":
			c.contact_active = false
	o._last_time = NAN
	s = o.sample(rig.bike, rig.rider)
	check(s.pelvis_over_seat and s.seat_normal_n == 0.0 and s.support_state != "PELVIS_LOADED", "proximity is not contact")


func test_f_recording_changes_nothing() -> void:
	for mode in [Source.Mode.LEGACY, Source.Mode.GIRC_LIVE]:
		var worlds: Array = []
		var rows := 0
		for record in [false, true]:
			var rig = Rig.new(12.0)
			var source = Source.install(rig.rider)
			source.set_mode(mode)
			source.recording = record
			for i in 240:
				rig.bike.controls.set_inputs(0.1, 0.0, 0.5 if i > 60 else 0.0)
				rig.world.step()
			worlds.append(rig.world)
			if record:
				rows = source.rows.size()
				var row: Dictionary = source.rows.back()
				check(row.has("lat_pelvis_x") and row.has("lat_seat_normal_n") and row.lat_time == row.time, "same-step lateral columns")
		check(rows == 240, "one row per step")
		for i in worlds[0].bodies.size():
			var a = worlds[0].bodies[i]
			var b = worlds[1].bodies[i]
			check(a.position == b.position and a.orientation == b.orientation and a.linear_velocity == b.linear_velocity
				and a.angular_velocity == b.angular_velocity, "bit-identical body %d" % i)
