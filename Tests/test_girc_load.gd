extends "res://Tests/sim_test_case.gd"
## GIRC Stage 1: state estimator kinematics and gravito-inertial load against closed-form motions.
## Tolerances: float32 vector arithmetic (1e-5 on values of order 10); backward differences carry an O(dt) error that is
## stated where a continuous reference is used.

const Estimator = preload("res://Simulation/Rider/girc/motorcycle_state_estimator.gd")
const State = preload("res://Simulation/Rider/girc/rider_dynamic_state.gd")
const Load = preload("res://Simulation/Rider/girc/gravito_inertial_load_estimator.gd")

const DT: float = 1.0 / 120.0
const G := Vector3(0.0, -9.81, 0.0)


## Two samples of a motion with constant world acceleration and angular acceleration, ending at (q, v, w).
func _sample(q: Quaternion, v: Vector3, w: Vector3, a: Vector3 = Vector3.ZERO, alpha: Vector3 = Vector3.ZERO) -> State:
	var e := Estimator.new()
	e.sample_motion(0.0, q, v - a * DT, w - alpha * DT, G, 0.0, 0.0)
	return e.sample_motion(DT, q, v, w, G, 0.0, 0.0)


func _load(s: State) -> Load:
	var l := Load.new()
	l.estimate(s)
	return l


func test_a_stationary() -> void:
	var l := _load(_sample(Quaternion.IDENTITY, Vector3.ZERO, Vector3.ZERO))
	check_vec3_near(l.apparent_gravity, G, 1e-5, "at rest g_app = g")
	check_near(l.vertical, 9.81, 1e-5, "vertical 1 g")
	check_near(l.longitudinal, 0.0, 1e-6, "no longitudinal")
	check_near(l.lateral, 0.0, 1e-6, "no lateral")


func test_b_acceleration_and_braking() -> void:
	for a_forward in [4.0, -8.0]:
		var a := Vector3(0.0, 0.0, -a_forward)
		var l := _load(_sample(Quaternion.IDENTITY, Vector3(0, 0, -20), Vector3.ZERO, a))
		check_near(l.longitudinal, -a_forward, 2e-4, "braking throws forwards, driving backwards")
		check_near(l.vertical, 9.81, 1e-5, "vertical unchanged")


func test_c_lateral_and_vertical_acceleration() -> void:
	var l := _load(_sample(Quaternion.IDENTITY, Vector3(0, 0, -20), Vector3.ZERO, Vector3(-5, 3, 0)))
	check_near(l.lateral, 5.0, 2e-4, "accelerating left loads to the right")
	check_near(l.vertical, 12.81, 2e-4, "upward acceleration adds load")


func test_d_coordinated_turn_loads_the_leaned_frame_vertically() -> void:
	var lean: float = atan(6.0 / 9.81)
	var q := Quaternion(Vector3.BACK, lean)  # lean left
	var s := _sample(q, q * Vector3(0, 0, -20), Vector3(0, 0.3, 0), Vector3(-6, 0, 0))
	check_near(s.roll, lean, 1e-5, "roll + left")
	var l := _load(s)
	check_near(l.lateral, 0.0, 2e-4, "no lateral load in the bike frame")
	check_near(l.vertical, 9.81 / cos(lean), 2e-4, "g / cos(lean)")


func test_e_pitch_yaw_and_axes() -> void:
	var nose_up := _sample(Quaternion(Vector3.RIGHT, 0.2), Vector3.ZERO, Vector3.ZERO)
	check_near(nose_up.pitch, 0.2, 1e-5, "pitch + nose up")
	check_near(_load(nose_up).longitudinal, -9.81 * sin(0.2), 1e-4, "gravity pulls backwards when nose up")
	var left := _sample(Quaternion(Vector3.UP, 0.5), Vector3.ZERO, Vector3.ZERO)
	check_near(left.yaw, 0.5, 1e-5, "yaw + left")


func test_f_frame_independence() -> void:
	var q := Quaternion(Vector3.UP, 1.1)
	var s := _sample(q, q * Vector3(0, 0, -15), Vector3.ZERO, q * Vector3(0, 0, 7))
	check_vec3_near(s.linear_accel, Vector3(0, 0, 7), 3e-4, "chassis axes, any heading")
	check_vec3_near(s.linear_velocity, Vector3(0, 0, -15), 1e-5, "velocity in chassis axes")
	check_near(s.forward_speed, 15.0, 1e-5, "signed speed")


func test_g_angular_and_centripetal_terms() -> void:
	var l := Load.new()
	l.add_point("head", 5.0, Vector3(0, 1, 0))
	var roll_rate := Vector3(0, 0, 2.0)
	l.estimate(_sample(Quaternion.IDENTITY, Vector3.ZERO, roll_rate))
	check_vec3_near(l.point("head").apparent_gravity, G + Vector3(0, 4, 0), 1e-5, "centripetal: outwards w^2 r")
	l = Load.new()
	l.add_point("head", 5.0, Vector3(0, 1, 0))
	l.estimate(_sample(Quaternion.IDENTITY, Vector3.ZERO, Vector3.ZERO, Vector3.ZERO, Vector3(0, 0, 3.0)))
	check_vec3_near(l.point("head").apparent_gravity, G + Vector3(3, 0, 0), 1e-4, "roll acceleration left throws the head right")
	check_vec3_near(l.tangential, Vector3(3, 0, 0), 1e-4, "tangential part")
	check(not l.support_valid and is_nan(l.support_force.x), "unknown coverage: no support figure")
	l.expected_mass = 10.0
	l.estimate(_sample(Quaternion.IDENTITY, Vector3.ZERO, Vector3.ZERO, Vector3.ZERO, Vector3(0, 0, 3.0)))
	check(not l.support_valid, "half covered")
	check_near(l.coverage, 0.5, 1e-6, "coverage")
	l.expected_mass = 5.0
	l.estimate(_sample(Quaternion.IDENTITY, Vector3.ZERO, Vector3.ZERO, Vector3.ZERO, Vector3(0, 0, 3.0)))
	check(l.support_valid, "fully covered")
	var empty := _load(_sample(Quaternion.IDENTITY, Vector3.ZERO, Vector3.ZERO))
	check(is_nan(empty.support_force.y), "no points is not zero force")
	check_vec3_near(l.support_force, -(G + Vector3(3, 0, 0)) * 5.0, 1e-3, "support demand")
	check_vec3_near(l.support_moment, Vector3(0, 1, 0).cross(l.support_force), 1e-3, "support moment")


## The full equation (with Coriolis and relative terms) against the second difference of an analytic world trajectory.
## Frame: spin w about a fixed world axis; point r(t) = r0 + u t + 0.5 b t^2 in the frame.
func test_h_moving_point_matches_world_trajectory() -> void:
	var w := Vector3(0.7, -1.3, 0.9)
	var r0 := Vector3(0.2, 0.8, -0.3)
	var u := Vector3(0.4, -0.2, 0.1)
	var b := Vector3(-0.5, 0.3, 0.6)
	var h: float = 1.0e-2
	var world := func(t: float) -> Vector3:
		return Quaternion(w.normalized(), w.length() * t) * (r0 + u * t + 0.5 * b * t * t)
	var numeric: Vector3 = (world.call(h) - 2.0 * world.call(0.0) + world.call(-h)) / (h * h)
	var formula: Vector3 = Load.point_acceleration(Vector3.ZERO, Vector3.ZERO, w, r0, u, b)
	check_vec3_near(formula, numeric, 5e-3, "rigid + Coriolis + relative (float32 second difference)")


func test_i_combined_and_rates() -> void:
	var e := Estimator.new()
	var l := Load.new()
	var v := Vector3(0, 0, -20)
	for i in 3:
		l.estimate(e.sample_motion(i * DT, Quaternion.IDENTITY, v, Vector3.ZERO, G, 0.0, 0.0))
		v += Vector3(-4.0, 0.0, 6.0 * i) * DT  # braking ramp while turning left
	check_near(l.lateral, 4.0, 3e-4, "cornering part")
	check_near(l.longitudinal, 6.0, 3e-4, "braking part")
	check(l.rate_valid, "rate available")
	check_near(l.vector_rate.z, -6.0 / DT, 0.05, "braking transient rate")


func test_j_missing_and_invalid() -> void:
	var fresh := State.new()
	check(not fresh.is_valid("linear_accel") and is_nan(fresh.linear_accel.x), "unavailable is NAN, not zero")
	var e := Estimator.new()
	var first := e.sample_motion(0.0, Quaternion.IDENTITY, Vector3.ZERO, Vector3.ZERO, G)
	check(not first.is_valid("linear_accel"), "no acceleration from one sample")
	check(not first.is_valid("steering_angle"), "unprovided steering invalid")
	check(not _load(first).valid, "load invalid without acceleration")
	var gap := e.sample_motion(1.0, Quaternion.IDENTITY, Vector3.ONE, Vector3.ZERO, G)
	check(not gap.is_valid("linear_accel"), "a long gap is not differenced")
	var bad := e.sample_motion(1.0 + DT, Quaternion.IDENTITY, Vector3(NAN, 0, 0), Vector3.ZERO, G)
	check(not bad.is_valid("linear_velocity"), "non-finite input invalidates")
	for field in State.FIELDS:
		check(field in fresh and State.FIELDS[field].size() == 4, "documented field " + field)
		check(not (field in ["throttle", "brake", "steering"]), "no player commands")


func test_k_repeat_and_filter() -> void:
	var e := Estimator.new()
	e.sample_motion(0.0, Quaternion.IDENTITY, Vector3.ZERO, Vector3.ZERO, G)
	e.sample_motion(DT, Quaternion.IDENTITY, Vector3(DT, 0, 0), Vector3.ZERO, G)
	var again := e.sample_motion(DT, Quaternion.IDENTITY, Vector3(9, 0, 0), Vector3.ZERO, G)
	check_near(again.linear_accel.x, 1.0, 1e-5, "same time: unchanged")
	e.accel_filter_tau = 0.1
	var next := e.sample_motion(2.0 * DT, Quaternion.IDENTITY, Vector3(12.0 * DT, 0, 0), Vector3.ZERO, G)
	check_near(next.linear_accel.x, 1.0 + 10.0 * (1.0 - exp(-DT / 0.1)), 2e-4, "first-order filter")
	check_near(next.accel_delay, 0.5 * DT + 0.1, 1e-6, "documented latency")
