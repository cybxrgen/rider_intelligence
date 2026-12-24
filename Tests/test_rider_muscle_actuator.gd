extends "res://Tests/sim_test_case.gd"
## M3 Stage 3A: the experimental antagonistic elbow muscle pair (RiderMuscleActuator, RiderMuscle, RiderMuscleConfig). Groups: A geometry, moment arms and
## force mechanics; B activation dynamics and bounded recruitment; C contract, controller integration and validation; D the activation does not advance through
## an aborted step; E physical tracking and stability against the PD elbow. Deterministic. Tolerances are stated at each check; the numeric bounds of group E
## are measured values with the margin noted (Documentation/ARCHITECTURE.md, "M3 Stage 3A"). The free prototype motorcycle topples after ~3 s: runs stay at 2.4 s.

const MotorcyclePrototype = preload("res://Simulation/Motorcycle/motorcycle_prototype.gd")
const MotorcycleBuilder = preload("res://Simulation/Motorcycle/motorcycle_builder.gd")
const RiderBuilder = preload("res://Simulation/Rider/rider_builder.gd")
const RiderSpec = preload("res://Simulation/Rider/rider_spec.gd")
const RiderController = preload("res://Simulation/Rider/rider_controller.gd")
const RiderActuator = preload("res://Simulation/Rider/rider_actuator.gd")
const RiderJointActuator = preload("res://Simulation/Rider/rider_joint_actuator.gd")
const RiderActuatorConfig = preload("res://Simulation/Rider/rider_actuator_config.gd")
const RiderMuscleActuator = preload("res://Simulation/Rider/rider_muscle_actuator.gd")
const RiderMuscle = preload("res://Simulation/Rider/rider_muscle.gd")
const RiderMuscleConfig = preload("res://Simulation/Rider/rider_muscle_config.gd")

const MuscleRig = preload("res://Tests/muscle_rig.gd")
const DT: float = 1.0 / 120.0


## Writes a non-finite torque into a body's accumulator while armed (a numerical fault injected AFTER the rider controller ran: it is registered later).
class NanTorqueProvider extends "res://Simulation/Core/sim_force_provider.gd":
	var body = null
	var armed: bool = false

	func involved_bodies() -> Array:
		return [body]

	func apply_forces(_dt: float, _config) -> void:
		if armed:
			body.torque_accumulator = Vector3(NAN, 0.0, 0.0)


# --- Rigs ---

## `expect_build`: every test that needs the rider asserts that it was built, so a fixture failure can never leave a test with zero checks.
func _rig(muscle: bool, mutate: Callable = Callable(), expect_build: bool = true) -> Dictionary:
	var world: SimWorld = SimWorld.new()
	var bike = MotorcycleBuilder.build(MotorcyclePrototype.config_with_patches(), world)
	var cfg = RiderActuatorConfig.new()
	cfg.experimental_muscle_elbow_r = muscle
	if mutate.is_valid():
		mutate.call(cfg)
	var spec: RiderSpec = RiderSpec.new()
	spec.steering_pose = false  # actuator-layer fixture: this test commands the joint targets itself
	spec.actuator_config = cfg
	var before: int = world.force_providers.size()
	var rider = RiderBuilder.build(bike, spec)
	var controller = rider.controller if rider != null else null
	if expect_build:
		check(rider != null and controller != null and controller.actuators.has("elbow_r"), "the rider builds (muscle option %s)" % muscle)
	return {"world": world, "bike": bike, "rider": rider, "controller": controller, "providers_before": before, "config": cfg,
		"actuator": controller.actuators["elbow_r"] if controller != null else null}


## Places the forearm kinematically at hinge angle `theta` (a test fixture; the actuator never does this) and refreshes the muscle geometry.
func _place(rig: Dictionary, theta: float) -> void:
	var joint = rig.rider.joints["elbow_r"]
	var pivot: Vector3 = joint.world_anchor_a()
	var axis: Vector3 = joint.world_axis_a()
	var delta: float = theta - joint.angle()
	var q: Quaternion = Quaternion(axis, delta)
	var fore = rig.rider.bodies["forearm_r"]
	fore.position = pivot + q * (fore.position - pivot)
	fore.orientation = (q * fore.orientation).normalized()
	rig.actuator._update_geometry()


func _supported_thetas(rig: Dictionary, count: int) -> Array:
	var joint = rig.rider.joints["elbow_r"]
	var lo: float = rig.actuator.limit_target_angle(-100.0)
	var hi: float = 0.8  # supported range: up to 0.8 rad of flexion beyond the build pose (about 1.77 rad = 101 degrees of elbow flexion)
	var list: Array = []
	for k in count + 1:
		list.append(lo + (hi - lo) * k / count)
	return list


func _bodies_snapshot(rig: Dictionary) -> Array:
	var list: Array = []
	for b in rig.rider.bodies.values():
		list.append([b.position, b.orientation, b.linear_velocity, b.angular_velocity])
	return list


func _count_controllers(world: SimWorld) -> int:
	var n: int = 0
	for p in world.force_providers:
		if p is RiderController:
			n += 1
	return n


# =====================================================================================================================================
# A. Geometry, moment arms, force mechanics
# =====================================================================================================================================

func test_a1_paths_are_finite_and_the_moment_arms_have_the_right_signs() -> void:
	var rig: Dictionary = _rig(true)
	var a = rig.actuator
	check(a is RiderMuscleActuator, "elbow_r is the muscle actuator")
	for m in [a.flexor, a.extensor]:
		check(is_finite(m.length) and m.length > 0.1 and m.length < 0.4, "%s path length is finite and plausible at the build pose (%.4f m)" % [m.muscle_name, m.length])
		check(m.geometry_ok and is_finite(m.moment_arm), "%s geometry is valid at the build pose" % m.muscle_name)
		check(m.origin_body == rig.rider.bodies["upper_arm_r"] and m.insertion_body == rig.rider.bodies["forearm_r"], "%s spans upper_arm_r (origin) and forearm_r (insertion)" % m.muscle_name)
	check(a.flexor.moment_arm >= 0.03, "flexor moment arm is positive: +%.4f m at the build pose" % a.flexor.moment_arm)
	check(a.extensor.moment_arm <= -0.03, "extensor moment arm is negative: %.4f m at the build pose" % a.extensor.moment_arm)
	# Sweep the supported range: the signs hold everywhere and no muscle is ever switched off inside it.
	for theta in _supported_thetas(rig, 12):
		_place(rig, theta)
		check(a.flexor.geometry_ok and a.flexor.moment_arm >= a.min_moment_arm, "flexor valid, positive arm %+.4f at theta %+.2f" % [a.flexor.moment_arm, theta])
		check(a.extensor.geometry_ok and a.extensor.moment_arm <= -a.min_moment_arm, "extensor valid, negative arm %+.4f at theta %+.2f" % [a.extensor.moment_arm, theta])
		check(a.flexor.torque_capacity > 0.0 and a.extensor.torque_capacity < 0.0, "torque capacities have the signs flexion (+) / extension (-) at theta %+.2f" % theta)


func test_a2_moment_arms_match_a_finite_difference_of_the_path_length() -> void:
	# moment_arm = -dL/d(angle). Central difference with h = 2e-3 rad: truncation ~1e-6 m, float32 position round-off / (2h) ~ 5e-6 m; tolerance 1e-4 m.
	var rig: Dictionary = _rig(true)
	var a = rig.actuator
	var h: float = 2.0e-3
	for theta in _supported_thetas(rig, 8):
		for m in [a.flexor, a.extensor]:
			_place(rig, theta + h)
			var plus: float = m.length
			_place(rig, theta - h)
			var minus: float = m.length
			_place(rig, theta)
			check_near(m.moment_arm, -(plus - minus) / (2.0 * h), 1.0e-4, "%s analytic arm %+.5f against finite difference at theta %+.2f" % [m.muscle_name, m.moment_arm, theta])


func test_a3_the_force_curves_are_finite_bounded_and_have_the_documented_shape() -> void:
	var width: float = 0.5
	var ecc: float = 1.5
	check_near(RiderMuscle.force_length_curve(1.0, width), 1.0, 1.0e-12, "f_L peaks at the optimal length with value 1")
	for l in [0.4, 0.7, 0.9, 1.1, 1.3, 1.8]:
		var f: float = RiderMuscle.force_length_curve(l, width)
		check(f > 0.0 and f < 1.0 and is_finite(f), "f_L(%.1f) = %.4f in (0, 1)" % [l, f])
		check_near(RiderMuscle.force_length_curve(2.0 - l, width), f, 1.0e-12, "f_L is symmetric about the optimal length (%.1f)" % l)
	check(RiderMuscle.force_length_curve(0.8, width) > RiderMuscle.force_length_curve(0.6, width) and RiderMuscle.force_length_curve(1.2, width) > RiderMuscle.force_length_curve(1.4, width), "f_L falls away smoothly on both sides")
	# Force-velocity: x = L_dot / (L_opt v_max); shortening is negative.
	check(RiderMuscle.force_velocity_curve(0.0, ecc) == 1.0, "f_V(0) = 1")
	check(RiderMuscle.force_velocity_curve(-1.0, ecc) == 0.0 and RiderMuscle.force_velocity_curve(-7.0, ecc) == 0.0, "no force at or beyond the maximum shortening speed")
	var previous: float = -1.0
	for k in 600:
		var x: float = -1.5 + 0.02 * k  # -1.5 .. 10.5
		var f: float = RiderMuscle.force_velocity_curve(x, ecc)
		if k % 100 == 0:
			check(is_finite(f) and f >= 0.0 and f <= ecc, "f_V(%.2f) = %.4f within [0, %s]" % [x, f, ecc])
		if not (is_finite(f) and f >= 0.0 and f <= ecc):
			check(false, "f_V out of bounds at x = %s: %s" % [x, f])
			break
		if f < previous - 1.0e-12:
			check(false, "f_V decreased at x = %s" % x)
			break
		previous = f
	check(previous <= ecc and previous > 1.0, "f_V is non-decreasing in x over [-1.5, 10.5] and ends below the bound (%.4f)" % previous)
	check(RiderMuscle.force_velocity_curve(-0.5, ecc) < 0.25 and RiderMuscle.force_velocity_curve(-0.1, ecc) < 1.0, "fast shortening reduces the force strongly")
	check(RiderMuscle.force_velocity_curve(1.0e9, ecc) <= ecc and RiderMuscle.force_velocity_curve(1.0e9, ecc) > ecc - 1.0e-6, "lengthening approaches but never exceeds the eccentric bound %s" % ecc)
	check(RiderMuscle.force_velocity_curve(1.0, ecc) > 1.0 and RiderMuscle.force_velocity_curve(1.0, 1.0) == 1.0, "the eccentric bound raises the force; a factor of 1 means no rise")


func _flexion_command(rig: Dictionary, sign_value: float) -> void:
	var a = rig.actuator
	a.set_target_angle(a.limit_target_angle(0.6 * sign_value))


func test_a4_endpoint_forces_are_equal_opposite_applied_at_the_attachments_and_move_nothing_directly() -> void:
	for sign_value in [1.0, -1.0]:
		var rig: Dictionary = _rig(true)
		var a = rig.actuator
		var upper = rig.rider.bodies["upper_arm_r"]
		var fore = rig.rider.bodies["forearm_r"]
		_flexion_command(rig, sign_value)
		var active = a.flexor if sign_value > 0.0 else a.extensor
		var idle = a.extensor if sign_value > 0.0 else a.flexor
		var before: Array = _bodies_snapshot(rig)
		var label: String = "request %+d" % int(sign_value)
		check(a.apply(DT), "apply() succeeds (%s)" % label)
		check(active.tension > 1.0 and idle.tension == 0.0, "only the %s pulls: %.1f N against %.1f N (%s)" % [active.muscle_name, active.tension, idle.tension, label])
		var u: Vector3 = active.direction
		var f: Vector3 = u * active.tension
		check_vec3_near(upper.position + upper.orientation * active.origin_local, active.origin_world, 1.0e-6, "origin world point from the local attachment (%s)" % label)
		check_vec3_near(fore.position + fore.orientation * active.insertion_local, active.insertion_world, 1.0e-6, "insertion world point from the local attachment (%s)" % label)
		check_vec3_near(upper.force_accumulator, f, 1.0e-3, "+u F on the origin body (%s)" % label)
		check_vec3_near(fore.force_accumulator, -f, 1.0e-3, "-u F on the insertion body (%s)" % label)
		check(upper.force_accumulator + fore.force_accumulator == Vector3.ZERO, "the two endpoint forces are exactly equal and opposite (%s)" % label)
		check_vec3_near(upper.torque_accumulator, (active.origin_world - upper.position).cross(f), 1.0e-3, "moment about the upper arm COM is r x F at the origin (%s)" % label)
		check_vec3_near(fore.torque_accumulator, (active.insertion_world - fore.position).cross(-f), 1.0e-3, "moment about the forearm COM is r x F at the insertion (%s)" % label)
		# The moment of the insertion force about the hinge pivot, along the hinge axis, is r_i F: positive flexes, negative extends.
		var joint = rig.rider.joints["elbow_r"]
		var about_pivot: float = joint.world_axis_a().dot((active.insertion_world - joint.world_anchor_a()).cross(-f))
		check_near(about_pivot, active.moment_arm * active.tension, 1.0e-2, "elbow-axis moment of the insertion force = moment_arm * tension (%.3f N m, %s)" % [about_pivot, label])
		check(about_pivot * sign_value > 0.0, "the moment flexes for the flexor and extends for the extensor (%s)" % label)
		check_near(a.generalized_torque, about_pivot, 1.0e-2, "generalized_torque reports the same torque (%s)" % label)
		# Not a joint torque, and nothing was moved directly.
		check(a.torque == Vector3.ZERO and a.torque_magnitude == 0.0 and a.diagnostic()["applied_joint_torque"] == 0.0, "no joint torque is reported or applied (%s)" % label)
		var after: Array = _bodies_snapshot(rig)
		check(before == after, "no body pose, orientation or velocity was modified by the actuator (%s)" % label)


# =====================================================================================================================================
# B. Activation dynamics and recruitment
# =====================================================================================================================================

func test_b1_activation_follows_the_exact_first_order_response() -> void:
	var tau_up: float = 0.015
	var tau_down: float = 0.05
	var a: float = 0.0
	var previous: float = 0.0
	for k in 120:
		a = RiderMuscle.next_activation(a, 1.0, DT, tau_up, tau_down)
		if k < 3:
			check(a > previous and a < 1.0, "rise step %d: %.5f is between the last value and the command" % [k, a])
		elif not (a >= previous and a <= 1.0):
			check(false, "monotone and bounded at step %d" % k)
		previous = a
		if k % 30 == 0:
			check_near(a, 1.0 - exp(-(k + 1) * DT / tau_up), 1.0e-12, "closed form after %d steps" % (k + 1))
	check_near(RiderMuscle.next_activation(0.0, 1.0, DT, tau_up, tau_down), 1.0 - exp(-DT / tau_up), 1.0e-12, "the first step moves 1 - exp(-dt / tau) of the way: it does not jump to the command")
	check(RiderMuscle.next_activation(0.0, 1.0, DT, tau_up, tau_down) < 0.5, "and is far from the command after one 8.3 ms step (tau 15 ms)")
	# Time constants: 63.2 % of the way after tau (rise, fall).
	var t_rise: float = 0.0
	var x: float = 0.0
	while x < 1.0 - exp(-1.0):
		x = RiderMuscle.next_activation(x, 1.0, DT, tau_up, tau_down)
		t_rise += DT
	check(absf(t_rise - tau_up) <= DT, "the rise reaches 63.2 %% in about tau_activation (%.4f s, tau %.3f s, within one step)" % [t_rise, tau_up])
	var t_fall: float = 0.0
	x = 1.0
	while x > exp(-1.0):
		x = RiderMuscle.next_activation(x, 0.0, DT, tau_up, tau_down)
		t_fall += DT
	check(absf(t_fall - tau_down) <= DT, "the fall reaches 36.8 %% in about tau_deactivation (%.4f s, tau %.3f s, within one step)" % [t_fall, tau_down])
	check(t_fall > 2.5 * t_rise, "deactivation is slower than activation, as configured")
	# Exactness: two half steps equal one step (no timestep sensitivity), and any dt stays bounded.
	for dt in [DT, DT / 2.0, 0.05, 1.0, 1.0e4]:
		var one: float = RiderMuscle.next_activation(0.3, 0.9, dt, tau_up, tau_down)
		var two: float = RiderMuscle.next_activation(RiderMuscle.next_activation(0.3, 0.9, dt / 2.0, tau_up, tau_down), 0.9, dt / 2.0, tau_up, tau_down)
		check(one >= 0.3 and one <= 0.9 and is_finite(one), "dt %s: a convex combination of the activation and the command" % dt)
		check_near(one, two, 1.0e-12, "dt %s: two half steps equal one step" % dt)
	for u in [-5.0, 0.0, 0.4, 1.0, 7.0]:
		var bounded: float = RiderMuscle.next_activation(0.5, u, DT, tau_up, tau_down)
		check(bounded >= 0.0 and bounded <= 1.0, "command %s is clamped into [0, 1]: %.4f" % [u, bounded])


func _objective(af: float, ae: float, tau: float, kf: float, ke: float, lam: float) -> float:
	var d: float = af * kf + ae * ke - tau
	return d * d + lam * (af * af + ae * ae)


func test_b2_recruitment_is_the_bounded_minimiser() -> void:
	var cases: Array = [[10.0, 40.0, -35.0, 0.25], [-10.0, 40.0, -35.0, 0.25], [30.0, 40.0, -35.0, 0.25], [-30.0, 40.0, -35.0, 0.25], [45.0, 40.0, -35.0, 0.25], [-45.0, 40.0, -35.0, 0.25],
		[5.0, 40.0, -35.0, 400.0], [-5.0, 12.0, -8.0, 1.0], [20.0, 0.0, -35.0, 0.25], [-20.0, 40.0, 0.0, 0.25], [20.0, 0.0, 0.0, 0.25], [0.0, 40.0, -35.0, 0.25], [1000.0, 40.0, -35.0, 0.25]]
	for c in cases:
		var tau: float = c[0]
		var kf: float = c[1]
		var ke: float = c[2]
		var lam: float = c[3]
		var r: Vector2 = RiderMuscleActuator.recruit(tau, kf, ke, lam)
		check(r.x >= 0.0 and r.x <= 1.0 and r.y >= 0.0 and r.y <= 1.0, "bounds respected for %s: %s" % [c, r])
		var ours: float = _objective(r.x, r.y, tau, kf, ke, lam)
		var grid_min: float = INF
		for i in 101:
			for j in 101:
				grid_min = minf(grid_min, _objective(i / 100.0, j / 100.0, tau, kf, ke, lam))
		check(ours <= grid_min + 1.0e-9, "no point of a 101 x 101 grid beats the recruited commands for %s (%.6f against %.6f)" % [c, ours, grid_min])
		check(not (r.x > 1.0e-9 and r.y > 1.0e-9), "never both muscles at once (no co-contraction) for %s" % [c])
	check(RiderMuscleActuator.recruit(10.0, 40.0, -35.0, 0.25).x > 0.0 and RiderMuscleActuator.recruit(10.0, 40.0, -35.0, 0.25).y == 0.0, "a positive request recruits the flexor only")
	check(RiderMuscleActuator.recruit(-10.0, 40.0, -35.0, 0.25).y > 0.0 and RiderMuscleActuator.recruit(-10.0, 40.0, -35.0, 0.25).x == 0.0, "a negative request recruits the extensor only")
	check(RiderMuscleActuator.recruit(1000.0, 40.0, -35.0, 0.25) == Vector2(1.0, 0.0) and RiderMuscleActuator.recruit(-1000.0, 40.0, -35.0, 0.25) == Vector2(0.0, 1.0), "an excessive request saturates the right muscle at its upper bound")
	check(RiderMuscleActuator.recruit(20.0, 0.0, -35.0, 0.25) == Vector2.ZERO, "a positive request with no flexor capacity recruits nothing (the extensor cannot flex)")
	check(RiderMuscleActuator.recruit(0.0, 40.0, -35.0, 0.25) == Vector2.ZERO, "a zero request recruits nothing")


func test_b3_the_regularisation_weight_has_the_documented_effect() -> void:
	# Unsaturated positive request: only the flexor, a_f = tau k / (k^2 + lambda), steady torque tau k^2 / (k^2 + lambda).
	var tau: float = 10.0
	var k: float = 40.0
	var previous: float = 2.0
	for lam in [0.0001, 0.25, 4.0, 100.0, 1600.0, 16000.0]:
		var r: Vector2 = RiderMuscleActuator.recruit(tau, k, -35.0, lam)
		# recruit() returns a Vector2 (float32 components, allocation-free): relative tolerance 1e-6.
		check_near(r.x, tau * k / (k * k + lam), 1.0e-6 * r.x, "a_f = tau k / (k^2 + lambda) for lambda = %s" % lam)
		check_near(r.x * k, tau * k * k / (k * k + lam), 1.0e-5 * tau, "steady torque tau k^2 / (k^2 + lambda) for lambda = %s" % lam)
		check(r.x < previous, "a larger lambda recruits less (%s)" % lam)
		previous = r.x
	check_near(RiderMuscleActuator.recruit(tau, k, -35.0, k * k).x * k, 0.5 * tau, 1.0e-5 * tau, "lambda = k^2 delivers half of the request (float32)")
	check(absf(RiderMuscleActuator.recruit(tau, k, -35.0, 0.25).x * k - tau) < 0.001 * tau, "the default lambda 0.25 costs less than 0.1 % of an unsaturated request")
	# No co-contraction anywhere on a grid of requests and capacities.
	var both: int = 0
	for ti in 41:
		for ki in 5:
			var r2: Vector2 = RiderMuscleActuator.recruit(-60.0 + 3.0 * ti, 5.0 + 10.0 * ki, -(5.0 + 10.0 * ((ki + 2) % 5)), 0.25)
			if r2.x > 1.0e-9 and r2.y > 1.0e-9:
				both += 1
	check(both == 0, "no (request, capacity) pair co-contracts (%d of 205)" % both)


func test_b4_the_actuator_recruits_the_right_muscle_and_reports_commands_and_activations_separately() -> void:
	for sign_value in [1.0, -1.0]:
		var rig: Dictionary = _rig(true)
		var a = rig.actuator
		a.set_target_angle(a.limit_target_angle(0.15 * sign_value))
		check(a.apply(DT), "apply")
		var active = a.flexor if sign_value > 0.0 else a.extensor
		var idle = a.extensor if sign_value > 0.0 else a.flexor
		var label: String = "request %+d" % int(sign_value)
		check(active.command > 0.0 and idle.command == 0.0, "%s: command only on the %s (%.3f / %.3f)" % [label, active.muscle_name, active.command, idle.command])
		check(active.activation > 0.0 and active.activation < active.command and idle.activation == 0.0, "%s: the actual activation (%.4f) follows the command (%.4f) smoothly, it does not jump" % [label, active.activation, active.command])
		check(a.desired_torque * sign_value > 0.0 and absf(a.desired_torque) < a.max_torque, "%s: desired torque %.2f N m reported as a request" % [label, a.desired_torque])
		check(absf(a.generalized_torque) < absf(a.commanded_torque) and a.generalized_torque * sign_value > 0.0, "%s: the achieved torque %.2f N m lags the commanded %.2f N m and is not reported as achieved already" % [label, a.generalized_torque, a.commanded_torque])
		check(not a.saturated, "%s: a moderate request is not saturated" % label)
		for k in 40:
			a.apply(DT)
		check(active.activation <= 1.0 and active.activation >= 0.0 and absf(a.generalized_torque - a.desired_torque) < 0.5, "%s: after 40 steps the torque has developed: %.2f of %.2f N m" % [label, a.generalized_torque, a.desired_torque])


func test_b5_saturation_is_reported_for_clamped_and_for_unreachable_requests() -> void:
	var rig: Dictionary = _rig(true)
	var a = rig.actuator
	# (1) The raw request exceeds the torque limit: clamped to it, saturated.
	a.set_target_angle(a.limit_target_angle(1.0))
	a.kp = 1.0e5
	check(a.apply(DT) and a.request_clamped and a.saturated, "a request above max_torque is flagged and the run saturated")
	check_near(a.desired_torque, a.max_torque, 1.0e-9, "the desired torque is the limit")
	# (2) Within the torque limit but beyond the muscle capacity: the activation bound prevents it.
	var rig2: Dictionary = _rig(true)
	var b = rig2.actuator
	b.max_torque = 1000.0
	b.set_target_angle(b.limit_target_angle(1.0))
	b.kp = 500.0  # a 500 N m request: below the raised 1000 N m limit, far above the muscle capacity
	for k in 5:
		b.apply(DT)
	check(not b.request_clamped and b.desired_torque > 100.0, "the request %.0f N m is below the raised limit" % b.desired_torque)
	check(b.flexor.command == 1.0 and b.commanded_torque < b.desired_torque - 1.0 and b.saturated, "but the flexor is at its bound and the capacity (%.1f N m) falls short: saturated" % b.commanded_torque)
	check(b.generalized_torque <= b.flexor.torque_capacity + 1.0e-6, "the achieved torque never exceeds the capacity")
	# (3) Not saturated for a request the muscles can meet.
	var rig3: Dictionary = _rig(true)
	var c = rig3.actuator
	c.set_target_angle(c.limit_target_angle(0.1))
	c.apply(DT)
	check(not c.saturated, "a small request is not saturated")


func test_b6_a_degenerate_geometry_switches_the_muscle_off_and_never_reverses_the_torque() -> void:
	var rig: Dictionary = _rig(true)
	var a = rig.actuator
	var joint = rig.rider.joints["elbow_r"]
	# Beyond the supported range the straight-line paths cross the joint axis and the moment arms change sign.
	var found_off: bool = false
	for theta in [1.0, 1.2, 1.35, 1.45]:
		_place(rig, theta)
		for m in [a.flexor, a.extensor]:
			if not m.geometry_ok:
				found_off = true
				check(m.capacity == 0.0 and m.torque_capacity == 0.0, "%s is off at theta %.2f: zero capacity" % [m.muscle_name, theta])
			else:
				check(m.moment_arm * m.expected_sign >= a.min_moment_arm, "%s is on at theta %.2f only with the right sign" % [m.muscle_name, theta])
	check(found_off, "the degenerate range is reached (a muscle is switched off near the hinge's upper limit)")
	# Actuator level at the extreme: a request to flex must never give an extending torque, and the condition is visible.
	_place(rig, 1.45)
	a.world_step = -1
	a.set_target_angle(1.45)
	a.target_velocity = 0.0
	for sign_value in [1.0, -1.0]:
		var faults: int = a.flexor.geometry_fault_count + a.extensor.geometry_fault_count
		a.set_target_angle(1.45 if sign_value > 0.0 else -0.9)
		for k in 6:
			a.apply(DT)
			check(a.generalized_torque * sign_value >= -1.0e-9, "request %+d never produces the opposite torque (%.3f N m)" % [int(sign_value), a.generalized_torque])
			check(a.flexor.tension >= 0.0 and a.extensor.tension >= 0.0 and is_finite(a.generalized_torque), "tensions stay non-negative and finite")
		check(a.flexor.geometry_fault_count + a.extensor.geometry_fault_count > faults, "the geometry fault is counted")
	var d: Dictionary = a.diagnostic()
	check(d["flexor"].has("geometry_ok") and d["extensor"].has("geometry_faults") and (not d["flexor"]["geometry_ok"] or not d["extensor"]["geometry_ok"]), "the condition is exposed in the diagnostics")


# =====================================================================================================================================
# C. Contract, controller integration, validation
# =====================================================================================================================================

func test_c1_the_muscle_actuator_satisfies_the_contract_and_the_joint_limits() -> void:
	var pd: Dictionary = _rig(false)
	var rig: Dictionary = _rig(true)
	var a = rig.actuator
	check(a is RiderActuator, "is a RiderActuator")
	check(a.coordinate_type() == RiderActuator.Coordinate.HINGE and a.is_hinge() and a.joint_name == "elbow_r", "coordinate type hinge, identity elbow_r")
	check(a.output_kind() == RiderActuator.OutputKind.ENDPOINT_FORCES and pd.actuator.output_kind() == RiderActuator.OutputKind.JOINT_TORQUE, "output kinds: muscle = endpoint forces, PD = joint torque")
	check_near(a.request_limit(), 45.0, 1.0e-9, "request limit = the existing elbow torque limit")
	for method in ["coordinate_type", "is_hinge", "set_target_angle", "set_target_orientation", "limit_target_angle", "limit_target_orientation", "measure", "apply", "clear_output",
			"output_limit", "output_kind", "output_magnitude", "is_config_valid", "validate", "diagnostic"]:
		check(a.has_method(method), "implements %s" % method)
	check(a.is_config_valid() and a.validate().is_empty(), "valid as built")
	# Targets are limited to the supported muscle range, which lies inside the PD's limits.
	for angle in [-10.0, -0.5, 0.0, 0.3, 10.0]:
		check_near(a.limit_target_angle(angle), clampf(pd.actuator.limit_target_angle(angle), a.supported_lower, a.supported_upper), 1.0e-12, "limit_target_angle(%s) is the PD's inside the muscle range" % angle)
	var stored: float = a.set_target_angle(10.0)
	check(a.target_limited and stored < 10.0 and stored == a.limit_target_angle(10.0) and a.target_angle == stored, "set_target_angle limits the target to the hinge range less the margin (%.3f)" % stored)
	# measure() reports without side effects.
	a.world_step = -1
	a.set_target_angle(0.2)
	var before: Array = [a.flexor.activation, a.flexor.pending_activation, a.fault_count, a.flexor.tension]
	check(a.measure() and a.measure(), "measure() succeeds")
	check(before == [a.flexor.activation, a.flexor.pending_activation, a.fault_count, a.flexor.tension], "measure() changes no activation, tension or counter")
	check_near(a.error_angle, 0.2, 1.0e-6, "measured target error")
	var d: Dictionary = a.diagnostic()
	for key in ["joint", "kind", "output_kind", "enabled", "target", "actual", "error", "velocity_error", "applied_joint_torque", "desired_torque", "generalized_torque", "commanded_torque",
			"max_torque", "request_clamped", "saturated", "faults", "config_valid", "flexor", "extensor"]:
		check(d.has(key), "diagnostic has '%s'" % key)
	for key in ["name", "length", "normalized_length", "contraction_velocity", "force_length", "force_velocity", "activation_command", "activation", "tension", "moment_arm", "geometry_ok", "geometry_faults"]:
		check(d["flexor"].has(key) and d["extensor"].has(key), "muscle diagnostic has '%s'" % key)
	check(d["applied_joint_torque"] == 0.0 and d["output_kind"] == "endpoint_forces", "no applied joint torque is reported for the muscle pair")
	check(rig.controller.diagnostics()["joints"]["elbow_r"].has("flexor") and rig.controller.joint_diagnostic("elbow_r").has("extensor"), "the controller diagnostics carry the muscle diagnostics")
	check(rig.controller.status_line().begins_with("ACTIVE RIDER"), "the HUD line still works")


func test_c2_the_default_build_is_all_pd_and_the_option_replaces_only_elbow_r() -> void:
	var default_rig: Dictionary = _rig(false)
	check(not default_rig.config.experimental_muscle_elbow_r, "the option defaults to false")
	check(not RiderActuatorConfig.new().experimental_muscle_elbow_r and RiderActuatorConfig.new().validate().is_empty(), "a fresh config: option off, valid")
	check(default_rig.controller.actuator_count() == 14, "default: 14 actuators")
	for name in default_rig.controller.actuators:
		check(default_rig.controller.actuators[name] is RiderJointActuator and not (default_rig.controller.actuators[name] is RiderMuscleActuator), "default: '%s' is a RiderJointActuator" % name)
	var rig: Dictionary = _rig(true)
	check(rig.controller.actuator_count() == 14, "option on: still 14 actuators, one per joint")
	var muscles: int = 0
	var pd: int = 0
	for name in rig.controller.actuators:
		var act = rig.controller.actuators[name]
		if act is RiderMuscleActuator:
			muscles += 1
			check(name == "elbow_r", "the muscle actuator is elbow_r (found '%s')" % name)
		elif act is RiderJointActuator:
			pd += 1
	check(muscles == 1 and pd == 13, "exactly one muscle actuator and 13 PD actuators (%d / %d)" % [muscles, pd])
	check(rig.controller.actuators["elbow_l"] is RiderJointActuator, "the left elbow stays PD")
	check(_count_controllers(rig.world) == 1 and rig.world.force_providers.size() == rig.providers_before + 1, "exactly one RiderController is registered, and no other provider was added for the muscles")
	check(not ("experimental_muscle_elbow_l" in rig.config) and not ("experimental_muscle_knee_r" in rig.config), "no option exists for any other joint")
	# PD configuration is untouched by the option.
	var cfg = RiderActuatorConfig.new()
	var gains_before: Dictionary = cfg.gains_for("elbow_r")
	cfg.experimental_muscle_elbow_r = true
	check(cfg.gains_for("elbow_r") == gains_before and cfg.validate().is_empty(), "the elbow gains are unchanged and the config is valid with the option on")


func test_c3_the_pose_controller_drives_the_muscle_without_muscle_specific_code() -> void:
	var source: String = (load("res://Simulation/Rider/rider_pose_controller.gd") as GDScript).source_code.to_lower()
	check(not source.contains("rider_muscle") and not source.contains("flexor") and not source.contains("extensor") and not source.contains("activation"), "the pose controller references no muscle class, file or concept (a comment may mention Stage 3)")
	var rig: Dictionary = _rig(true)
	var a = rig.actuator
	check(rig.controller.pose.transition_joint("elbow_r", 0.3, 0.3), "a discrete transition is accepted")
	for i in 60:
		rig.controller.pose.advance(DT)
	check_near(a.target_angle, 0.3, 1.0e-9, "the transition reached the actuator target through the contract")
	check(rig.controller.pose.set_continuous_target("elbow_r", -0.2, 0.0, true) and rig.controller.pose.is_continuous("elbow_r"), "a continuous target is accepted")
	rig.controller.pose.advance(DT)
	check(a.target_angle < 0.3, "and moves the muscle actuator's target")
	check(rig.controller.pose.set_posture({"elbow_r": 0.1}, 0.3) == 1, "set_posture (former name) works")


func test_c4_disabled_and_invalid_actuators_apply_no_force() -> void:
	var rig: Dictionary = _rig(true)
	var a = rig.actuator
	var upper = rig.rider.bodies["upper_arm_r"]
	var fore = rig.rider.bodies["forearm_r"]
	a.set_target_angle(a.limit_target_angle(0.5))
	a.enabled = false
	check(not a.apply(DT) and upper.force_accumulator == Vector3.ZERO and fore.force_accumulator == Vector3.ZERO and upper.torque_accumulator == Vector3.ZERO, "disabled: nothing applied")
	a.enabled = true
	var cases: Array = [["kp", -1.0], ["kd", NAN], ["max_torque", 0.0], ["limit_margin", 0.6], ["recruitment_lambda", 0.0], ["min_moment_arm", -0.01], ["recruitment_lambda", INF],
		["flexor.max_force", 0.0], ["flexor.optimal_length", -0.1], ["flexor.width", NAN], ["extensor.max_shortening_speed", 0.0], ["extensor.eccentric_factor", 0.5],
		["extensor.tau_activation", 0.0], ["flexor.tau_deactivation", INF], ["extensor.max_force", -3.0], ["flexor.eccentric_factor", 3.5]]
	for case in cases:
		var rig2: Dictionary = _rig(true)
		var b = rig2.actuator
		var u2 = rig2.rider.bodies["upper_arm_r"]
		var f2 = rig2.rider.bodies["forearm_r"]
		b.set_target_angle(b.limit_target_angle(0.5))
		check(b.apply(DT) and b.flexor.tension > 0.0, "control: the valid actuator applies a force (%s)" % [case])
		u2.clear_accumulators()
		f2.clear_accumulators()
		var path: PackedStringArray = String(case[0]).split(".")
		var target = b if path.size() == 1 else (b.flexor if path[0] == "flexor" else b.extensor)
		var original = target.get(path[path.size() - 1])
		target.set(path[path.size() - 1], case[1])
		var faults: int = b.fault_count
		check(not b.is_config_valid(), "%s = %s is invalid" % [case[0], case[1]])
		var messages: PackedStringArray = b.validate()
		var named: bool = false
		for message in messages:
			named = named or String(path[path.size() - 1]) in message
		check(named, "validate() names '%s': %s" % [path[path.size() - 1], messages])
		check(not b.apply(DT), "apply() returns false")
		check(u2.force_accumulator == Vector3.ZERO and f2.force_accumulator == Vector3.ZERO and u2.torque_accumulator == Vector3.ZERO and f2.torque_accumulator == Vector3.ZERO, "no force or moment reaches either body (%s)" % [case])
		check(b.fault_count == faults + 1 and b.generalized_torque == 0.0 and b.flexor.tension == 0.0 and b.extensor.tension == 0.0, "the step counts as a fault and reports no output (%s)" % [case])
		target.set(path[path.size() - 1], original)
		check(b.is_config_valid() and b.apply(DT), "restoring the value resumes (%s)" % [case])


func test_c5_invalid_construction_fails_safely_and_the_rules_agree() -> void:
	# One rule set: value_ok, problem(), RiderMuscleConfig.validate() and the live muscle agree.
	var table: Array = [["max_force", 900.0, true], ["max_force", 0.0, false], ["max_force", -1.0, false], ["max_force", NAN, false], ["max_force", 25000.0, false],
		["optimal_length", 0.2, true], ["optimal_length", 0.0, false], ["optimal_length", INF, false], ["width", 0.5, true], ["width", 0.0, false], ["width", 3.0, false],
		["max_shortening_speed", 8.0, true], ["max_shortening_speed", -1.0, false], ["eccentric_factor", 1.0, true], ["eccentric_factor", 3.0, true], ["eccentric_factor", 0.99, false],
		["eccentric_factor", 3.01, false], ["tau_activation", 0.015, true], ["tau_activation", 0.0, false], ["tau_deactivation", 1.5, false], ["tau_deactivation", NAN, false],
		["origin_along", 0.5, true], ["origin_along", 0.6, false], ["origin_offset", -0.1, true], ["insertion_offset", 0.2, false]]
	for row in table:
		var key: String = row[0]
		var value: float = row[1]
		var expected: bool = row[2]
		check(RiderMuscleConfig.value_ok(key, value) == expected, "value_ok(%s, %s) = %s" % [key, value, expected])
		check((RiderMuscleConfig.problem(key, value) == "") == expected, "problem(%s, %s) agrees" % [key, value])
		var config = RiderMuscleConfig.new()
		config.flexor[key] = value
		check(config.validate().is_empty() == expected, "RiderMuscleConfig.validate() agrees for flexor %s = %s" % [key, value])
	for row in [["recruitment_lambda", 0.25, true], ["recruitment_lambda", 0.0, false], ["min_moment_arm", 0.01, true], ["min_moment_arm", 0.1, false], ["kp_scale", 0.0, true], ["kp_scale", 11.0, false], ["kd_scale", -0.1, false], ["kd_scale", 0.25, true]]:
		var config2 = RiderMuscleConfig.new()
		config2.set(row[0], row[1])
		check(config2.validate().is_empty() == row[2] and RiderMuscleConfig.value_ok(row[0], row[1]) == row[2], "%s = %s -> %s" % [row[0], row[1], row[2]])
	check(not RiderMuscleConfig.value_ok("max_force", "900") and not RiderMuscleConfig.value_ok("nope", 1.0), "non-numbers and unknown keys are not valid")
	var missing = RiderMuscleConfig.new()
	missing.flexor.erase("width")
	missing.extensor["bogus"] = 1.0
	check(missing.validate().size() == 2, "a missing key and an unknown key are reported (%s)" % [missing.validate()])
	# A rider whose configuration is invalid is refused and leaves nothing registered.
	var bad: Dictionary = _rig(true, func(c): c.muscle_elbow_r_config().flexor["max_force"] = -5.0, false)
	check(bad.rider == null and _count_controllers(bad.world) == 0 and bad.world.force_providers.size() == bad.providers_before, "an invalid muscle configuration refuses the rider; no provider remains")
	var cfg = RiderActuatorConfig.new()
	cfg.experimental_muscle_elbow_r = true
	cfg.muscle_elbow_r_config().extensor["tau_activation"] = 0.0
	check(not cfg.validate().is_empty(), "RiderActuatorConfig.validate() reports an invalid muscle configuration while the option is on")
	cfg.experimental_muscle_elbow_r = false
	check(cfg.validate().is_empty(), "and ignores it while the option is off (the PD configuration is unaffected)")
	# Wrong-sign geometry: a flexor attached on the outside of the bend would extend the elbow, so it is refused at construction.
	var wrong: Dictionary = _rig(true, func(c): c.muscle_elbow_r_config().flexor["origin_offset"] = -0.1; c.muscle_elbow_r_config().flexor["insertion_offset"] = -0.1, false)
	check(wrong.rider == null, "attachments that give the flexor a negative moment arm are refused at construction")
	var ok_rig: Dictionary = _rig(true)
	var joint = ok_rig.rider.joints["elbow_r"]
	check(RiderMuscleActuator.create("x", null, {}) == null and RiderMuscleActuator.create("x", joint, {"kp": 1.0, "kd": 1.0, "max_torque": 0.0}) == null, "create() refuses a missing joint and a zero torque limit")


func test_c6_a_runtime_invalid_configuration_is_caught_by_preflight() -> void:
	var rig: Dictionary = _rig(true)
	var controller = rig.controller
	var world: SimWorld = rig.world
	check(controller.validate().is_empty() and world.step(), "valid: the world steps")
	rig.actuator.extensor.max_force = -10.0
	var errors: PackedStringArray = controller.validate()
	check(errors.size() == 1 and "extensor" in errors[0] and "max_force" in errors[0], "the controller reports exactly the muscle and the rule: %s" % [errors])
	var before: Array = _bodies_snapshot(rig)
	var steps: int = world.step_count
	check(not world.step() and world.step_count == steps and _bodies_snapshot(rig) == before, "preflight refuses the step and nothing changes")
	rig.actuator.extensor.max_force = 1100.0
	rig.actuator.recruitment_lambda = 0.0
	check(controller.validate().size() == 1 and not world.step(), "an invalid actuator-level value is refused too")
	rig.actuator.recruitment_lambda = 0.25
	check(controller.validate().is_empty() and world.step(), "valid again: the world steps")


func test_c7_removing_the_rider_unregisters_the_provider_and_releases_the_actuator() -> void:
	var rig: Dictionary = _rig(true)
	var world: SimWorld = rig.world
	var controller = rig.controller
	var weak: WeakRef = weakref(rig.actuator)
	rig.erase("actuator")
	for i in 10:
		world.step()
	rig.rider.remove()
	check(_count_controllers(world) == 0 and world.force_providers.size() == rig.providers_before, "no force provider of the rider remains")
	check(controller.actuators.is_empty() and controller.pose == null and not controller.is_attached(), "the controller dropped its actuators and pose controller")
	check(world.bodies.size() == 6 + 1 and world.preflight(), "only the motorcycle and the ground remain, the world still runs")
	check(weak.get_ref() == null, "the muscle actuator was released (no remaining reference)")
	for i in 10:
		world.step()
	check(world.numerical_fault == "", "stepping afterwards is fine")


# =====================================================================================================================================
# D. Activation and numerical faults
# =====================================================================================================================================

func test_d1_activation_commits_only_after_a_completed_step() -> void:
	# Without a world: world_step is what the controller writes. Same step number again = the attempt did not complete.
	var rig: Dictionary = _rig(true)
	var a = rig.actuator
	a.set_target_angle(a.limit_target_angle(0.4))
	a.world_step = 5
	a.apply(DT)
	var first_command: float = a.flexor.command
	var staged_once: float = a.flexor.pending_activation
	check(staged_once > 0.0 and a.flexor.activation == 0.0, "the first apply stages an activation and commits nothing")
	a.world_step = 5  # the attempt aborted: the world's step count did not advance
	a.apply(DT)
	check(a.flexor.activation == 0.0 and a.flexor.pending_activation == staged_once, "a repeat at the same step count discards the stage and recomputes from the committed value (not %.5f)" % a.flexor.pending_activation)
	a.world_step = 6  # the step completed
	a.apply(DT)
	check(a.flexor.activation == staged_once, "once the step count advanced, the stage is committed: exactly one activation step consumed (%.6f)" % a.flexor.activation)
	check(a.flexor.pending_activation > staged_once and a.flexor.pending_activation == RiderMuscle.next_activation(staged_once, a.flexor.command, DT, a.flexor.tau_activation, a.flexor.tau_deactivation), "and the next step is staged from it")
	check(first_command > 0.0, "(the command was positive)")
	# Disabling relaxes the muscles.
	a.enabled = false
	check(not a.apply(DT) and a.flexor.activation == 0.0 and a.flexor.pending_activation == 0.0 and a.flexor.tension == 0.0, "a disabled actuator relaxes both muscles")


func test_d2_a_numerical_fault_after_the_muscle_provider_does_not_consume_an_activation_step() -> void:
	var control: Dictionary = _rig(true)
	var faulted: Dictionary = _rig(true)
	var probe = NanTorqueProvider.new()
	probe.body = faulted.rider.bodies["pelvis"]
	faulted.world.add_force_provider(probe)  # registered after the rider controller: it runs after the muscle forces were applied
	for rig in [control, faulted]:
		rig.controller.pose.transition_joint("elbow_r", 0.4, 0.4)
	var n: int = 40
	for i in n:
		var control_ok: bool = control.world.step()
		var faulted_ok: bool = faulted.world.step()
		if i % 20 == 0 or not (control_ok and faulted_ok):
			check(control_ok and faulted_ok, "step %d completes in both worlds" % i)
	var fa = faulted.actuator
	var staged: float = fa.flexor.pending_activation
	var committed_before: float = fa.flexor.activation
	check(staged > 0.0 and staged != committed_before, "mid-transition the activation is changing (committed %.5f, staged %.5f)" % [committed_before, staged])
	var steps: int = faulted.world.step_count
	probe.armed = true
	var ok: bool = faulted.world.step()
	check(not ok and faulted.world.numerical_fault != "", "the step aborts with a numerical fault: %s" % faulted.world.numerical_fault)
	check(faulted.world.step_count == steps, "step_count did not advance")
	check(fa.flexor.activation == staged, "the staged value of the COMPLETED step was committed at the start of the failed attempt (%.6f)" % fa.flexor.activation)
	check(fa.flexor.pending_activation != fa.flexor.activation, "while the failed attempt's own stage (%.6f) stays uncommitted" % fa.flexor.pending_activation)
	var forearm = faulted.rider.bodies["forearm_r"]
	var upper_arm = faulted.rider.bodies["upper_arm_r"]
	check(forearm.force_accumulator == Vector3.ZERO and forearm.torque_accumulator == Vector3.ZERO and upper_arm.force_accumulator == Vector3.ZERO and upper_arm.torque_accumulator == Vector3.ZERO, "the muscle forces of the aborted attempt were cleared from both arm bodies")
	# Refused while faulted: the provider is not even called, so nothing is staged either.
	var pending_after_fault: float = fa.flexor.pending_activation
	check(not faulted.world.step() and fa.flexor.pending_activation == pending_after_fault and fa.flexor.activation == staged, "steps are refused while the fault stands; the activation is untouched")
	faulted.world.clear_numerical_fault()
	probe.armed = false
	check(faulted.world.step(), "after clearing the fault the retry completes")
	var retry_stage: float = fa.flexor.pending_activation
	check(fa.flexor.activation == staged, "the retry recomputed from the committed value %.6f; one activation step is staged, none was consumed by the failure" % staged)
	check(retry_stage == RiderMuscle.next_activation(staged, fa.flexor.command, DT, fa.flexor.tau_activation, fa.flexor.tau_deactivation), "the retry's stage is exactly one step from the committed activation")
	check(faulted.world.step(), "the next step completes")
	check(fa.flexor.activation == retry_stage, "and commits the retry's stage: the failed attempt consumed no time step")
	# Sanity comparison with a world that never failed (same number of completed steps). The exact bookkeeping is asserted above; this tolerance only has to
	# separate "one activation step consumed" (the activation moves about 0.03 per step here) from the small physical divergence the abort causes (it
	# resets the constraint warm start for one step and re-normalises the orientations): measured 4e-3, tolerance 1e-2.
	check(control.world.step() and control.world.step(), "the control world completes the same number of steps")
	check_near(control.actuator.flexor.activation, fa.flexor.activation, 1.0e-2, "committed flexor activation equals the never-faulted world's (%.5f / %.5f)" % [control.actuator.flexor.activation, fa.flexor.activation])
	check_near(control.actuator.extensor.activation, fa.extensor.activation, 1.0e-2, "committed extensor activation equals it too")


# =====================================================================================================================================
# E. Physical tracking and stability
# =====================================================================================================================================

func _run(muscle: bool, target: float, steps: int = 288) -> Dictionary:
	var rig: Dictionary = _rig(muscle)
	# Stage 3A.1: the free bike now topples inside the run with a one-sided muscle elbow, so elbow tracking is measured with the motorcycle held.
	MuscleRig.hold_motorcycle(rig.world, rig.bike, rig.controller)
	var c = rig.controller
	var a = rig.actuator
	var joint = rig.rider.joints["elbow_r"]
	var stats: Dictionary = {"ok": true, "late_err": 0.0, "peak_activation": 0.0, "peak_tension": 0.0, "sat_steps": 0, "chatter": 0.0, "n": 0, "min_angle": INF, "max_angle": -INF,
		"final": 0.0, "bounded": true, "faults": 0}
	var prev_rate: float = 0.0
	for i in steps:
		if i == 48 and target != 0.0:
			c.pose.transition_joint("elbow_r", target, 0.4)
		stats.ok = rig.world.step() and stats.ok
		a.measure()
		stats.min_angle = minf(stats.min_angle, a.actual_angle)
		stats.max_angle = maxf(stats.max_angle, a.actual_angle)
		if muscle:
			stats.peak_activation = maxf(stats.peak_activation, maxf(a.flexor.activation, a.extensor.activation))
			stats.peak_tension = maxf(stats.peak_tension, maxf(a.flexor.tension, a.extensor.tension))
			stats.bounded = stats.bounded and a.flexor.activation >= 0.0 and a.flexor.activation <= 1.0 and a.extensor.activation >= 0.0 and a.extensor.activation <= 1.0 and is_finite(a.generalized_torque)
		if i >= 144:
			stats.late_err = maxf(stats.late_err, a.error_magnitude)
			stats.chatter += absf((a.actual_rate if muscle else joint.angle_rate()) - prev_rate)
			stats.n += 1
			stats.sat_steps += 1 if a.saturated else 0
		prev_rate = a.actual_rate if muscle else joint.angle_rate()
	stats.final = a.actual_angle
	stats["chatter"] = stats.chatter / max(1, stats.n)
	var worst_other: float = 0.0
	var worst_wrist: float = 0.0
	for name in c.actuators:
		if name.begins_with("wrist"):
			c.actuators[name].measure()
			worst_wrist = maxf(worst_wrist, c.actuators[name].error_magnitude)
		elif name != "elbow_r":
			c.actuators[name].measure()
			worst_other = maxf(worst_other, c.actuators[name].error_magnitude)
	stats["worst_other"] = worst_other
	stats["worst_wrist"] = worst_wrist
	stats["grips"] = rig.rider.hands_gripped()
	stats["error"] = rig.world.last_error
	stats["lower"] = joint.lower_limit
	stats["upper"] = joint.upper_limit
	return stats


func test_e1_flexion_and_extension_targets_are_tracked_stably_against_the_pd() -> void:
	var results: Dictionary = {}
	for pair in [["hold", 0.0], ["flex", 0.3], ["extend", -0.3]]:
		results[pair[0] + "_muscle"] = _run(true, pair[1])
		results[pair[0] + "_pd"] = _run(false, pair[1])
	for name in results:
		var r: Dictionary = results[name]
		check(r.ok and r.error == "", "%s: no numerical fault (%s)" % [name, r.error])
		check(r.grips == 2, "%s: both hands still grip" % name)
		check(r.min_angle >= r.lower - 1.0e-3 and r.max_angle <= r.upper + 1.0e-3, "%s: the elbow stays inside its limits [%.2f, %.2f] (saw %.3f .. %.3f)" % [name, r.lower, r.upper, r.min_angle, r.max_angle])
		check(r.worst_other < 0.35, "%s: no gross drift of the other joints (worst %.3f rad, bound 0.35; Stage 2 measured 0.14 to 0.22)" % [name, r.worst_other])
	# Wrists and the other joints are compared as paired series in test_rider_muscle_coupling.gd.
	for name in ["hold_muscle", "flex_muscle", "extend_muscle"]:
		var r: Dictionary = results[name]
		check(r.bounded and r.peak_activation <= 1.0, "%s: activations stay in [0, 1] (peak %.2f) and torques finite" % [name, r.peak_activation])
		check(r.peak_tension <= 1100.0 * 1.5 + 1.0e-6, "%s: tension stays below F_max * eccentric bound = 1650 N (peak %.0f N)" % [name, r.peak_tension])
		check(r.chatter < 1.5, "%s: no step-rate chatter: mean |change of rate| %.3f rad/s per step (bound 1.5; measured about 0.6; kd x 1 gives 9.4)" % [name, r.chatter])
		check(r.sat_steps <= 5, "%s: saturated on %d of 144 late steps (bound 5)" % [name, r.sat_steps])
	# Direction and bounded error.
	check(results["flex_muscle"].final > results["hold_muscle"].final + 0.15, "a positive target flexes the elbow: final %.3f against %.3f when holding" % [results["flex_muscle"].final, results["hold_muscle"].final])
	check(results["extend_muscle"].final < results["hold_muscle"].final - 0.15, "a negative target extends it: final %.3f against %.3f" % [results["extend_muscle"].final, results["hold_muscle"].final])
	check(results["flex_muscle"].late_err < 0.3 and results["extend_muscle"].late_err < 0.3 and results["hold_muscle"].late_err < 0.3, "tracking error after 1.2 s stays below 0.3 rad (flex %.3f, extend %.3f, hold %.3f)" % [results["flex_muscle"].late_err, results["extend_muscle"].late_err, results["hold_muscle"].late_err])
	# The muscle is not required to match the PD; guard against it being much worse.
	for key in ["hold", "flex", "extend"]:
		check(results[key + "_muscle"].late_err <= results[key + "_pd"].late_err + 0.1, "%s: muscle late error %.3f is within 0.1 rad of the PD's %.3f" % [key, results[key + "_muscle"].late_err, results[key + "_pd"].late_err])
