extends "res://Tests/sim_test_case.gd"
## Parity of the phase-timed step of Tools/rider_profile.gd (Tools/rider_profile_step.gd) with the real SimWorld.step(): success AND every
## rejection / numerical-fault path. Two identically built worlds are driven, one by world.step(), one by ProfileStep.step_phased(); everything
## observable is compared, not only the return value. Faults are injected through the real step path (probe constraint, probe force provider,
## invalid static pose, a free body that overflows in the position update, an invalid configuration); nothing in SimWorld is modified.
##
## Both worlds are CountingWorld, which records the argument of every _invalid_state_description() call: that pins the validation ORDER and
## places (after velocity integration, after the solve, after position integration) and that a failed check stops the step.
## Body ids are per-world counters, so the two worlds produce byte-identical fault messages (stage, body id and name, step number, time).
## Tolerances: worlds are compared with each other for EXACT equality (same operations on the same inputs; NaN equal to NaN). Against the pre-step snapshot
## positions and velocities are exact, orientations 1e-6: the rollback assigns the stored quaternion through the orientation setter, which re-normalizes
## it (float32 round-off), in the real world as well (the tolerance convention of test_fault_handling.gd).
const ORIENTATION_TOLERANCE: float = 1.0e-6

const ProfileStep = preload("res://Tools/rider_profile_step.gd")
const DT: float = 1.0 / 120.0
const SPIN_USEC: int = 300


## Ball joint that counts prepare() calls and on call `fault_on_call` writes a non-finite linear velocity into body B (as in test_fault_handling.gd).
class ProbeBall extends "res://Simulation/Solver/ball_joint_constraint.gd":
	var prepare_calls: int = 0
	var fault_on_call: int = -1

	func prepare(dt: float, config) -> void:
		prepare_calls += 1
		if prepare_calls == fault_on_call:
			body_b.linear_velocity = Vector3(NAN, 0.0, 0.0)
		super(dt, config)


## Writes a non-finite torque into a body's accumulator while armed: the implicit gyroscopic solve then gets a non-finite input.
class NanTorqueProvider extends "res://Simulation/Core/sim_force_provider.gd":
	var body = null
	var armed: bool = false

	func involved_bodies() -> Array:
		return [body]

	func apply_forces(_dt: float, _config) -> void:
		if armed:
			body.torque_accumulator = Vector3(NAN, 0.0, 0.0)


## SimWorld that records every state validation (the argument is `check_pose`) and can make each one take at least `spin_usec`.
class CountingWorld extends "res://Simulation/Core/sim_world.gd":
	var validation_calls: Array = []
	var spin_usec: int = 0

	func _invalid_state_description(check_pose: bool) -> String:
		validation_calls.append(check_pose)
		if spin_usec > 0:
			var until: int = Time.get_ticks_usec() + spin_usec
			while Time.get_ticks_usec() < until:
				pass
		return super(check_pose)


# --- Fixtures and helpers ---

## Static anchor, a 1 m pendulum bob on a ProbeBall joint (real warm-start impulses), a free body that nothing constrains (it overflows in the
## position update when armed) and the NaN-torque provider on the bob. Identical on every call.
func _scene() -> Dictionary:
	var w: CountingWorld = CountingWorld.new()
	w.config.gravity = Vector3(0.0, -9.81, 0.0)
	var anchor: SimRigidBody = w.add_body(make_static(Vector3.ZERO))
	var bob: SimRigidBody = w.add_body(make_sphere(1.0, 0.1, Vector3(1.0, 0.0, 0.0)))
	var runaway: SimRigidBody = w.add_body(make_sphere(1.0, 0.1, Vector3(0.0, 5.0, 0.0)))
	var joint = ProbeBall.new(anchor, bob, Vector3.ZERO, Vector3(-1.0, 0.0, 0.0))
	w.add_constraint(joint)
	var provider = NanTorqueProvider.new()
	provider.body = bob
	w.add_force_provider(provider)
	return {"world": w, "anchor": anchor, "bob": bob, "runaway": runaway, "joint": joint, "provider": provider, "categories": [0]}


## Arms the fault `kind` for the NEXT step of scene `s`.
func _arm(kind: String, s: Dictionary) -> void:
	match kind:
		"preflight":
			s.world.config.fixed_timestep = -1.0
		"gyro":
			s.provider.armed = true
		"velocity":
			s.anchor.position = Vector3(NAN, 0.0, 0.0)  # a static pose is not checked by preflight, only after the velocity integration
		"solve":
			s.joint.fault_on_call = s.joint.prepare_calls + 1
		"position":
			# Finite and valid (FLT_MAX = 3.4028235e38), but one step of v = 1e37 adds 8.3e34 and overflows float32 in the position update.
			s.runaway.position = Vector3(3.4028e38, 0.0, 0.0)
			s.runaway.linear_velocity = Vector3(1.0e37, 0.0, 0.0)


## Removes the cause of `kind` so that stepping can resume once the fault is cleared.
func _disarm(kind: String, s: Dictionary) -> void:
	match kind:
		"preflight":
			s.world.config.fixed_timestep = DT
		"gyro":
			s.provider.armed = false
		"velocity":
			s.anchor.position = Vector3.ZERO
		"position":
			s.runaway.position = Vector3(0.0, 5.0, 0.0)
			s.runaway.linear_velocity = Vector3.ZERO
	# "solve": the probe fires once; nothing to remove.


func _same_vec(a: Vector3, b: Vector3) -> bool:
	for i in 3:
		if not ((is_nan(a[i]) and is_nan(b[i])) or a[i] == b[i]):
			return false
	return true


func _same_quat(a: Quaternion, b: Quaternion) -> bool:
	return _same_vec(Vector3(a.x, a.y, a.z), Vector3(b.x, b.y, b.z)) and ((is_nan(a.w) and is_nan(b.w)) or a.w == b.w)


func _capture(s: Dictionary) -> Dictionary:
	var bodies: Array = []
	for b in s.world.bodies:
		bodies.append([b.position, b.orientation, b.linear_velocity, b.angular_velocity, b.published_state.position, b.published_state.orientation])
	var rows: Array = []
	for row in s.joint.rows:
		rows.append([row.accumulated_impulse, row.split_accumulated_impulse])
	return {"bodies": bodies, "rows": rows, "step_count": s.world.step_count, "time": s.world.simulation_time, "rejected": s.world.rejected_step_count}


func _bodies_match(label: String, s: Dictionary, snap: Dictionary) -> void:
	for i in s.world.bodies.size():
		var b: SimRigidBody = s.world.bodies[i]
		var x: Array = snap.bodies[i]
		var q: Quaternion = b.orientation
		var q0: Quaternion = x[1]
		var orientation_ok: bool = absf(q.x - q0.x) <= ORIENTATION_TOLERANCE and absf(q.y - q0.y) <= ORIENTATION_TOLERANCE and absf(q.z - q0.z) <= ORIENTATION_TOLERANCE and absf(q.w - q0.w) <= ORIENTATION_TOLERANCE
		check(_same_vec(b.position, x[0]) and orientation_ok and _same_vec(b.linear_velocity, x[2]) and _same_vec(b.angular_velocity, x[3]), "%s: body %d is its pre-step physical state (pos %s / %s, vel %s / %s)" % [label, i, b.position, x[0], b.linear_velocity, x[2]])
		check(_same_vec(b.published_state.position, x[4]) and _same_quat(b.published_state.orientation, x[5]), "%s: body %d published state untouched (nothing published)" % [label, i])


func _accumulators_clear(label: String, s: Dictionary) -> void:
	for b in s.world.bodies:
		check(b.force_accumulator == Vector3.ZERO and b.torque_accumulator == Vector3.ZERO, "%s: body %d force / torque accumulators cleared" % [label, b.id])
		check(b.split_linear_velocity == Vector3.ZERO and b.split_angular_velocity == Vector3.ZERO, "%s: body %d split velocities cleared" % [label, b.id])


func _rows_cold(s: Dictionary) -> bool:
	for row in s.joint.rows:
		if row.accumulated_impulse != 0.0 or row.split_accumulated_impulse != 0.0:
			return false
	return true


## True when the joint carries a non-zero (so observable) warm-start impulse. They are small in this soft pendulum (about 3e-4 N s after two steps), so the
## bound is only "clearly non-zero", far above float32 round-off.
func _some_impulse(s: Dictionary) -> bool:
	for row in s.joint.rows:
		if absf(row.accumulated_impulse) > 1.0e-6:
			return true
	return false


## One step through the real path (`real`) or through the phase-timed replica.
func _do_step(s: Dictionary, real: bool, timings: Dictionary = {}) -> bool:
	if real:
		return s.world.step()
	if timings.is_empty():
		timings = ProfileStep.new_timings()
	return ProfileStep.step_phased(s.world, timings, s.categories, false)


func _bodies_equal_between(label: String, a: Dictionary, b: Dictionary) -> void:
	for i in a.world.bodies.size():
		var x: SimRigidBody = a.world.bodies[i]
		var y: SimRigidBody = b.world.bodies[i]
		check(_same_vec(x.position, y.position) and _same_quat(x.orientation, y.orientation) and _same_vec(x.linear_velocity, y.linear_velocity) and _same_vec(x.angular_velocity, y.angular_velocity), "%s: body %d identical in the real and the replica world" % [label, i])
		check(_same_vec(x.published_state.position, y.published_state.position) and _same_quat(x.published_state.orientation, y.published_state.orientation), "%s: body %d published state identical" % [label, i])


# --- Success path ---

func test_a1_successful_steps_are_bit_identical_and_validated_in_the_real_order() -> void:
	var real: Dictionary = _scene()
	var replica: Dictionary = _scene()
	var fine: Dictionary = _scene()
	var timings: Dictionary = ProfileStep.new_timings()
	var fine_timings: Dictionary = ProfileStep.new_timings()
	for i in 40:
		check(real.world.step(), "real step %d" % i)
		check(ProfileStep.step_phased(replica.world, timings, replica.categories, false), "replica step %d" % i)
		check(ProfileStep.step_phased(fine.world, fine_timings, fine.categories, true), "replica (per-constraint timers) step %d" % i)
	_bodies_equal_between("replica", real, replica)
	_bodies_equal_between("fine replica", real, fine)
	for pair in [["replica", replica], ["fine replica", fine]]:
		var s: Dictionary = pair[1]
		check(s.world.step_count == 40 and real.world.step_count == 40 and s.world.simulation_time == real.world.simulation_time, "%s: step count and simulation time advance exactly like the real world" % pair[0])
		check(s.world.rejected_step_count == 0 and s.world.numerical_fault == "", "%s: no rejection, no fault" % pair[0])
		check(_capture(s).rows == _capture(real).rows, "%s: carried constraint impulses identical (the solver loop and its order are the real ones)" % pair[0])
		check(s.world.validation_calls == real.world.validation_calls, "%s: the validations ran in the real sequence" % pair[0])
	var expected: Array = []
	for i in 40:
		expected.append_array([true, false, true])
	check(real.world.validation_calls == expected, "the real step validates after velocity integration (poses), after the solve (velocities), after position integration (poses), 3 times per step")


func test_a2_every_validation_contributes_to_the_state_validation_timing() -> void:
	var s: Dictionary = _scene()
	s.world.spin_usec = SPIN_USEC  # each validation takes at least 300 us
	var t: Dictionary = ProfileStep.new_timings()
	check(ProfileStep.step_phased(s.world, t, s.categories, false), "the step succeeds")
	check(s.world.validation_calls == [true, false, true], "three validations per step")
	check(t["state_validation"] >= 3 * SPIN_USEC, "state_validation holds all three (>= %d us; got %d): the post-solve and post-position checks are timed too" % [3 * SPIN_USEC, t["state_validation"]])
	var parts: int = 0
	for phase in ProfileStep.PHASES:
		check(t[phase] >= 0, "phase %s is not negative" % phase)
		parts += t[phase]
	check(ProfileStep.total(t) == parts, "the total is the sum of the phases (no untimed or double counted work)")


# --- Rejection and fault paths ---

func test_b1_preflight_rejection_matches() -> void:
	var real: Dictionary = _scene()
	var replica: Dictionary = _scene()
	for s in [real, replica]:
		check(_do_step(s, s == real) and _do_step(s, s == real), "two normal steps first")
		s.world.validation_calls = []
	var snap_real: Dictionary = _capture(real)
	var snap_replica: Dictionary = _capture(replica)
	_arm("preflight", real)
	_arm("preflight", replica)
	var t: Dictionary = ProfileStep.new_timings()
	var ok_real: bool = _do_step(real, true)
	var ok_replica: bool = _do_step(replica, false, t)
	check(ok_real == false and ok_replica == false, "both return false")
	for pair in [["real", real, snap_real], ["replica", replica, snap_replica]]:
		var s: Dictionary = pair[1]
		var snap: Dictionary = pair[2]
		check(s.world.rejected_step_count == snap.rejected + 1, "%s: rejected_step_count incremented exactly once" % pair[0])
		check(s.world.numerical_fault == "" and s.world.last_error.contains("invalid SimConfig"), "%s: a rejection, not a numerical fault (%s)" % [pair[0], s.world.last_error])
		check(s.world.step_count == snap.step_count and s.world.simulation_time == snap.time, "%s: step count and time unchanged" % pair[0])
		_bodies_match(pair[0], s, snap)
		check(_capture(s).rows == snap.rows and _some_impulse(s), "%s: carried constraint impulses untouched (a rejection resets nothing)" % pair[0])
		check(s.world.validation_calls.is_empty() and s.joint.prepare_calls == 2, "%s: nothing past preflight ran (no validation, no constraint prepare)" % pair[0])
	check(real.world.last_error == replica.world.last_error, "identical reason")
	check(ProfileStep.total(t) == t["preflight"], "no phase after preflight was timed")
	# Recovery: a valid configuration steps again in both, still identical.
	_disarm("preflight", real)
	_disarm("preflight", replica)
	check(_do_step(real, true) and _do_step(replica, false, ProfileStep.new_timings()), "both step again once the configuration is valid")
	_bodies_equal_between("after recovery", real, replica)
	check(real.world.rejected_step_count == replica.world.rejected_step_count, "rejection counters still agree")


func _check_fault_parity(kind: String, context: String, expected_validations: Array) -> void:
	var real: Dictionary = _scene()
	var replica: Dictionary = _scene()
	for s in [real, replica]:
		check(_do_step(s, s == real) and _do_step(s, s == real), "%s: two normal steps first (real impulses carried)" % kind)
		check(_some_impulse(s), "%s: the joint carries non-zero warm-start impulses before the fault" % kind)
		s.world.validation_calls = []
	var snap_real: Dictionary = _capture(real)
	var snap_replica: Dictionary = _capture(replica)
	_arm(kind, real)
	_arm(kind, replica)
	var snap_real2: Dictionary = _capture(real)  # includes the injected pre-step state (e.g. the invalid static pose)
	var snap_replica2: Dictionary = _capture(replica)
	var t: Dictionary = ProfileStep.new_timings()
	var ok_real: bool = _do_step(real, true)
	var ok_replica: bool = _do_step(replica, false, t)
	check(ok_real == false, "%s: the real step returns false" % kind)
	check(ok_replica == false, "%s: the replica returns false (it must not continue to publish an invalid step)" % kind)
	for pair in [["real", real, snap_real2], ["replica", replica, snap_replica2]]:
		var label: String = "%s/%s" % [kind, pair[0]]
		var s: Dictionary = pair[1]
		var snap: Dictionary = pair[2]
		var w = s.world
		check(w.numerical_fault != "" and w.numerical_fault.contains(context), "%s: the fault is recorded with its stage context '%s': %s" % [label, context, w.numerical_fault])
		check(w.last_error.begins_with("numerical fault: ") and w.rejected_step_count == snap.rejected, "%s: last_error set; an abort is not a rejection (counter unchanged)" % label)
		check(w.step_count == snap.step_count and w.simulation_time == snap.time, "%s: step_count and simulation_time did not advance" % label)
		_bodies_match(label, s, snap)
		_accumulators_clear(label, s)
		check(_rows_cold(s), "%s: constraint warm-start state reset to cold" % label)
		check(w.validation_calls == expected_validations, "%s: validations ran in the real order and stopped at the fault: %s" % [label, w.validation_calls])
	check(real.world.numerical_fault == replica.world.numerical_fault, "%s: byte-identical fault message\n   real:    %s\n   replica: %s" % [kind, real.world.numerical_fault, replica.world.numerical_fault])
	check(real.world.last_error == replica.world.last_error, "%s: identical last_error" % kind)
	_bodies_equal_between(kind, real, replica)
	# The world refuses further steps until the fault is cleared (both), without touching anything.
	var refused_real: int = real.world.rejected_step_count
	var prepare_calls: int = real.joint.prepare_calls
	check(not _do_step(real, true) and not _do_step(replica, false, ProfileStep.new_timings()), "%s: further steps are refused while the fault stands" % kind)
	check(real.world.rejected_step_count == refused_real + 1 and replica.world.rejected_step_count == refused_real + 1, "%s: each refusal is counted once in both" % kind)
	check(real.joint.prepare_calls == prepare_calls and replica.joint.prepare_calls == prepare_calls, "%s: a refused step does not reach the solver" % kind)
	# Recovery: clear + remove the cause: both resume and stay identical (they restart from the same cold solver state).
	for s in [real, replica]:
		s.world.clear_numerical_fault()
		_disarm(kind, s)
	check(_do_step(real, true) and _do_step(replica, false, ProfileStep.new_timings()), "%s: both step again after clear_numerical_fault() and removing the cause" % kind)
	check(real.world.step_count == snap_real.step_count + 1 and replica.world.step_count == snap_real.step_count + 1, "%s: the resumed step is counted" % kind)
	_bodies_equal_between("%s after recovery" % kind, real, replica)
	check(_capture(real).rows == _capture(replica).rows, "%s: the resumed solver state is identical" % kind)


func test_b2_gyroscopic_integration_failure_matches() -> void:
	_check_fault_parity("gyro", "implicit gyroscopic solve failed", [])


func test_b3_fault_after_velocity_integration_matches() -> void:
	_check_fault_parity("velocity", "after velocity integration (before the constraint solve)", [true])


func test_b4_fault_after_the_constraint_solve_matches() -> void:
	_check_fault_parity("solve", "after the constraint solve", [true, false])


func test_b5_fault_after_position_integration_matches() -> void:
	_check_fault_parity("position", "after position integration", [true, false, true])


func test_b6_the_fault_message_carries_body_identity_and_the_gyroscopic_magnitude() -> void:
	var s: Dictionary = _scene()
	_do_step(s, false, ProfileStep.new_timings())
	_arm("gyro", s)
	check(not _do_step(s, false, ProfileStep.new_timings()), "aborted")
	check(s.world.numerical_fault.begins_with("body %d (%s): implicit gyroscopic solve failed (non-finite input or no convergence, |w| dt = " % [s.bob.id, s.bob.body_name]), "same diagnostic as SimWorld._step_unchecked: %s" % s.world.numerical_fault)
