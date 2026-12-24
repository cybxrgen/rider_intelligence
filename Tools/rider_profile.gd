extends SceneTree
## Cost of the active rider controller (M3 Stage 2 / 2.1): a CONTROLLED profile, not a comparison of two evolved worlds.
##
##   godot --headless --path <project_dir> --script res://Tools/rider_profile.gd
##
## Why it changed (Stage 2.1). The former tool ran a passive and an active rider from the same build pose and compared their step times. The two
## riders do not stay in the same physical state (the passive one sags, which changes contact and solver work), so the difference mixed the cost of the
## controller with the cost of different physics. Sections:
##   1. Controller microbenchmark (kept): RiderController.apply_forces alone, no solver, with warm-up, mean / median / p95 and the per-actuator share.
##   2. Replica check: the phase-timed step (Tools/rider_profile_step.gd) is a copy of SimWorld.step() / _step_unchecked / ConstraintSolver.solve with a
##      timer around each phase. It is run next to world.step() on identical worlds and must give (a) bit-identical bodies after identical successful
##      steps and (b) the same outcome on the fault paths: a preflight rejection (counted in rejected_step_count) and a numerical fault (it calls the
##      world's own _abort_step(): same message, bodies restored, nothing published, step count and time unchanged, steps refused until the fault is
##      cleared). Both are checked here on the rider world; Tests/test_profile_replica.gd covers all four numerical-fault stages. Otherwise its numbers
##      are not about the real step.
##   3. CONTROLLED comparison: one world, one active rider. A trajectory of identical physical states is recorded (all bodies' pose and velocity, all
##      constraint rows' accumulated impulses). From EACH recorded state the same fixed step is timed twice, restoring the state before each, once
##      with the controller on and once with it off (RiderController.set_enabled(false): passive joint constraints only). Same initial motorcycle and
##      rider state, joints, collision configuration, timestep, solver configuration; the on / off order alternates; warm-up samples are discarded.
##      Per-phase timings, medians and p95, paired on-off differences. A state-restore fidelity check is printed. A refused or aborted attempt is
##      NEVER a sample: it is counted and reported separately, its partial timings are discarded, and its partner in the on / off pair is dropped.
##   4. Evolved-state totals (NOT a controlled comparison): the total step time of an active and of a passive rider each running from the build pose,
##      for context only, printed with the divergence of their physical states (and the contact counts) so the reader can see they are not equivalent.
## Headless GDScript on whatever machine runs it: read the structure and the ratios, not the absolute numbers. Timer resolution 1 us.

const SimWorld = preload("res://Simulation/Core/sim_world.gd")
const SimIntegrator = preload("res://Simulation/Core/sim_integrator.gd")
const MotorcyclePrototype = preload("res://Simulation/Motorcycle/motorcycle_prototype.gd")
const MotorcycleBuilder = preload("res://Simulation/Motorcycle/motorcycle_builder.gd")
const RiderBuilder = preload("res://Simulation/Rider/rider_builder.gd")
const RiderSpec = preload("res://Simulation/Rider/rider_spec.gd")
const RiderController = preload("res://Simulation/Rider/rider_controller.gd")
const ProfileStep = preload("res://Tools/rider_profile_step.gd")

## Microbenchmark.
const MICRO_WARMUP: int = 400
const MICRO_BATCHES: int = 30
const MICRO_CALLS: int = 100
## Controlled comparison: states recorded every STATE_EVERY steps after STATE_FROM steps; each is timed SAMPLES times per arm.
const STATE_FROM: int = 60
const STATE_EVERY: int = 3
const STATE_COUNT: int = 40
const SAMPLES: int = 4
const WARMUP_PAIRS: int = 30
## Evolved totals.
const EVOLVED_REPS: int = 3
const EVOLVED_STEPS: int = 240
const EVOLVED_TIMED_FROM: int = 120

const PHASES: Array = ProfileStep.PHASES


func _init() -> void:
	print("rider_profile: fixed timestep %.5f s (120 Hz), budget %.2f ms per step; Godot %s" % [1.0 / 120.0, 1000.0 / 120.0, Engine.get_version_info()["string"]])
	_micro()
	_replica_check()
	_controlled()
	_evolved()
	quit()


# --- Helpers ---

func _build(active: bool) -> Dictionary:
	var world: SimWorld = SimWorld.new()
	var bike = MotorcycleBuilder.build(MotorcyclePrototype.config_with_patches(), world)
	var spec: RiderSpec = RiderSpec.new()
	spec.active_control = active
	var rider = RiderBuilder.build(bike, spec)
	return {"world": world, "bike": bike, "rider": rider, "controller": rider.controller}


func _median(values: Array) -> float:
	if values.is_empty():
		return 0.0
	var sorted: Array = values.duplicate()
	sorted.sort()
	return sorted[sorted.size() / 2]


func _p95(values: Array) -> float:
	if values.is_empty():
		return 0.0
	var sorted: Array = values.duplicate()
	sorted.sort()
	return sorted[mini(int(sorted.size() * 0.95), sorted.size() - 1)]


func _category(constraint) -> int:
	var path: String = constraint.get_script().resource_path.to_lower()
	return 1 if (path.contains("contact") or path.contains("patch") or path.contains("tire")) else 0  # 1 = contact / tire patch, 0 = joints, grips, other


func _contact_counts(world) -> Array:
	var contacts: int = 0
	var active: int = 0
	for c in world.constraints:
		if _category(c) == 1:
			contacts += 1
			if "contact_active" in c and c.contact_active:
				active += 1
	return [contacts, active]


# --- 1. Controller microbenchmark (kept) ---

func _micro() -> void:
	var rig: Dictionary = _build(true)
	var world = rig.world
	var controller = rig.controller
	for i in 60:
		world.step()
	var cfg = world.config
	var dt: float = cfg.fixed_timestep
	for i in MICRO_WARMUP:
		controller.apply_forces(dt, cfg)
	var per_call: Array = []
	for batch in MICRO_BATCHES:
		var t0: int = Time.get_ticks_usec()
		for i in MICRO_CALLS:
			controller.apply_forces(dt, cfg)
		per_call.append(float(Time.get_ticks_usec() - t0) / MICRO_CALLS)
	for body in controller._bodies:
		body.clear_accumulators()
	var mean: float = 0.0
	for v in per_call:
		mean += v
	mean /= per_call.size()
	print("\n[1] RiderController.apply_forces alone (no solver; %d actuators; pose update + 14 PD torques; %d warm-up calls, %d batches of %d calls):" % [controller.actuator_count(), MICRO_WARMUP, MICRO_BATCHES, MICRO_CALLS])
	print("    mean %.0f us, median %.0f us, p95 %.0f us per call (%.1f us per actuator); validate() per call: %.1f us" % [mean, _median(per_call), _p95(per_call), _median(per_call) / controller.actuator_count(), _time_validate(controller)])


func _time_validate(controller) -> float:
	var t0: int = Time.get_ticks_usec()
	for i in 1000:
		controller.validate()
	return float(Time.get_ticks_usec() - t0) / 1000.0


# --- 2/3. The phase-timed step ---

func _snapshot(world) -> Dictionary:
	var bodies: Array = []
	for body in world.bodies:
		bodies.append([body.position, body.orientation, body.linear_velocity, body.angular_velocity])
	var impulses: Array = []
	for c in world.constraints:
		var rows: Array = []
		for row in c.rows:
			rows.append(row.accumulated_impulse)
		impulses.append(rows)
	return {"bodies": bodies, "impulses": impulses}


func _restore(world, snap: Dictionary) -> void:
	for i in world.bodies.size():
		var body = world.bodies[i]
		var s: Array = snap.bodies[i]
		body.position = s[0]
		body.orientation = s[1]
		body.linear_velocity = s[2]
		body.angular_velocity = s[3]
		body.clear_split_velocity()
		body.clear_accumulators()
		body.update_world_inertia()
	for i in world.constraints.size():
		var rows: Array = world.constraints[i].rows
		var saved: Array = snap.impulses[i]
		for j in mini(rows.size(), saved.size()):
			rows[j].accumulated_impulse = saved[j]
			rows[j].split_accumulated_impulse = 0.0


func _body_distance(a: Array, b: Array) -> float:
	var worst: float = 0.0
	for i in a.size():
		worst = maxf(worst, (a[i][0] - b[i][0]).length())
	return worst


func _positions(world) -> Array:
	var result: Array = []
	for body in world.bodies:
		result.append([body.position])
	return result


func _same_state(x, y) -> bool:
	return x.position == y.position and x.orientation == y.orientation and x.linear_velocity == y.linear_velocity and x.angular_velocity == y.angular_velocity


func _worlds_identical(wa, wb) -> bool:
	for i in wa.bodies.size():
		if not _same_state(wa.bodies[i], wb.bodies[i]):
			return false
	return true


func _replica_check() -> void:
	var a: Dictionary = _build(true)
	var b: Dictionary = _build(true)
	var categories: Array = []
	for c in b.world.constraints:
		categories.append(_category(c))
	var t: Dictionary = ProfileStep.new_timings()
	var ok: bool = true
	for i in 120:
		ok = a.world.step() and ok
		ok = ProfileStep.step_phased(b.world, t, categories, false) and ok
	var identical: bool = _worlds_identical(a.world, b.world)
	print("\n[2] Replica check, success path: 120 steps of world.step() against the phase-timed step on identical worlds: all steps ok = %s, all %d bodies bit-identical = %s, step count %d / %d"
			% [ok, a.world.bodies.size(), identical, a.world.step_count, b.world.step_count])
	# Fault paths on the same worlds (both are healthy and identical here).
	var wa = a.world
	var wb = b.world
	var steps: int = wa.step_count
	var time: float = wa.simulation_time
	wa.config.fixed_timestep = -1.0
	wb.config.fixed_timestep = -1.0
	var rejected_a: bool = not wa.step()
	var rejected_b: bool = not ProfileStep.step_phased(wb, ProfileStep.new_timings(), categories, false)
	var rejection_ok: bool = rejected_a and rejected_b and wa.rejected_step_count == 1 and wb.rejected_step_count == 1 and wa.step_count == steps and wb.step_count == steps and _worlds_identical(wa, wb)
	wa.config.fixed_timestep = 1.0 / 120.0
	wb.config.fixed_timestep = 1.0 / 120.0
	# An invalid static pose is not seen by preflight: both steps abort after the velocity integration, before the constraint solve.
	var static_a = null
	var static_b = null
	for i in wa.bodies.size():
		if wa.bodies[i].is_static():
			static_a = wa.bodies[i]
			static_b = wb.bodies[i]
			break
	static_a.position = Vector3(NAN, 0.0, 0.0)
	static_b.position = Vector3(NAN, 0.0, 0.0)
	var aborted_a: bool = not wa.step()
	var aborted_b: bool = not ProfileStep.step_phased(wb, ProfileStep.new_timings(), categories, false)
	var abort_ok: bool = aborted_a and aborted_b and wa.numerical_fault != "" and wa.numerical_fault == wb.numerical_fault and wa.numerical_fault.contains("after velocity integration (before the constraint solve)") \
			and wa.step_count == steps and wb.step_count == steps and wa.simulation_time == time and wb.simulation_time == time and wa.rejected_step_count == 1 and wb.rejected_step_count == 1
	var refused: bool = not wa.step() and not ProfileStep.step_phased(wb, ProfileStep.new_timings(), categories, false) and wa.rejected_step_count == 2 and wb.rejected_step_count == 2
	static_a.position = Vector3.ZERO
	static_b.position = Vector3.ZERO
	wa.clear_numerical_fault()
	wb.clear_numerical_fault()
	var resumed: bool = wa.step() and ProfileStep.step_phased(wb, ProfileStep.new_timings(), categories, false) and wa.step_count == steps + 1 and wb.step_count == steps + 1 and _worlds_identical(wa, wb)
	print("    fault paths on the rider world (real step against replica): preflight rejection (both false, rejected_step_count 1, nothing changed) = %s; abort after velocity integration (same message, step count and time unchanged) = %s; refused while faulted = %s; resumes identically after clear_numerical_fault() = %s"
			% [rejection_ok, abort_ok, refused, resumed])
	print("    the other numerical-fault stages (gyroscopic failure, after the solve, after position integration) and every rollback effect are covered by Tests/test_profile_replica.gd")
	if not (ok and identical and rejection_ok and abort_ok and refused and resumed):
		print("    WARNING: the replica differs from the real step; section 3 is not valid.")


func _controlled() -> void:
	var rig: Dictionary = _build(true)
	var world = rig.world
	var controller = rig.controller
	var categories: Array = []
	for c in world.constraints:
		categories.append(_category(c))
	var contact_constraints: int = 0
	for cat in categories:
		contact_constraints += cat
	for i in STATE_FROM:
		world.step()
	# Record the trajectory (the controller is ON while it is recorded).
	var states: Array = []
	var trajectory_faults: int = 0
	for k in STATE_COUNT:
		states.append(_snapshot(world))
		for i in STATE_EVERY:
			if not world.step():
				trajectory_faults += 1
	var scratch: Dictionary = ProfileStep.new_timings()
	# Restore fidelity: the same state stepped twice with the controller off must give identical bodies.
	controller.set_enabled(false)
	_restore(world, states[STATE_COUNT / 2])
	var fidelity_ok: bool = ProfileStep.step_phased(world, scratch, categories, false)
	var first: Array = _positions(world)
	_restore(world, states[STATE_COUNT / 2])
	fidelity_ok = ProfileStep.step_phased(world, scratch, categories, false) and fidelity_ok
	var fidelity: float = _body_distance(first, _positions(world)) if fidelity_ok else NAN
	world.clear_numerical_fault()
	var counts: Array = _contact_counts(world)  # `contact_active` is refreshed by a step: counted right after the fidelity step
	controller.set_enabled(true)
	# Warm-up pairs (discarded).
	for i in WARMUP_PAIRS:
		for arm in [true, false]:
			controller.set_enabled(arm)
			_restore(world, states[i % STATE_COUNT])
			if not ProfileStep.step_phased(world, ProfileStep.new_timings(), categories, false):
				world.clear_numerical_fault()
	var on_totals: Array = []
	var off_totals: Array = []
	var diffs: Array = []
	var per_phase: Dictionary = {true: {}, false: {}}
	for arm in [true, false]:
		for phase in PHASES:
			per_phase[arm][phase] = []
	var pair_index: int = 0
	var attempts: int = 0
	var aborted: int = 0  # attempts that ended in a numerical fault (rolled back by the world's _abort_step)
	var refused: int = 0  # attempts refused by preflight
	var dropped_pairs: int = 0
	for k in STATE_COUNT:
		for rep in SAMPLES:
			var order: Array = [true, false] if (pair_index % 2 == 0) else [false, true]
			pair_index += 1
			var pair: Dictionary = {}
			var pair_ok: bool = true
			for arm in order:
				controller.set_enabled(arm)
				_restore(world, states[k])
				var t: Dictionary = ProfileStep.new_timings()
				var rejected_before: int = world.rejected_step_count
				attempts += 1
				if ProfileStep.step_phased(world, t, categories, false):
					pair[arm] = t
				else:
					# Not a sample: its partial timings are dropped, and so is the other arm's sample of this pair.
					pair_ok = false
					if world.numerical_fault != "":
						aborted += 1
					if world.rejected_step_count > rejected_before:
						refused += 1
					world.clear_numerical_fault()
			if pair_ok:
				for arm in [true, false]:
					for phase in PHASES:
						per_phase[arm][phase].append(pair[arm][phase])
				on_totals.append(ProfileStep.total(pair[true]))
				off_totals.append(ProfileStep.total(pair[false]))
				diffs.append(on_totals[-1] - off_totals[-1])
			else:
				dropped_pairs += 1
	controller.set_enabled(true)
	# Fine pass (shares only): contact vs joint, controller on, over every recorded state once.
	var fine: Dictionary = ProfileStep.new_timings()
	var fine_failed: int = 0
	for k in STATE_COUNT:
		_restore(world, states[k])
		var fine_step: Dictionary = ProfileStep.new_timings()
		if ProfileStep.step_phased(world, fine_step, categories, true):
			for key in fine:
				fine[key] += fine_step[key]
		else:
			fine_failed += 1
			world.clear_numerical_fault()
	print("\n[3] CONTROLLED comparison: %d recorded states of ONE world (steps %d to %d of a free-standing motorcycle with the active rider, dt = 1/120 s, solver_iterations = %d),"
			% [STATE_COUNT, STATE_FROM, STATE_FROM + STATE_COUNT * STATE_EVERY, world.config.solver_iterations])
	print("    %d bodies, %d constraints (%d contact / tire patch, %d joints and grips), %d contact constraints active in the mid-trajectory state; %d completed samples per arm (%d states x %d), %d warm-up pairs discarded, on/off order alternated."
			% [world.bodies.size(), world.constraints.size(), contact_constraints, world.constraints.size() - contact_constraints, counts[1], on_totals.size(), STATE_COUNT, SAMPLES, WARMUP_PAIRS])
	print("    state restore fidelity: the same state stepped twice differs by %s m (0 = bit-identical; nan = a fidelity step did not complete)" % [fidelity])
	print("    attempts: %d timed, %d completed (%d pairs); failed attempts: %d aborted by a numerical fault, %d refused by preflight; %d pairs dropped; %d trajectory steps and %d per-constraint-timer steps failed. Every failed attempt is excluded from ALL statistics below."
			% [attempts, attempts - aborted - refused, on_totals.size(), aborted, refused, dropped_pairs, trajectory_faults, fine_failed])
	print("    %-22s %12s %12s %12s %12s" % ["phase (us per step)", "ON median", "ON p95", "OFF median", "OFF p95"])
	for phase in PHASES:
		print("    %-22s %12.0f %12.0f %12.0f %12.0f" % [phase, _median(per_phase[true][phase]), _p95(per_phase[true][phase]), _median(per_phase[false][phase]), _p95(per_phase[false][phase])])
	print("    %-22s %12.0f %12.0f %12.0f %12.0f" % ["TOTAL fixed step", _median(on_totals), _p95(on_totals), _median(off_totals), _p95(off_totals)])
	var controller_median: float = _median(per_phase[true]["controller"])
	print("    paired ON - OFF per sample: median %+.0f us, p95 %+.0f us (%+.1f %% of the OFF median); controller phase alone: median %.0f us = %.1f %% of the ON step, %.1f %% of the 8333 us budget"
			% [_median(diffs), _p95(diffs), _median(diffs) / _median(off_totals) * 100.0, controller_median, controller_median / _median(on_totals) * 100.0, controller_median / 8333.0 * 100.0])
	var pre_on: float = _median(per_phase[true]["preflight"])
	var pre_off: float = _median(per_phase[false]["preflight"])
	print("    preflight (includes RiderController.validate() every step): ON %.0f us, OFF %.0f us" % [pre_on, pre_off])
	var prep: float = float(fine["prepare_contact"] + fine["prepare_joint"])
	var solve: float = float(fine["solve_contact"] + fine["solve_joint"])
	print("    constraint shares (per-constraint timers, controller ON, %d states; timer overhead included): prepare contact %.0f %%, joints %.0f %%; physical solve contact %.0f %%, joints %.0f %%"
			% [STATE_COUNT, 100.0 * fine["prepare_contact"] / maxf(prep, 1.0), 100.0 * fine["prepare_joint"] / maxf(prep, 1.0), 100.0 * fine["solve_contact"] / maxf(solve, 1.0), 100.0 * fine["solve_joint"] / maxf(solve, 1.0)])
	print("    reading: ON and OFF start from bit-identical states, so (ON - OFF) is the cost of running the controller (its apply_forces phase plus the effect of its torques on that one step); it is not a comparison of two evolved rides.")


# --- 4. Evolved-state totals ---

func _evolved() -> void:
	var samples: Dictionary = {false: [], true: []}
	var aborted: int = 0
	var refused: int = 0
	var last: Dictionary = {}
	for rep in EVOLVED_REPS:
		for active in [false, true]:
			var rig: Dictionary = _build(active)
			var world = rig.world
			for i in EVOLVED_STEPS:
				var rejected_before: int = world.rejected_step_count
				var t0: int = Time.get_ticks_usec()
				var ok: bool = world.step()
				var elapsed: int = Time.get_ticks_usec() - t0
				if not ok:
					# A failed attempt is not a timing sample (an aborted step stopped partway; a refused one did almost nothing).
					if world.numerical_fault != "":
						aborted += 1
					elif world.rejected_step_count > rejected_before:
						refused += 1
				elif i >= EVOLVED_TIMED_FROM:
					samples[active].append(elapsed)
			last[active] = rig
	print("\n[4] Evolved-state totals, for context only (NOT a controlled comparison): each rider runs %d steps (2 s) from the build pose; steps %d..%d timed, %d completed samples (passive) / %d (active); failed attempts (excluded from the statistics): %d aborted by a numerical fault, %d refused by preflight."
			% [EVOLVED_STEPS, EVOLVED_TIMED_FROM, EVOLVED_STEPS, samples[false].size(), samples[true].size(), aborted, refused])
	for active in [false, true]:
		var list: Array = samples[active]
		var counts: Array = _contact_counts(last[active].world)
		print("    %s rider: step median %.2f ms, p95 %.2f ms; %d constraints, %d force providers; contact constraints %d (%d active at the end)"
				% ["ACTIVE " if active else "PASSIVE", _median(list) / 1000.0, _p95(list) / 1000.0, last[active].world.constraints.size(), last[active].world.force_providers.size(), counts[0], counts[1]])
	var worst: float = 0.0
	for name in last[true].rider.bodies:
		worst = maxf(worst, (last[true].rider.bodies[name].position - last[false].rider.bodies[name].position).length())
	print("    the two states have diverged: the largest rider body position difference after %d steps is %.3f m, so these totals include different physics and say nothing about the controller's own cost (see [3])." % [EVOLVED_STEPS, worst])
