extends RefCounted
## The phase-timed copy of one SimWorld fixed step used by Tools/rider_profile.gd, kept in its own file so that Tests/test_profile_replica.gd can run it
## next to the real world.step() (extraction local to the profiling tool; no simulation code changed). Pure statics, scene-tree independent.

const SimIntegrator = preload("res://Simulation/Core/sim_integrator.gd")
const RiderController = preload("res://Simulation/Rider/rider_controller.gd")

const PHASES: Array = ["preflight", "setup_gravity", "controller", "other_providers", "integrate_velocities", "state_validation", "constraint_prepare", "solve_physical", "solve_split", "finish", "integrate_positions", "publish"]


## One fixed step, in the same order as SimWorld.step() (preflight, then _step_unchecked), with a timer around each phase. `t` receives microseconds per
## phase. With `fine`, every constraint's prepare / solve is timed on its own and added to t["prepare_contact"], ["prepare_joint"], ["solve_contact"],
## ["solve_joint"] (the per-constraint timer adds overhead, so `fine` figures are for shares only).
##
## Semantics are those of SimWorld.step() (Stage 2.1 correction; Tests/test_profile_replica.gd compares them against the real step):
##  * Returns true only for a completed, published step. A refused or aborted step returns false and `t` then holds PARTIAL timings: the caller must
##    discard it, never count it as a sample.
##  * preflight() fails: nothing changes except world.rejected_step_count += 1, as in SimWorld.step().
##  * A numerical fault (the implicit gyroscopic solve failing, or an invalid state after the velocity integration, after the constraint solve or after
##    the position integration) calls the world's own _abort_step() with the message and stage context of SimWorld._step_unchecked(): bodies restored,
##    accumulators and split velocities cleared, constraint warm-start state reset, fault recorded; nothing is published, step_count and
##    simulation_time do not advance, and the world refuses further steps until clear_numerical_fault(). The rollback is not reimplemented here.
##  * The three state validations keep their real places and order (after the velocity integration, after the solve and before the position
##    integration, after the position integration and before publishing) and all three are timed into t["state_validation"].
static func step_phased(world, t: Dictionary, categories: Array, fine: bool) -> bool:
	var mark: int = Time.get_ticks_usec()
	if not world.preflight():
		world.rejected_step_count += 1
		return false
	var now: int = Time.get_ticks_usec()
	t["preflight"] += now - mark
	mark = now
	var config = world.config
	var dt: float = config.fixed_timestep
	for body in world.bodies:
		body.previous_state.capture_from(body)
	for body in world.bodies:
		if not body.is_static():
			body.apply_force(config.gravity * body.mass)
	now = Time.get_ticks_usec()
	t["setup_gravity"] += now - mark
	for provider in world.force_providers:
		if provider.enabled:
			mark = Time.get_ticks_usec()
			provider.apply_forces(dt, config)
			now = Time.get_ticks_usec()
			t["controller" if provider is RiderController else "other_providers"] += now - mark
	mark = Time.get_ticks_usec()
	for body in world.bodies:
		if not SimIntegrator.integrate_velocities(body, dt):
			world._abort_step("body %d (%s): implicit gyroscopic solve failed (non-finite input or no convergence, |w| dt = %s)" % [body.id, body.body_name, body.angular_velocity.length() * dt])
			return false
		body.clear_split_velocity()
	now = Time.get_ticks_usec()
	t["integrate_velocities"] += now - mark
	mark = now
	var fault: String = world._invalid_state_description(true)
	now = Time.get_ticks_usec()
	t["state_validation"] += now - mark
	if fault != "":
		world._abort_step(fault + " after velocity integration (before the constraint solve)")
		return false
	# ConstraintSolver.solve, copied.
	var constraints: Array = world.constraints
	var active: Array = []
	var active_category: Array = []
	mark = Time.get_ticks_usec()
	for i in constraints.size():
		var c = constraints[i]
		if c.enabled:
			if fine:
				var p0: int = Time.get_ticks_usec()
				c.prepare(dt, config)
				t["prepare_contact" if categories[i] == 1 else "prepare_joint"] += Time.get_ticks_usec() - p0
			else:
				c.prepare(dt, config)
			active.append(c)
			active_category.append(categories[i])
	now = Time.get_ticks_usec()
	t["constraint_prepare"] += now - mark
	mark = now
	for iteration in config.solver_iterations:
		if fine:
			for j in active.size():
				var s0: int = Time.get_ticks_usec()
				active[j].solve_iteration()
				t["solve_contact" if active_category[j] == 1 else "solve_joint"] += Time.get_ticks_usec() - s0
		else:
			for c in active:
				c.solve_iteration()
	now = Time.get_ticks_usec()
	t["solve_physical"] += now - mark
	mark = now
	for c in active:
		c.body_a.clear_split_velocity()
		c.body_b.clear_split_velocity()
	for iteration in config.solver_iterations:
		for c in active:
			c.solve_split_iteration()
	now = Time.get_ticks_usec()
	t["solve_split"] += now - mark
	mark = now
	for c in active:
		c.finish()
	now = Time.get_ticks_usec()
	t["finish"] += now - mark
	mark = now
	fault = world._invalid_state_description(false)
	now = Time.get_ticks_usec()
	t["state_validation"] += now - mark
	if fault != "":
		world._abort_step(fault + " after the constraint solve")
		return false
	mark = now
	for body in world.bodies:
		SimIntegrator.integrate_positions(body, dt)
		body.clear_split_velocity()
	now = Time.get_ticks_usec()
	t["integrate_positions"] += now - mark
	mark = now
	fault = world._invalid_state_description(true)
	now = Time.get_ticks_usec()
	t["state_validation"] += now - mark
	if fault != "":
		world._abort_step(fault + " after position integration")
		return false
	mark = now
	for body in world.bodies:
		body.published_state.capture_from(body)
		body.clear_accumulators()
	world.step_count += 1
	world.simulation_time += dt
	t["publish"] += Time.get_ticks_usec() - mark
	return true


static func new_timings() -> Dictionary:
	var t: Dictionary = {}
	for phase in PHASES:
		t[phase] = 0
	for key in ["prepare_contact", "prepare_joint", "solve_contact", "solve_joint"]:
		t[key] = 0
	return t


static func total(t: Dictionary) -> int:
	var sum: int = 0
	for phase in PHASES:
		sum += t[phase]
	return sum


