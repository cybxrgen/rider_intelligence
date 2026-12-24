extends SceneTree
## A/B measurement of the experimental muscle elbow (M3 Stage 3A) against the PD elbow:
##
##   godot --headless --path <project_dir> --script res://Tools/rider_muscle_profile.gd
##
## Two identically built riders (same motorcycle, same rider, same joints, same dt = 1/120 s and solver configuration); they differ ONLY in the actuator of
## `elbow_r` (RiderJointActuator against RiderMuscleActuator). The corrected Stage 2.1 phase-timed step (Tools/rider_profile_step.gd, unchanged) is used.
##   1. Actuator microbenchmark: elbow_r.apply(dt) alone (no solver), warm-up, batches, mean / median / p95 per call, PD against muscle.
##   2. CONTROLLED step cost: a trajectory of identical physical states is recorded; each state is restored into BOTH worlds (bodies' pose and velocity, constraint
##      row impulses) and the same fixed step is timed in each (alternating order; the muscle's activation is reset to rest before every sample so that both
##      start from the same actuator state). Per-phase medians and p95, paired muscle - PD differences. A refused or aborted attempt is never a sample: it is
##      counted separately and its pair is dropped.
##   3. TRACKING with identical commands (evolved, both from the build pose): hold, +0.3 rad at 0.4 s, -0.2 rad at 1.4 s. Tracking error, rise time, saturation
##      frequency, muscle tension and activation, chatter (mean |change of the elbow rate| per step), other joints, grips.
##   4. Derivative-gain sensitivity of the muscle pair (why kd_scale defaults to 0.25): chatter and saturation for kd x 1, x 0.5, x 0.25 on a -0.3 rad step.
## Headless GDScript on whatever machine runs it: read the structure and the ratios, not the absolute numbers. Timer resolution 1 us.

const SimWorld = preload("res://Simulation/Core/sim_world.gd")
const MotorcyclePrototype = preload("res://Simulation/Motorcycle/motorcycle_prototype.gd")
const MotorcycleBuilder = preload("res://Simulation/Motorcycle/motorcycle_builder.gd")
const RiderBuilder = preload("res://Simulation/Rider/rider_builder.gd")
const RiderSpec = preload("res://Simulation/Rider/rider_spec.gd")
const RiderActuatorConfig = preload("res://Simulation/Rider/rider_actuator_config.gd")
const MuscleRig = preload("res://Tests/muscle_rig.gd")
const ProfileStep = preload("res://Tools/rider_profile_step.gd")

const MICRO_WARMUP: int = 400
const MICRO_BATCHES: int = 30
const MICRO_CALLS: int = 100
const STATE_FROM: int = 60
const STATE_EVERY: int = 3
const STATE_COUNT: int = 40
const SAMPLES: int = 4
const WARMUP_PAIRS: int = 30
const TRACK_STEPS: int = 288


func _init() -> void:
	print("rider_muscle_profile: fixed timestep 1/120 s (budget 8.33 ms per step); Godot %s" % Engine.get_version_info()["string"])
	_micro()
	_controlled()
	_tracking()
	_coupling(true)
	_coupling(false)
	_sweep()
	_gain_scan()
	quit()


# --- Helpers ---

func _build(muscle: bool) -> Dictionary:
	var world: SimWorld = SimWorld.new()
	var bike = MotorcycleBuilder.build(MotorcyclePrototype.config_with_patches(), world)
	var cfg = RiderActuatorConfig.new()
	cfg.experimental_muscle_elbow_r = muscle
	var spec: RiderSpec = RiderSpec.new()
	spec.actuator_config = cfg
	var rider = RiderBuilder.build(bike, spec)
	return {"world": world, "rider": rider, "controller": rider.controller, "actuator": rider.controller.actuators["elbow_r"], "zeros": _zeros(world)}


func _zeros(world) -> Array:
	var z: Array = []
	z.resize(world.constraints.size())
	z.fill(0)
	return z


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


func _mean(values: Array) -> float:
	var s: float = 0.0
	for v in values:
		s += v
	return s / maxf(1.0, values.size())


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


# --- 1. Actuator microbenchmark ---

func _micro() -> void:
	print("\n[1] elbow_r.apply(dt) alone (no solver; %d warm-up calls, %d batches of %d calls; a +0.3 rad target is set so both do real work):" % [MICRO_WARMUP, MICRO_BATCHES, MICRO_CALLS])
	var rows: Array = []
	for muscle in [false, true]:
		var rig: Dictionary = _build(muscle)
		for i in 60:
			rig.world.step()
		var a = rig.actuator
		a.set_target_angle(a.limit_target_angle(0.3))
		var dt: float = 1.0 / 120.0
		for i in MICRO_WARMUP:
			a.apply(dt)
		var per_call: Array = []
		for batch in MICRO_BATCHES:
			var t0: int = Time.get_ticks_usec()
			for i in MICRO_CALLS:
				a.apply(dt)
			per_call.append(float(Time.get_ticks_usec() - t0) / MICRO_CALLS)
			for body in rig.controller._bodies:
				body.clear_accumulators()
		rows.append([muscle, _mean(per_call), _median(per_call), _p95(per_call)])
	for r in rows:
		print("    %-16s mean %.1f us, median %.1f us, p95 %.1f us per call" % ["muscle pair" if r[0] else "joint PD", r[1], r[2], r[3]])
	print("    muscle - PD: median %+.1f us per fixed step (%.2f %% of the 8333 us budget)" % [rows[1][2] - rows[0][2], (rows[1][2] - rows[0][2]) / 83.33])


# --- 2. Controlled step cost ---

func _controlled() -> void:
	var pd: Dictionary = _build(false)
	var mu: Dictionary = _build(true)
	# Record a trajectory of the PD world with a +0.3 rad elbow command (the same physical states are restored into both worlds).
	for i in STATE_FROM:
		pd.world.step()
	pd.controller.pose.transition_joint("elbow_r", 0.3, 0.4)
	var states: Array = []
	var trajectory_faults: int = 0
	for k in STATE_COUNT:
		states.append(_snapshot(pd.world))
		for i in STATE_EVERY:
			if not pd.world.step():
				trajectory_faults += 1
	mu.controller.pose.transition_joint("elbow_r", 0.3, 0.4)
	var attempts: int = 0
	var aborted: int = 0
	var refused: int = 0
	var dropped: int = 0
	var totals: Dictionary = {false: [], true: []}
	var controller_phase: Dictionary = {false: [], true: []}
	var phases: Dictionary = {false: {}, true: {}}
	for arm in [false, true]:
		for phase in ProfileStep.PHASES:
			phases[arm][phase] = []
	var diffs: Array = []
	var rigs: Dictionary = {false: pd, true: mu}
	var pair_index: int = 0
	for round in 2:  # round 0: warm-up pairs (discarded), round 1: timed
		var count: int = WARMUP_PAIRS if round == 0 else STATE_COUNT * SAMPLES
		for n in count:
			var k: int = (n / (1 if round == 0 else SAMPLES)) % STATE_COUNT
			var order: Array = [false, true] if pair_index % 2 == 0 else [true, false]
			pair_index += 1
			var pair: Dictionary = {}
			var pair_ok: bool = true
			for arm in order:
				var rig: Dictionary = rigs[arm]
				_restore(rig.world, states[k])
				if arm:
					rig.actuator.reset_runtime_state()  # muscle at rest: both arms start from the same actuator state
				var t: Dictionary = ProfileStep.new_timings()
				var rejected_before: int = rig.world.rejected_step_count
				if round == 1:
					attempts += 1
				if ProfileStep.step_phased(rig.world, t, rig.zeros, false):
					pair[arm] = t
				else:
					pair_ok = false
					if round == 1:
						if rig.world.numerical_fault != "":
							aborted += 1
						if rig.world.rejected_step_count > rejected_before:
							refused += 1
					rig.world.clear_numerical_fault()
			if round == 1:
				if pair_ok:
					for arm in [false, true]:
						totals[arm].append(ProfileStep.total(pair[arm]))
						controller_phase[arm].append(pair[arm]["controller"])
						for phase in ProfileStep.PHASES:
							phases[arm][phase].append(pair[arm][phase])
					diffs.append(totals[true][-1] - totals[false][-1])
				else:
					dropped += 1
	print("[2] CONTROLLED step cost: %d recorded states (steps %d to %d of the PD world, +0.3 rad elbow command), the SAME states restored into the PD world and the muscle world;" % [STATE_COUNT, STATE_FROM, STATE_FROM + STATE_COUNT * STATE_EVERY])
	print("    %d bodies, %d constraints, dt = 1/120 s, solver_iterations = %d, identical collision configuration; %d timed attempts per arm, %d warm-up pairs discarded, on/off order alternated."
			% [pd.world.bodies.size(), pd.world.constraints.size(), pd.world.config.solver_iterations, attempts / 2, WARMUP_PAIRS])
	print("    completed pairs %d; failed attempts: %d aborted by a numerical fault, %d refused by preflight; %d pairs dropped; %d trajectory steps failed. Failed attempts are excluded from ALL statistics."
			% [totals[true].size(), aborted, refused, dropped, trajectory_faults])
	print("    %-24s %12s %12s %12s %12s" % ["us per step", "PD median", "PD p95", "muscle median", "muscle p95"])
	for phase in ["controller", "constraint_prepare", "solve_physical", "solve_split", "integrate_velocities", "integrate_positions", "preflight"]:
		print("    %-24s %12.0f %12.0f %12.0f %12.0f" % [phase, _median(phases[false][phase]), _p95(phases[false][phase]), _median(phases[true][phase]), _p95(phases[true][phase])])
	print("    %-24s %12.0f %12.0f %12.0f %12.0f" % ["TOTAL fixed step", _median(totals[false]), _p95(totals[false]), _median(totals[true]), _p95(totals[true])])
	print("    paired muscle - PD per sample: median %+.0f us, p95 %+.0f us (%+.1f %% of the PD median); whole-controller phase %.0f us (PD) -> %.0f us (muscle): %+.0f us"
			% [_median(diffs), _p95(diffs), 100.0 * _median(diffs) / _median(totals[false]), _median(controller_phase[false]), _median(controller_phase[true]), _median(controller_phase[true]) - _median(controller_phase[false])])


# --- 3. Tracking ---

func _tracking() -> void:
	print("\n[3] TRACKING, identical commands, both worlds from the build pose, %d steps (2.4 s): hold, +0.3 rad at 0.4 s (0.4 s transition), -0.2 rad at 1.4 s:" % TRACK_STEPS)
	var results: Dictionary = {}
	for muscle in [false, true]:
		var rig: Dictionary = _build(muscle)
		var a = rig.actuator
		var joint = rig.rider.joints["elbow_r"]
		var ok: bool = true
		var errors: Array = []
		var chatter: Array = []
		var sat: int = 0
		var tension: Array = []
		var act_f: Array = []
		var act_e: Array = []
		var gen_peak: float = 0.0
		var theta_at_step: float = 0.0
		var t63: float = -1.0
		var prev_rate: float = 0.0
		var peak_over: float = 0.0
		var min_angle: float = INF
		var max_angle: float = -INF
		for i in TRACK_STEPS:
			if i == 48:
				rig.controller.pose.transition_joint("elbow_r", 0.3, 0.4)
			if i == 168:
				rig.controller.pose.transition_joint("elbow_r", -0.2, 0.4)
			ok = rig.world.step() and ok
			a.measure()
			var rate: float = joint.angle_rate()
			if i == 48:
				theta_at_step = a.actual_angle
			if i >= 48:
				errors.append(a.error_magnitude)
				if t63 < 0.0 and a.actual_angle >= theta_at_step + 0.63 * 0.3 and i < 168:
					t63 = (i - 48) / 120.0
				if i < 168:
					peak_over = maxf(peak_over, a.actual_angle - 0.3)
				chatter.append(absf(rate - prev_rate))
			min_angle = minf(min_angle, a.actual_angle)
			max_angle = maxf(max_angle, a.actual_angle)
			sat += 1 if (i >= 48 and a.saturated) else 0
			if muscle:
				tension.append(maxf(a.flexor.tension, a.extensor.tension))
				act_f.append(a.flexor.activation)
				act_e.append(a.extensor.activation)
				gen_peak = maxf(gen_peak, absf(a.generalized_torque))
			prev_rate = rate
		var worst_other: float = 0.0
		for name in rig.controller.actuators:
			if name != "elbow_r":
				rig.controller.actuators[name].measure()
				worst_other = maxf(worst_other, rig.controller.actuators[name].error_magnitude)
		var rms: float = 0.0
		for e in errors:
			rms += e * e
		rms = sqrt(rms / maxf(1.0, errors.size()))
		var peak_err: float = 0.0
		for e in errors:
			peak_err = maxf(peak_err, e)
		print("    %-11s numerical faults: %s; steps 48..288: tracking error rms %.3f rad, peak %.3f rad, last %.3f rad; 63%% of the commanded +0.3 rad change reached in %s s; peak angle above the +0.3 target %.3f rad (the load flexes the arm past the target); elbow range %.2f..%.2f"
				% ["muscle pair" if muscle else "joint PD", "none" if ok else "YES", rms, peak_err, errors[-1], ("%.2f" % t63) if t63 >= 0.0 else "not reached", maxf(0.0, peak_over), min_angle, max_angle])
		print("                (free motorcycle: see [3a]/[3b] for when it topples)  saturated on %d of %d steps (%.1f %%); chatter mean |d rate| %.2f rad/s per step; other joints worst error %.3f rad; hands gripping %d"
				% [sat, errors.size(), 100.0 * sat / errors.size(), _mean(chatter), worst_other, rig.rider.hands_gripped()])
		if muscle:
			print("                muscle tension peak %.0f N, median %.0f N, mean %.0f N; activation flexor peak %.2f mean %.2f, extensor peak %.2f mean %.2f; generalized torque peak %.1f N m (limit 45); geometry faults %d / %d"
					% [_max(tension), _median(tension), _mean(tension), _max(act_f), _mean(act_f), _max(act_e), _mean(act_e), gen_peak, a.flexor.geometry_fault_count, a.extensor.geometry_fault_count])
		results[muscle] = errors
	print("    The muscle pair is not required to reproduce the PD response: the PD actuator's inertia clamp holds its effective elbow gains below the configured ones, the muscle pair runs kp = 150 (existing) and kd = 2 (0.25 x the existing 8).")


func _max(values: Array) -> float:
	var m: float = 0.0
	for v in values:
		m = maxf(m, v)
	return m


# --- 3a / 3b. Per-joint coupling, endpoint forces, hinge loads, request / capacity / output ---

func _coupling(held: bool) -> void:
	print("\n[3%s] COUPLING, %s motorcycle, muscle against PD from the build pose, 2.4 s per run, elbow_r command at 0.4 s. Errors in rad as PD / muscle; sat and lim = steps of 288." % ["a" if held else "b", "HELD" if held else "FREE"])
	var order: int = 0
	for target in [0.0, 0.3, -0.3]:
		var runs: Dictionary = {}
		var roll: Dictionary = {}
		for muscle in ([false, true] if order % 2 == 0 else [true, false]):
			var rig: Dictionary = _build(muscle)
			if held:
				MuscleRig.hold_motorcycle(rig.world, rig.rider.motorcycle, rig.controller)
			runs[muscle] = MuscleRig.run(rig, target)
			roll[muscle] = rad_to_deg(asin(clampf((rig.rider.motorcycle.chassis.orientation * Vector3.RIGHT).y, -1.0, 1.0)))
		order += 1
		print("  target %+.1f: faults '%s' / '%s', grips %d / %d, feet %d / %d, final roll %.1f / %.1f deg" % [target, runs[false].fault, runs[true].fault, runs[false].grips, runs[true].grips, runs[false].feet, runs[true].feet, roll[false], roll[true]])
		print("    %-11s %-13s %-13s %-13s %-9s %-9s" % ["joint", "rms", "p95", "peak", "sat", "lim"])
		for name in runs[true].errors:
			var p: Array = runs[false].errors[name]
			var m: Array = runs[true].errors[name]
			print("    %-11s %.3f/%.3f   %.3f/%.3f   %.3f/%.3f   %3d/%-3d   %3d/%-3d" % [name, MuscleRig.rms(p), MuscleRig.rms(m), MuscleRig.percentile95(p), MuscleRig.percentile95(m), p.max(), m.max(),
				runs[false].saturated[name], runs[true].saturated[name], runs[false].limited[name], runs[true].limited[name]])
		print("    elbow_r loading, peak | p95 of the magnitude (PD then muscle):")
		for key in ["flexor_n", "extensor_n", "force_n", "flexor_nm", "extensor_nm", "net_nm", "anchor_m", "axis_rad", "anchor_speed", "anchor_ns", "axis_nms", "limit_nms", "motor_nms"]:
			var line: String = "      %-13s" % key
			for muscle in [false, true]:
				var values: Array = runs[muscle].elbow[key].map(func(v): return absf(v))
				line += "  %s" % ("%11.5f | %-11.5f" % [values.max(), MuscleRig.percentile95(values)] if not values.is_empty() else "%25s" % "-")
			print(line)


# --- 3c. Geometry sweep over the whole hinge range ---

func _sweep() -> void:
	var rig: Dictionary = _build(true)
	var a = rig.actuator
	var joint = rig.rider.joints["elbow_r"]
	var fore = rig.rider.bodies["forearm_r"]
	var build_flexion: float = acos(clampf(-(joint.body_a.orientation * Vector3.UP).dot(-(fore.orientation * Vector3.UP)), -1.0, 1.0))
	print("\n[3c] GEOMETRY SWEEP. Hinge %.4f..%.4f rad; build pose = %.2f deg of flexion; supported %.4f..%.4f rad = %.1f..%.1f deg of flexion."
		% [joint.lower_limit, joint.upper_limit, rad_to_deg(build_flexion), a.supported_lower, a.supported_upper, rad_to_deg(build_flexion + a.supported_lower), rad_to_deg(build_flexion + a.supported_upper)])
	print("    full 0.5 deg sweep in user://elbow_geometry_sweep.csv; every 10th row and the validity changes below (fV at hinge rate -3 / 0 / +3 rad/s; capacities at rate 0)")
	var csv: FileAccess = FileAccess.open("user://elbow_geometry_sweep.csv", FileAccess.WRITE)
	csv.store_line("flexion_deg,muscle,length_m,norm_length,moment_arm_m,fL,fV_-3,fV_0,fV_+3,force_capacity_N,torque_capacity_Nm,valid")
	var theta: float = joint.lower_limit
	var previous: String = ""
	var index: int = 0
	while true:
		var pivot: Vector3 = joint.world_anchor_a()
		var axis: Vector3 = joint.world_axis_a()
		var q: Quaternion = Quaternion(axis, theta - joint.angle())
		fore.position = pivot + q * (fore.position - pivot)
		fore.orientation = (q * fore.orientation).normalized()
		var deg: float = rad_to_deg(build_flexion + theta)
		var valid: String = ""
		var line: String = "    %6.1f" % deg
		for m in [a.flexor, a.extensor]:
			var fv: Array = []
			for rate in [-3.0, 3.0, 0.0]:  # 0 last: the values left in the muscle are the static ones
				fore.angular_velocity = axis * rate
				fore.linear_velocity = (axis * rate).cross(fore.position - pivot)
				m.update_geometry(axis, pivot, a.min_moment_arm)
				fv.append(m.force_velocity)
			var row: Array = [deg, m.muscle_name, m.length, m.norm_length, m.moment_arm, m.force_length, fv[0], fv[2], fv[1], m.capacity, m.torque_capacity, m.geometry_ok]
			csv.store_csv_line(PackedStringArray(row.map(func(v): return str(v))))
			valid += "1" if m.geometry_ok else "0"
			line += "  | %s L %.3f l %.2f r %+.4f fL %.2f fV %.2f/%.2f/%.2f F %4.0f T %+5.1f %s" % [m.muscle_name.left(1), m.length, m.norm_length, m.moment_arm, m.force_length, fv[0], fv[2], fv[1], m.capacity, m.torque_capacity, "ok" if m.geometry_ok else "OFF"]
		if index % 20 == 0 or valid != previous:
			print(line)
		previous = valid
		index += 1
		if theta >= joint.upper_limit:
			break
		theta = minf(theta + deg_to_rad(0.5), joint.upper_limit)  # the exact upper limit is a row: the flexor switches off only there


# --- 4. Derivative-gain sensitivity ---

func _gain_scan() -> void:
	print("\n[4] kd sensitivity of the muscle pair (-0.3 rad step at 0.4 s, steps 144..288; kp x 1 in every run; the existing elbow kd is 8):")
	for kd_scale in [1.0, 0.5, 0.25]:
		var world: SimWorld = SimWorld.new()
		var bike = MotorcycleBuilder.build(MotorcyclePrototype.config_with_patches(), world)
		var cfg = RiderActuatorConfig.new()
		cfg.experimental_muscle_elbow_r = true
		cfg.muscle_elbow_r_config().kd_scale = kd_scale
		var spec: RiderSpec = RiderSpec.new()
		spec.actuator_config = cfg
		var rider = RiderBuilder.build(bike, spec)
		var a = rider.controller.actuators["elbow_r"]
		var ok: bool = true
		var chatter: Array = []
		var sat: int = 0
		var peak_tension: float = 0.0
		var prev_rate: float = 0.0
		for i in TRACK_STEPS:
			if i == 48:
				rider.controller.pose.transition_joint("elbow_r", -0.3, 0.4)
			ok = world.step() and ok
			a.measure()
			if i >= 144:
				chatter.append(absf(a.actual_rate - prev_rate))
				sat += 1 if a.saturated else 0
			peak_tension = maxf(peak_tension, maxf(a.flexor.tension, a.extensor.tension))
			prev_rate = a.actual_rate
		print("    kd x %.2f (kd = %.2f): numerical faults %s; mean |d rate| %.2f rad/s per step; saturated on %d of %d steps; tension peak %.0f N" % [kd_scale, a.kd, "none" if ok else "YES", _mean(chatter), sat, chatter.size(), peak_tension])
