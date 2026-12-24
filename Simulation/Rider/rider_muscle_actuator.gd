extends "res://Simulation/Rider/rider_actuator.gd"
## Antagonistic elbow muscle pair (M3 Stage 3A PROTOTYPE, experimental, opt-in): an elbow flexor and an elbow extensor (RiderMuscle) spanning the existing
## upper-arm / forearm hinge, implementing the RiderActuator contract so that RiderPoseController and RiderController drive it exactly like the joint PD.
## Only `elbow_r` is built this way, only when RiderActuatorConfig.experimental_muscle_elbow_r is true. The two muscles are internal components of this ONE
## actuator (not force providers). Simplified straight lines of action with ILLUSTRATIVE parameters: not anatomy, not calibrated human data. No tendon
## compliance, wrapping, biarticular muscle or multi-joint recruitment.
##
## ---- What it does each fixed step (apply) ----
##  1. Commit or discard the staged activation (see "Activation commit").
##  2. Measure the hinge: angle theta, rate omega (hinge.angle() / angle_rate()), error against target_angle / target_velocity (set by the pose controller
##     through the contract, limited by the joint's limits as for the PD).
##  3. Requested generalized torque from the SAME PD law and the existing elbow gains (RiderActuatorConfig elbow region, scaled by kp_scale / kd_scale):
##       tau_req = kp (target_angle - theta) + kd (target_velocity - omega),  tau_d = clamp(tau_req, -max_torque, +max_torque)
##     It is a REQUEST, never applied as a torque: only muscle forces act on the bodies.
##  4. Geometry of both muscles (RiderMuscle.update_geometry): length, shortening speed, moment arms r_f (> 0) and r_e (< 0), force-length and
##     force-velocity multipliers, tension capacity at full activation F_i = F_max f_L f_V and the signed torque capacity k_i = r_i F_i.
##  5. Bounded recruitment: activation commands (a_f, a_e) in [0, 1]^2 minimising
##       J = (a_f k_f + a_e k_e - tau_d)^2 + lambda (a_f^2 + a_e^2)
##     (recruit(): deterministic, closed form, see below). A muscle whose geometry is degenerate is switched off (k = 0) and cannot be recruited.
##  6. Activation dynamics (first order, exact exponential update, rise / fall time constants) STAGE the new activations; tension F_i = a_i F_i(capacity).
##  7. Physical output: tau = r_f F_f + r_e F_e applied as +tau a on the forearm and -tau a on the upper arm (a = world hinge axis). No endpoint forces:
##     large opposing point forces fed the integrator's gyroscopic solve before the joint solve and made the elbows flare (ARCHITECTURE.md,
##     "Elbow muscle force application"). No direct change of any pose or velocity.
## ---- Recruitment (two variables, box constraints) ----
##  J is a strictly convex quadratic (lambda > 0), so its minimum over the box is unique and is a KKT point: either interior, or on an edge (one activation
##  fixed at 0 or 1, the other the clamped 1-D optimum a_j = clamp((tau_d - k_i a_i) k_j / (k_j^2 + lambda), 0, 1)), or a corner. recruit() evaluates the
##  unconstrained optimum a = tau_d (k_f, k_e) / (k_f^2 + k_e^2 + lambda) (when it lies in the box) and the four edge optima, and returns the candidate of lowest J.
##  Since k_f >= 0 >= k_e, a positive request recruits only the flexor, a negative one only the extensor, and the weight lambda never lets both pull against
##  each other: co-contraction is discouraged, not just allowed. lambda is also a ridge: for an unsaturated request the steady torque is
##  tau_d k^2 / (k^2 + lambda), so lambda << k^2 (default 0.25 against k ~ 30 to 45 N m: 0.03 %) costs almost nothing, while a large lambda recruits less than
##  asked (at lambda = k^2 only half of the request).
## ---- Activation commit ----
##  SimWorld._abort_step restores bodies, clears accumulators and resets constraint warm starts but does not know provider state. The activation is
##  persistent, so apply() only STAGES the new activations together with the world step index they were computed in (world_step, written by
##  RiderController). At the next apply(): if the world's step count advanced, the previous step completed and the staged activations are committed; if it
##  did not (the attempt aborted, or was refused later in the same step), they are discarded and the update is recomputed from the committed activation, so a
##  failed attempt never consumes an activation time step and one world step never advances the activation twice. world_step < 0 (no controller): every
##  apply() is treated as a completed step. Disabling the actuator (or the controller) relaxes both muscles to zero activation.
## ---- Safety ----
##  Invalid live configuration (RiderMuscleConfig rules, kp / kd / max_torque / limit_margin as for the PD): no output, fault_count + 1, staged activation
##  discarded; RiderController.validate() reports it to SimWorld.preflight(). A non-finite state or request: the same. A degenerate muscle geometry
##  (wrong-sign or too small moment arm, path shorter than 0.1 mm) switches only that muscle off for the step (geometry_fault_count) and is visible in
##  diagnostic(); the actuator then reports saturation because the request cannot be met. It never produces the opposite torque.
## ---- Stability ----
##  The PD's inertia clamp (direct-torque assumptions) is not used. The force bound (F_max, activation <= 1) bounds the torque, the exact exponential
##  activation update is stable for any dt, and the closed loop with the activation lag was assessed by simulation (Tests/test_rider_muscle_actuator.gd,
##  Tools/rider_muscle_profile.gd): see Documentation/ARCHITECTURE.md, "M3 Stage 3A".
## ---- Reporting ----
##  Three torques, all N m about the hinge: request_limit() = max_torque bounds desired_torque; output_limit() = capacity_envelope bounds
##  output_magnitude(); generalized_torque is what was achieved. request_clamped and capacity_saturated report the two shortfalls separately.
##  Targets are limited to [supported_lower, supported_upper] (refresh_supported_range); outside_range reports a disturbance beyond it.
##  `torque` / `torque_magnitude` stay zero (no torque is applied). generalized_torque is the torque about the hinge the applied tensions produce
##  (sum r_i F_i, applied as a torque pair), desired_torque the request, command_* / activation the two activations. output_magnitude()
##  = |generalized_torque|.

const RiderActuatorConfig = preload("res://Simulation/Rider/rider_actuator_config.gd")
const RiderMuscleConfig = preload("res://Simulation/Rider/rider_muscle_config.gd")
const RiderMuscle = preload("res://Simulation/Rider/rider_muscle.gd")

var joint = null
var body_parent = null  # upper arm (origin of both muscles)
var body_child = null   # forearm (insertion of both muscles)
var flexor = null
var extensor = null

# --- Tunables (public; validated live) ---
var kp: float = 0.0
var kd: float = 0.0
var max_torque: float = 0.0
var limit_margin: float = 0.05
var recruitment_lambda: float = 0.0
var min_moment_arm: float = 0.0
var min_torque_capacity: float = 0.0
## Supported hinge range (rad) found by the last refresh_supported_range(); range_valid false = no angle qualifies.
var supported_lower: float = 0.0
var supported_upper: float = 0.0
var range_valid: bool = false

# --- Outputs of the last apply() ---
var actual_rate: float = 0.0
## Requested generalized torque after the torque limit (N m): a request, not an output.
var desired_torque: float = 0.0
## Torque about the hinge produced by the applied tensions (N m), an estimate from forces and moment arms.
var generalized_torque: float = 0.0
## True when the raw request exceeded max_torque (it was clamped).
var request_clamped: bool = false
## Steady-state torque of the recruited commands (N m): what the commands would give with fully developed activations.
var commanded_torque: float = 0.0
## Current force-length-velocity capacity envelope (N m): max(flexor torque capacity, -extensor torque capacity). 0 when no output is possible.
var capacity_envelope: float = 0.0
## The recruited commands cannot deliver the (clamped) request: the muscles lack authority.
var capacity_saturated: bool = false
## The measured angle is outside the supported range (an expected operating limitation, not a fault).
var outside_range: bool = false

var _range_key: PackedFloat64Array = PackedFloat64Array()
var _pending_step: int = -1
var _has_pending: bool = false
var _seen_kp: float = NAN
var _seen_kd: float = NAN
var _seen_max_torque: float = NAN
var _seen_margin: float = NAN
var _seen_lambda: float = NAN
var _seen_min_arm: float = NAN
var _seen_min_torque: float = NAN
var _config_ok: bool = false


# --- Construction ---

## The antagonistic pair spanning `p_joint` (a HingeJoint between the upper arm (body_a) and the forearm (body_b); positive angle = flexion). `values`: the
## elbow region of RiderActuatorConfig (kp, kd, max_torque used); `p_muscle_config`: a RiderMuscleConfig (null = defaults). Null (with an error) when the
## configuration is invalid or the attachment geometry does not give a flexor with a positive and an extensor with a negative moment arm at the build pose.
## Attachments follow RiderSpec: local +Y runs from a segment's low end to its high end (upper arm: elbow -> shoulder, forearm: wrist -> elbow).
static func create(p_name: String, p_joint, values: Dictionary, p_limit_margin: float = 0.05, p_muscle_config = null):
	if p_joint == null or p_joint.body_a == null or p_joint.body_b == null or not (p_joint.has_method("angle") and p_joint.has_method("angle_rate")):
		push_error("RiderMuscleActuator.create('%s'): a hinge joint with two bodies is required." % p_name)
		return null
	if p_muscle_config == null:
		p_muscle_config = RiderMuscleConfig.new()
	var config_errors: PackedStringArray = p_muscle_config.validate()
	if not config_errors.is_empty():
		push_error("RiderMuscleActuator.create('%s'): invalid muscle configuration: %s" % [p_name, "; ".join(config_errors)])
		return null
	var actuator = (load("res://Simulation/Rider/rider_muscle_actuator.gd")).new()
	actuator.joint_name = p_name
	actuator.joint = p_joint
	actuator.body_parent = p_joint.body_a
	actuator.body_child = p_joint.body_b
	actuator.kp = float(values.get("kp", 0.0)) * p_muscle_config.kp_scale
	actuator.kd = float(values.get("kd", 0.0)) * p_muscle_config.kd_scale
	actuator.max_torque = float(values.get("max_torque", 0.0))
	actuator.limit_margin = p_limit_margin
	actuator.recruitment_lambda = p_muscle_config.recruitment_lambda
	actuator.min_moment_arm = p_muscle_config.min_moment_arm
	actuator.min_torque_capacity = p_muscle_config.min_torque_capacity
	# Attachment points from the build-pose geometry. "Inside" = the flexion side: the forearm turns about +a (a = world hinge axis) towards it.
	var pivot: Vector3 = p_joint.world_anchor_a()
	var axis: Vector3 = p_joint.world_axis_a()
	var to_shoulder: Vector3 = p_joint.body_a.orientation * Vector3.UP
	var to_wrist: Vector3 = -(p_joint.body_b.orientation * Vector3.UP)
	var inside_upper: Vector3 = -axis.cross(to_shoulder)
	var inside_fore: Vector3 = axis.cross(to_wrist)
	var f: Dictionary = p_muscle_config.flexor
	var e: Dictionary = p_muscle_config.extensor
	actuator.flexor = RiderMuscle.make("flexor", 1.0, p_joint.body_a, _local(p_joint.body_a, pivot + to_shoulder * f["origin_along"] + inside_upper * f["origin_offset"]),
		p_joint.body_b, _local(p_joint.body_b, pivot + to_wrist * f["insertion_along"] + inside_fore * f["insertion_offset"]), f)
	actuator.extensor = RiderMuscle.make("extensor", -1.0, p_joint.body_a, _local(p_joint.body_a, pivot + to_shoulder * e["origin_along"] + inside_upper * e["origin_offset"]),
		p_joint.body_b, _local(p_joint.body_b, pivot + to_wrist * e["insertion_along"] + inside_fore * e["insertion_offset"]), e)
	var errors: PackedStringArray = actuator.validate()
	if errors.is_empty():
		actuator._update_geometry()
		if not actuator.flexor.geometry_ok:
			errors.append("the flexor's moment arm at the build pose is %s m; it must be at least +%s m (check the attachment points)" % [actuator.flexor.moment_arm, actuator.min_moment_arm])
		if not actuator.extensor.geometry_ok:
			errors.append("the extensor's moment arm at the build pose is %s m; it must be at most -%s m (check the attachment points)" % [actuator.extensor.moment_arm, actuator.min_moment_arm])
		actuator.flexor.geometry_fault_count = 0
		actuator.extensor.geometry_fault_count = 0
		if errors.is_empty() and not actuator.refresh_supported_range():
			errors.append("no hinge angle around the build pose gives both muscles %s N m of isometric torque capacity" % actuator.min_torque_capacity)
	if not errors.is_empty():
		push_error("RiderMuscleActuator.create('%s'): %s" % [p_name, "; ".join(errors)])
		return null
	return actuator


static func _local(body, world_point: Vector3) -> Vector3:
	return body.orientation.inverse() * (world_point - body.position)


# --- Contract ---

func coordinate_type() -> int:
	return Coordinate.HINGE


func request_limit() -> float:
	return max_torque


## The capacity envelope of the last apply(). Since commands and activations lie in [0, 1] and the flexor's torque capacity is >= 0 >= the
## extensor's, the achieved torque a_f k_f + a_e k_e lies in [k_e, k_f], so its magnitude never exceeds max(k_f, -k_e), including during reversals.
func output_limit() -> float:
	return capacity_envelope if enabled else 0.0


## Finds the contiguous hinge range, inside the joint's limits less the margin and containing the angle nearest the build pose (0), where BOTH
## muscles keep min_moment_arm with the right sign and min_torque_capacity of isometric full-activation torque. Recomputed only when an input changes
## (it reads the attachment points, so it is independent of the current elbow angle). Returns range_valid.
func refresh_supported_range() -> bool:
	var low: float = joint.lower_limit
	var high: float = joint.upper_limit
	if joint.limit_enabled:
		var margin: float = minf(limit_margin, 0.25 * (high - low))
		low += margin
		high -= margin
	else:
		low = -PI
		high = PI
	var key := PackedFloat64Array([low, high, min_moment_arm, min_torque_capacity])
	for m in [flexor, extensor]:
		key.append_array(PackedFloat64Array([m.max_force, m.optimal_length, m.width, m.origin_local.x, m.origin_local.y, m.origin_local.z,
			m.insertion_local.x, m.insertion_local.y, m.insertion_local.z]))
	if key == _range_key:
		return range_valid
	var axis: Vector3 = joint.world_axis_a()
	var pivot: Vector3 = joint.world_anchor_a()
	var now: float = joint.angle()
	if not (is_finite(now) and axis.is_finite() and pivot.is_finite()):
		return range_valid
	_range_key = key
	var start: float = clampf(0.0, low, high)
	range_valid = _usable(start, now, axis, pivot)
	supported_lower = start
	supported_upper = start
	if not range_valid:
		return false
	for direction in [-1.0, 1.0]:
		var good: float = start
		var end: float = low if direction < 0.0 else high
		while good != end:
			var next: float = move_toward(good, end, 0.01)
			if _usable(next, now, axis, pivot):
				good = next
				continue
			var bad: float = next
			for i in 20:
				var mid: float = 0.5 * (good + bad)
				if _usable(mid, now, axis, pivot):
					good = mid
				else:
					bad = mid
			break
		if direction < 0.0:
			supported_lower = good
		else:
			supported_upper = good
	return true


func _usable(theta: float, now: float, axis: Vector3, pivot: Vector3) -> bool:
	for m in [flexor, extensor]:
		var value: Vector2 = m.isometric_at(theta - now, axis, pivot)
		if value.x * m.expected_sign < min_moment_arm or value.y * m.expected_sign < min_torque_capacity:
			return false
	return true


## Activation, commands, staged state and reported output back to rest. Lifetime counters (fault_count, geometry_fault_count), targets and
## configuration survive.
func reset_runtime_state() -> void:
	clear_output()
	_pending_step = -1
	world_step = -1
	outside_range = false


func output_kind() -> int:
	return OutputKind.ENDPOINT_FORCES


func output_magnitude() -> float:
	return absf(generalized_torque)


## A target inside the supported muscle range (which lies inside the hinge range less the margin). With no supported angle: the build-pose angle.
func limit_target_angle(angle: float) -> float:
	refresh_supported_range()
	return clampf(angle, supported_lower, supported_upper)


## Refreshes the actual / error fields only: it does not touch activations, forces or counters.
func measure() -> bool:
	var angle: float = joint.angle()
	var rate: float = joint.angle_rate()
	if not (is_finite(angle) and is_finite(rate)):
		return false
	actual_angle = angle
	actual_rate = rate
	error_angle = target_angle - angle
	error_magnitude = absf(error_angle)
	var rate_error: float = target_velocity - rate
	velocity_error_magnitude = absf(rate_error)
	error_vector = joint.world_axis_a() * error_angle
	velocity_error_vector = joint.world_axis_a() * rate_error
	return true


func validate() -> PackedStringArray:
	var errors: PackedStringArray = PackedStringArray()
	for pair in [["kp", kp], ["kd", kd], ["max_torque", max_torque], ["limit_margin", limit_margin]]:
		var message: String = RiderActuatorConfig.problem(pair[0], pair[1])
		if message != "":
			errors.append("actuator '%s': %s" % [joint_name, message])
	for pair in [["recruitment_lambda", recruitment_lambda], ["min_moment_arm", min_moment_arm], ["min_torque_capacity", min_torque_capacity]]:
		var message: String = RiderMuscleConfig.problem(pair[0], pair[1])
		if message != "":
			errors.append("actuator '%s': %s" % [joint_name, message])
	if joint == null or body_parent == null or body_child == null:
		errors.append("actuator '%s': joint and bodies are required" % joint_name)
	if flexor == null or extensor == null:
		errors.append("actuator '%s': flexor and extensor are required" % joint_name)
	else:
		errors.append_array(flexor.validate())
		errors.append_array(extensor.validate())
	return errors


## Allocation-free per-step check: the six tunables (cached against their values), the references, and both muscles.
func is_config_valid() -> bool:
	if joint == null or body_parent == null or body_child == null or flexor == null or extensor == null:
		return false
	if not (kp == _seen_kp and kd == _seen_kd and max_torque == _seen_max_torque and limit_margin == _seen_margin \
			and recruitment_lambda == _seen_lambda and min_moment_arm == _seen_min_arm and min_torque_capacity == _seen_min_torque):
		_seen_kp = kp
		_seen_kd = kd
		_seen_max_torque = max_torque
		_seen_margin = limit_margin
		_seen_lambda = recruitment_lambda
		_seen_min_arm = min_moment_arm
		_seen_min_torque = min_torque_capacity
		_config_ok = RiderActuatorConfig.value_ok("kp", kp) and RiderActuatorConfig.value_ok("kd", kd) and RiderActuatorConfig.value_ok("max_torque", max_torque) \
			and RiderActuatorConfig.value_ok("limit_margin", limit_margin) and RiderMuscleConfig.value_ok("recruitment_lambda", recruitment_lambda) \
			and RiderMuscleConfig.value_ok("min_moment_arm", min_moment_arm) and RiderMuscleConfig.value_ok("min_torque_capacity", min_torque_capacity)
	return _config_ok and flexor.is_config_valid() and extensor.is_config_valid()


func clear_output() -> void:
	super()
	_zero_output()
	_relax()


## Once per fixed step; see the header. Returns true when the torque pair was applied.
func apply(dt: float) -> bool:
	if not enabled:
		if _has_pending or flexor.activation != 0.0 or extensor.activation != 0.0:
			_relax()
		_zero_output()
		return false
	if not (dt > 0.0 and is_finite(dt)):
		return false
	if not is_config_valid():
		fault_count += 1
		_zero_output()
		_has_pending = false
		return false
	_sync_activation()
	if not measure():
		fault_count += 1
		_zero_output()
		return false
	_update_geometry()
	refresh_supported_range()
	outside_range = not range_valid or actual_angle < supported_lower - 1.0e-6 or actual_angle > supported_upper + 1.0e-6
	var request: float = kp * error_angle + kd * (target_velocity - actual_rate)
	if not is_finite(request):
		fault_count += 1
		_zero_output()
		return false
	request_clamped = absf(request) > max_torque
	desired_torque = clampf(request, -max_torque, max_torque)
	var kf: float = flexor.torque_capacity
	var ke: float = extensor.torque_capacity
	var commands: Vector2 = recruit(desired_torque, kf, ke, recruitment_lambda)
	flexor.stage_activation(commands.x, dt)
	extensor.stage_activation(commands.y, dt)
	flexor.update_tension()
	extensor.update_tension()
	generalized_torque = (flexor.moment_arm * flexor.tension if flexor.geometry_ok else 0.0) + (extensor.moment_arm * extensor.tension if extensor.geometry_ok else 0.0)
	# Applied as a pure couple about the hinge. Line-of-action forces put large opposing loads into the velocity integration before the joint solve.
	var couple: Vector3 = joint.world_axis_a() * generalized_torque
	body_child.apply_torque(couple)
	body_parent.apply_torque(-couple)
	commanded_torque = commands.x * kf + commands.y * ke
	capacity_envelope = maxf(maxf(0.0, kf), -ke)
	capacity_saturated = absf(commanded_torque - desired_torque) > 0.02 * absf(desired_torque) + 0.01
	saturated = request_clamped or capacity_saturated
	if world_step >= 0:
		_pending_step = world_step
		_has_pending = true
	else:
		flexor.commit()
		extensor.commit()
	return true


## Bounded two-muscle recruitment (see the header): the activation commands (x = flexor, y = extensor) in [0, 1]^2 minimising
## (a_f k_f + a_e k_e - tau)^2 + lambda (a_f^2 + a_e^2), with k_f the flexor's and k_e the extensor's signed torque capacity (N m). Allocation-free, deterministic.
static func recruit(tau: float, k_f: float, k_e: float, lambda_weight: float) -> Vector2:
	var best: Vector2 = Vector2.ZERO
	var best_value: float = _objective(0.0, 0.0, tau, k_f, k_e, lambda_weight)
	var den: float = k_f * k_f + k_e * k_e + lambda_weight
	var interior: Vector2 = Vector2(tau * k_f / den, tau * k_e / den)
	if interior.x >= 0.0 and interior.x <= 1.0 and interior.y >= 0.0 and interior.y <= 1.0:
		var v: float = _objective(interior.x, interior.y, tau, k_f, k_e, lambda_weight)
		if v < best_value:
			best_value = v
			best = interior
	for i in 2:
		var fixed: float = float(i)
		var a_e: float = clampf((tau - k_f * fixed) * k_e / (k_e * k_e + lambda_weight), 0.0, 1.0)
		var v1: float = _objective(fixed, a_e, tau, k_f, k_e, lambda_weight)
		if v1 < best_value:
			best_value = v1
			best = Vector2(fixed, a_e)
		var a_f: float = clampf((tau - k_e * fixed) * k_f / (k_f * k_f + lambda_weight), 0.0, 1.0)
		var v2: float = _objective(a_f, fixed, tau, k_f, k_e, lambda_weight)
		if v2 < best_value:
			best_value = v2
			best = Vector2(a_f, fixed)
	return best


static func _objective(a_f: float, a_e: float, tau: float, k_f: float, k_e: float, lambda_weight: float) -> float:
	var d: float = a_f * k_f + a_e * k_e - tau
	return d * d + lambda_weight * (a_f * a_f + a_e * a_e)


# --- Internals ---

func _update_geometry() -> void:
	var pivot: Vector3 = joint.world_anchor_a()
	var axis: Vector3 = joint.world_axis_a()
	flexor.update_geometry(axis, pivot, min_moment_arm)
	extensor.update_geometry(axis, pivot, min_moment_arm)


## Commits the staged activations when the world step advanced since they were computed, discards them otherwise (see "Activation commit").
func _sync_activation() -> void:
	if not _has_pending:
		return
	if world_step > _pending_step:
		flexor.commit()
		extensor.commit()
	_has_pending = false


func _relax() -> void:
	flexor.relax()
	extensor.relax()
	_has_pending = false


func _zero_output() -> void:
	desired_torque = 0.0
	generalized_torque = 0.0
	commanded_torque = 0.0
	request_clamped = false
	saturated = false
	capacity_saturated = false
	capacity_envelope = 0.0
	for m in [flexor, extensor]:
		if m != null:
			m.tension = 0.0
			m.capacity = 0.0
			m.torque_capacity = 0.0
			m.geometry_ok = false


## One dictionary per call (diagnostic queries only, never in the fixed step). Reports the muscle forces and the generalized torque they produce, and the
## requested torque separately: nothing here is an applied joint torque.
func diagnostic() -> Dictionary:
	return {"joint": joint_name, "kind": "hinge", "output_kind": "endpoint_forces", "enabled": enabled, "target": target_angle, "actual": actual_angle,
		"error": error_magnitude, "velocity_error": velocity_error_magnitude, "applied_joint_torque": 0.0, "desired_torque": desired_torque,
		"generalized_torque": generalized_torque, "commanded_torque": commanded_torque, "max_torque": output_limit(),
		"request_limit": request_limit(), "output_limit": output_limit(), "capacity_saturated": capacity_saturated, "outside_range": outside_range,
		"supported_lower": supported_lower, "supported_upper": supported_upper, "request_clamped": request_clamped,
		"saturated": saturated, "target_limited": target_limited, "faults": fault_count, "config_valid": is_config_valid(),
		"flexor": flexor.diagnostic(), "extensor": extensor.diagnostic()}
