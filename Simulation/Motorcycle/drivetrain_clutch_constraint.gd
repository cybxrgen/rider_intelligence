extends "res://Simulation/Solver/sim_constraint.gd"
## The clutch + gearbox of MotorcycleDrivetrain as ONE implicit velocity constraint (M2.6): body A = the chassis, body B = the rear wheel, plus
## the drivetrain's scalar crank rate. Solved by the unchanged ConstraintSolver through the generic hooks (prepare / solve_iteration / finish /
## reset_warm_start); there is no row, no Core or Solver change.
##
## Unknown: the clutch impulse p (N m s at the crank side, p > 0 = the engine drives the wheel). With G = primary x gear x final and the forward
## axis f of the drivetrain the impulse acts as
##   crank (scalar):   crank_rate  -= p / I_e
##   wheel:            + G p f  (angular impulse)
##   chassis:          + (1 - G) p f  (the crank bearing's reaction +p f and the gearbox output's reaction -G p f)
## so the total angular momentum about f (I_e crank_rate + the bodies') is unchanged. The slip it drives to zero is
##   s = e - G r = crank_rate - G w_wheel.f + (G - 1) w_chassis.f      (e = crank speed relative to the chassis, r = wheel rate relative to it)
## and a unit impulse changes it by -K with   K = 1/I_e + G^2 k_w + (G - 1)^2 k_c,   k_w = f.I_w^-1 f,  k_c = f.I_c^-1 f.
## Each iteration: p <- clamp(p + s/K, -overrun x cap dt, +cap dt) (Coulomb clutch: static = dynamic capacity). Inside the capacity the slip is
## driven to zero (locked: the engine inertia is part of the load seen by the wheel); at the capacity the clutch slips with torque = capacity.
## cap = clutch_max_torque x engagement(lever). Neutral, a shift in progress or a fully pulled lever make the constraint inactive (p = 0).
## Warm start: the accumulated impulse of the previous step, clamped to the new limits. The split pass has nothing to do (no position error).
## After an aborted step reset_warm_start() clears the impulse AND restores the drivetrain state saved at the start of that step.

var drivetrain = null
## Accumulated clutch impulse of the current step (N m s, crank side).
var accumulated_impulse: float = 0.0

var _axis: Vector3 = Vector3.LEFT
var _ratio: float = 0.0
var _k: float = 0.0
var _lo: float = 0.0
var _hi: float = 0.0
var _dt: float = 0.0
var _active: bool = false


func _init(p_chassis, p_rear_wheel, p_drivetrain) -> void:
	super(p_chassis, p_rear_wheel)
	drivetrain = p_drivetrain


func validate() -> PackedStringArray:
	if drivetrain == null:
		return PackedStringArray(["clutch: drivetrain is null"])
	return drivetrain.validate()


func is_active() -> bool:
	return _active


func prepare(dt: float, config) -> void:
	var d = drivetrain
	_dt = dt
	_axis = d.forward_axis()
	_ratio = d.effective_ratio()
	var capacity: float = d.clutch_capacity()
	_active = _ratio > 0.0 and capacity > 0.0 and dt > 0.0
	if not _active:
		accumulated_impulse = 0.0
		_k = 0.0
		return
	var k_wheel: float = _axis.dot(body_b.inverse_inertia_world * _axis)
	var k_chassis: float = _axis.dot(body_a.inverse_inertia_world * _axis)
	_k = 1.0 / d.spec.engine_inertia + _ratio * _ratio * k_wheel + (_ratio - 1.0) * (_ratio - 1.0) * k_chassis
	_hi = capacity * dt
	_lo = -capacity * d.spec.clutch_overrun_fraction * dt
	var warm: float = 0.0
	if config.warm_starting:
		warm = clampf(accumulated_impulse * config.warm_start_factor, _lo, _hi)
	accumulated_impulse = warm
	if warm != 0.0:
		_apply(warm)


func solve_iteration() -> void:
	if not _active or not (_k > 0.0):
		return
	var slip: float = drivetrain.crank_rate - _ratio * body_b.angular_velocity.dot(_axis) + (_ratio - 1.0) * body_a.angular_velocity.dot(_axis)
	var target: float = clampf(accumulated_impulse + slip / _k, _lo, _hi)
	var delta: float = target - accumulated_impulse
	if delta != 0.0:
		_apply(delta)
		accumulated_impulse = target


func finish() -> void:
	var d = drivetrain
	if _active and _dt > 0.0:
		d.last_clutch_torque = accumulated_impulse / _dt
		d.last_output_torque = _ratio * d.last_clutch_torque
	else:
		d.last_clutch_torque = 0.0
		d.last_output_torque = 0.0
	d.last_slip = d.slip()


func reset_warm_start() -> void:
	super()
	accumulated_impulse = 0.0
	if drivetrain != null:
		drivetrain.restore_snapshot()


func _apply(delta: float) -> void:
	drivetrain.crank_rate -= delta / drivetrain.spec.engine_inertia
	body_b.apply_angular_impulse(_axis * (_ratio * delta))
	body_a.apply_angular_impulse(_axis * ((1.0 - _ratio) * delta))
