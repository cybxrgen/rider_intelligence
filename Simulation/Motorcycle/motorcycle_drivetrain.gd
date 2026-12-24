extends RefCounted
## Simplified powertrain of the motorcycle: Engine -> Clutch -> Gearbox -> Rear wheel (M2.6). Owns the ONE scalar state that is not a rigid body
## (the crank speed) and the explicit parts of the model; the clutch itself is solved implicitly by DrivetrainClutchConstraint, because an
## explicit clutch torque diverges when the engine inertia reflected through the gear ratio is larger than the wheel's (first gear: ~100x).
##
## ---- Sign conventions (see PHYSICS_CONVENTIONS.md, "Powertrain") ----
## f = -(rear wheel +X) is the FORWARD rotation axis: a rate about f is positive when the wheel rolls forward. Everything below is a rate or a
## torque about f. The crank is assumed parallel to the rear axle (a transverse four-cylinder: crank axis = chassis X) and is a scalar rotor:
##   crank_rate    absolute forward rate of the crank about f (rad/s)  <- the state
##   engine_speed  crank speed RELATIVE to the chassis = crank_rate - w_chassis . f  (what the engine, its torque curve and the rev counter see)
## Torques are internal pairs (nothing is created from nothing): combustion and friction act between the crank and the chassis (reaction on the
## chassis), the clutch between the crank and the gearbox (the output torque G T on the wheel, the reaction on the chassis). Total angular
## momentum about f, including the crank's I_e crank_rate, is conserved by every torque of this class and of the clutch constraint.
## The crank's gyroscopic effect (its angular momentum I_e w_e turning with the chassis) is NOT modelled.
##
## ---- Engine ----
## Net crank torque (N m, forward positive)   T = L(rpm) max(throttle (T_wot + F), T_idle') - F   with F = a + b w the friction magnitude, L the
## rev-limiter factor and T_idle' = T_idle + F while the idle controller (T_idle = clamp(gain (w_idle - w), 0, max)) is active, else 0. At
## throttle 1 this is the WOT brake torque curve, at throttle 0 the closed-throttle engine braking -F, in between throttle T_wot - (1 - throttle) F.
## The torque is applied explicitly from the start-of-step crank speed (its slope in w is tiny against the engine inertia: stable).
## A stalled engine (engine_speed below stall_rpm) produces no combustion torque, only friction; it restarts when the clutch lever is pulled in
## (>= 0.9) or the gearbox is in neutral.
##
## ---- Clutch and gearbox ----
## The clutch transmits at most clutch_max_torque x engagement(lever) (overrun: x clutch_overrun_fraction) and locks when the slip
## e - G r (engine speed minus G times the wheel's forward rate relative to the chassis) can be removed within that limit. G = primary x gear x final;
## in neutral or during a shift (shift_time) nothing is connected. See DrivetrainClutchConstraint for the implicit solve.
## Transmission losses: a drag torque on the wheel of (1 - efficiency) x |wheel torque transmitted in the previous step|, opposing the wheel's forward
## rotation (reaction on the chassis). It only dissipates (never drives).

const DrivetrainSpec = preload("res://Simulation/Motorcycle/motorcycle_drivetrain_spec.gd")
const RPM_TO_RAD: float = TAU / 60.0
## Speed (rad/s) over which signed frictions go from -1 to +1 (a smooth sign: no chatter at zero speed).
const SIGN_SMOOTHING: float = 0.5

var spec = null
var chassis = null
var rear_wheel = null

## STATE: absolute forward rate of the crank about the forward axis (rad/s).
var crank_rate: float = 0.0
## Engaged gear (0 = neutral) and the gear being selected (differs while a shift is in progress).
var gear: int = 0
var target_gear: int = 0
## Remaining shift time (s): while > 0 nothing is connected.
var shift_timer: float = 0.0
var stalled: bool = false

## Inputs of the current step (set by MotorcycleControls.apply_forces()).
var throttle: float = 0.0
var clutch: float = 0.0

## Diagnostics of the last evaluated step (read-only).
var last_engine_torque: float = 0.0   # net crank torque applied by the engine (N m)
var last_clutch_torque: float = 0.0   # torque transmitted by the clutch at the crank side (N m, + = engine drives the wheel)
var last_output_torque: float = 0.0   # torque the clutch delivers to the wheel (G x clutch torque)
var last_loss_torque: float = 0.0     # transmission drag applied to the wheel
var last_slip: float = 0.0            # engine speed - G x wheel forward rate (rad/s) after the solve

var _snap: Dictionary = {}


## Builds the drivetrain for a chassis and the rear wheel (bodies of one world). Returns null (with an error) for a null body or an invalid spec.
## The spec is copied; the engine starts at idle speed in the initial gear.
static func create(p_spec, p_chassis, p_rear_wheel):
	if p_spec == null or p_chassis == null or p_rear_wheel == null:
		push_error("MotorcycleDrivetrain.create: spec, chassis and rear wheel must not be null.")
		return null
	var errors: PackedStringArray = p_spec.validate()
	if not errors.is_empty():
		push_error("MotorcycleDrivetrain.create: %s" % "; ".join(errors))
		return null
	var d = (load("res://Simulation/Motorcycle/motorcycle_drivetrain.gd")).new()
	d.spec = p_spec.duplicate_spec()
	d.chassis = p_chassis
	d.rear_wheel = p_rear_wheel
	d.gear = d.spec.initial_gear
	d.target_gear = d.spec.initial_gear
	d.crank_rate = d.spec.idle_rpm * RPM_TO_RAD + p_chassis.angular_velocity.dot(d.forward_axis())
	d.snapshot()
	return d


func validate() -> PackedStringArray:
	var errors: PackedStringArray = PackedStringArray()
	if spec == null or chassis == null or rear_wheel == null:
		errors.append("drivetrain: spec, chassis and rear wheel must not be null")
		return errors
	errors.append_array(spec.validate())
	if not is_finite(crank_rate):
		errors.append("drivetrain: crank_rate is not finite (%s)" % crank_rate)
	if not (is_finite(throttle) and throttle >= 0.0 and throttle <= 1.0 and is_finite(clutch) and clutch >= 0.0 and clutch <= 1.0):
		errors.append("drivetrain: throttle and clutch must be finite and in [0, 1] (got %s, %s)" % [throttle, clutch])
	if gear < 0 or gear > spec.gear_count() or target_gear < 0 or target_gear > spec.gear_count():
		errors.append("drivetrain: gear out of range (%d, target %d)" % [gear, target_gear])
	return errors


# ---------------------------------------------------------------- queries

## Forward rotation axis (unit): -(rear wheel +X).
func forward_axis() -> Vector3:
	return -(rear_wheel.orientation * Vector3.RIGHT)


## Crank speed relative to the chassis (rad/s).
func engine_speed() -> float:
	return crank_rate - chassis.angular_velocity.dot(forward_axis())


func engine_rpm() -> float:
	return engine_speed() / RPM_TO_RAD


## Forward rate of the rear wheel relative to the chassis (rad/s).
func wheel_rate() -> float:
	return (rear_wheel.angular_velocity - chassis.angular_velocity).dot(forward_axis())


## Overall ratio in force now: 0 in neutral and during a shift.
func effective_ratio() -> float:
	if shift_timer > 0.0:
		return 0.0
	return spec.total_ratio(gear)


## Clutch torque capacity (N m at the crank side) for the current lever position.
func clutch_capacity() -> float:
	return spec.clutch_max_torque * spec.engagement(clutch)


## Slip of the clutch: engine speed minus G x the wheel's forward rate (rad/s); 0 when locked. Meaningful only in gear.
func slip() -> float:
	return engine_speed() - effective_ratio() * wheel_rate()


## Brake power (kW) the engine delivers at its current speed and the last net torque.
func engine_power_kw() -> float:
	return last_engine_torque * engine_speed() / 1000.0


# ---------------------------------------------------------------- commands

## Immediate gear change without shift time (tests, initial state). False for a gear outside [0, gear_count].
func set_gear(p_gear: int) -> bool:
	if p_gear < 0 or p_gear > spec.gear_count():
		return false
	gear = p_gear
	target_gear = p_gear
	shift_timer = 0.0
	return true


## Starts a gear change: nothing is transmitted for shift_time, then `p_gear` is engaged. False for a gear outside [0, gear_count].
func request_gear(p_gear: int) -> bool:
	if p_gear < 0 or p_gear > spec.gear_count():
		return false
	if p_gear == target_gear and shift_timer == 0.0:
		return true
	target_gear = p_gear
	if spec.shift_time > 0.0:
		shift_timer = spec.shift_time
	else:
		gear = p_gear
		shift_timer = 0.0
	return true


func shift_up() -> bool:
	return request_gear(target_gear + 1)


func shift_down() -> bool:
	return request_gear(target_gear - 1)


# ---------------------------------------------------------------- step

## Net crank torque of the engine (N m, forward positive) at the crank speed `omega` (relative to the chassis, rad/s) and `p_throttle`.
## Pure function of its arguments (the stall state is an argument): see the header.
func engine_torque(omega: float, p_throttle: float, p_stalled: bool) -> float:
	var friction: float = spec.friction_magnitude(omega) * clampf(omega / SIGN_SMOOTHING, -1.0, 1.0)
	if p_stalled or omega <= 0.0:
		return -friction
	var rpm: float = omega / RPM_TO_RAD
	var f_mag: float = spec.friction_magnitude(omega)
	var indicated: float = p_throttle * (spec.wot_torque(rpm) + f_mag)
	var idle_torque: float = clampf(spec.idle_gain * (spec.idle_rpm * RPM_TO_RAD - omega), 0.0, spec.idle_max_torque)
	if idle_torque > 0.0:
		indicated = maxf(indicated, idle_torque + f_mag)
	return spec.rev_limit_factor(rpm) * indicated - friction


## Saves the state that a step changes, for the rollback of an aborted step (see DrivetrainClutchConstraint.reset_warm_start()).
func snapshot() -> void:
	_snap = {"crank_rate": crank_rate, "gear": gear, "target_gear": target_gear, "shift_timer": shift_timer, "stalled": stalled,
		"last_output_torque": last_output_torque}


func restore_snapshot() -> void:
	if _snap.is_empty():
		return
	crank_rate = _snap["crank_rate"]
	gear = _snap["gear"]
	target_gear = _snap["target_gear"]
	shift_timer = _snap["shift_timer"]
	stalled = _snap["stalled"]
	last_output_torque = _snap["last_output_torque"]


## The explicit part of one fixed step, called once per step from MotorcycleControls.apply_forces() BEFORE the velocity integration and the
## solve: stores the inputs, advances the shift timer, decides stall / restart, applies the engine torque to the crank (state) and its
## reaction to the chassis (torque accumulator) and the transmission drag pair on the wheel and the chassis.
func begin_step(dt: float, p_throttle: float, p_clutch: float) -> void:
	snapshot()
	throttle = p_throttle
	clutch = p_clutch
	if shift_timer > 0.0:
		shift_timer = maxf(0.0, shift_timer - dt)
		if shift_timer == 0.0:
			gear = target_gear
	var f: Vector3 = forward_axis()
	var w_chassis: float = chassis.angular_velocity.dot(f)
	var omega: float = crank_rate - w_chassis
	if stalled:
		if clutch >= 0.9 or gear == 0 or shift_timer > 0.0:
			stalled = false
	elif omega < spec.stall_rpm * RPM_TO_RAD:
		stalled = true
	last_engine_torque = engine_torque(omega, throttle, stalled)
	if dt > 0.0:
		crank_rate += dt * last_engine_torque / spec.engine_inertia
		chassis.apply_torque(f * (-last_engine_torque))
	# Transmission drag: dissipative, proportional to last step's wheel torque, opposing the wheel's forward rotation.
	last_loss_torque = 0.0
	if last_output_torque != 0.0 and spec.efficiency < 1.0:
		var rate: float = (rear_wheel.angular_velocity - chassis.angular_velocity).dot(f)
		last_loss_torque = (1.0 - spec.efficiency) * absf(last_output_torque) * clampf(rate / SIGN_SMOOTHING, -1.0, 1.0)
		rear_wheel.apply_torque(f * (-last_loss_torque))
		chassis.apply_torque(f * last_loss_torque)
