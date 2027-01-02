extends "res://Simulation/Core/sim_force_provider.gd"

const PidController = preload("res://Simulation/Core/pid_controller.gd")
const Drivetrain = preload("res://Simulation/Motorcycle/motorcycle_drivetrain.gd")
const ClutchConstraint = preload("res://Simulation/Motorcycle/drivetrain_clutch_constraint.gd")

## Basic direct controls of the motorcycle (M2.5.2): normalized throttle, brake and steering inputs turned into physics every FIXED
## step. A direct input-to-physics interface, NOT a brake system or rider; the throttle and clutch inputs feed the simplified powertrain below
## (the only controller here is the optional lean PID of the steering). It is a generic SimForceProvider: the world calls apply_forces() once per fixed step (never once per render frame), it only
## uses the bodies' torque API, it never writes poses or velocities, and the physics code never
## reads the keyboard (the scene translates keys into set_inputs()).
##
## Inputs (validated, never clamped): throttle in [0, 1], brake in [0, 1], clutch lever in [0, 1] (0 = released / engaged, 1 = pulled in), steering in [-1, 1] (+1 = steer LEFT: positive steering-hinge
## angle, see PHYSICS_CONVENTIONS.md). set_inputs() refuses an invalid set (finite and in range) and keeps the old values; validate()
## reports invalid values written directly, which makes SimWorld refuse to step.
##
## ---- Throttle, clutch, gears: the powertrain (M2.6) ----
## The throttle no longer applies an axle torque. It opens the engine (MotorcycleDrivetrain: crank state, torque curve, idle, rev limiter); the
## clutch lever and the selected gear decide what reaches the rear wheel (DrivetrainClutchConstraint, solved implicitly). No force is ever
## applied to the chassis or the wheel: the forward force exists only because the tyre model turns the wheel's slip into traction. Without a
## drivetrain specification (spec.drivetrain == null) the throttle has no effect. Details: MotorcycleDrivetrain and PHYSICS_CONVENTIONS.md.
##
## ---- Brake: friction on the axle hinge, independent front / rear ----
## Each brake is the velocity motor of that wheel's AXLE HINGE (wheel <-> fork slider / swingarm) with target relative spin 0 and a torque
## bound T = lever * max_brake_torque. The solver applies it implicitly as an equal-and-opposite pair on wheel and carrier (a caliper
## clamping a disc): no external force, no net external torque, it never injects energy, it stops the wheel exactly at 0 relative spin
## (no overshoot, no reversal) and holds it there (locked wheel) while the lever is applied. The wheel's angular momentum is NOT destroyed: it
## is handed to the carrier and the machine, which is why a brake applied in the AIR pitches the bike (rear brake: nose down, as on a real
## bike); a slower lever (ramp time) spreads that hand-over over time. The friction limit of the braked wheel on the ground is still the tyre model's.
##
## Inputs: `brake` (S / Down) applies BOTH brakes; `front_brake` and `rear_brake` apply one each; the lever target of a wheel is the max of its
## own input and `brake`. The applied lever moves toward that target at 1 / ramp_time per second (spec.front_brake_ramp_time /
## rear_brake_ramp_time; 0 = instant), in both directions.
##
## ---- Throttle and brake together ----
## Both act on the rear wheel; there is no priority and no interlock (the solver resolves the drive and the brake friction together).
##
## ---- Steering: lean PID acting through a steering torque (counter-steering) ----
## The steering input is a TARGET LEAN: target = steering * max_lean_angle (+1 = lean LEFT, same sign as steer left). The lean angle is
## measured from the chassis attitude, phi = atan2(up_c.x, up_c.y) with up_c the world up vector in the chassis frame (positive = leaning
## to the left, independent of heading and pitch), and its rate from the chassis angular velocity about the chassis' backward axis.
## A PID on e = target - phi (derivative taken on the analytic rate) gives u, and the steering torque is  T = -u  (N m about the steering
## axis a, positive = steer left): to lean LEFT the bars are first torqued to the RIGHT. That is counter-steering: the front contact patch
## moves out to the right, the tyre side force pushes the base of the machine right and the machine rolls left. As phi approaches the
## target e -> 0 and T -> 0, the front end is then free and caster / trail / gyroscopic dynamics turn it into the lean, as on a real bike.
## T is bounded by max_steering_torque (the PID output limit, with anti-windup). It is applied as an internal pair: +T a on the steering
## assembly, -T a on the chassis (a = steering hinge axis in the world), no net external torque, no force, no hinge motor, no pose
## or velocity write. The hinge's own angle limits still apply (the torque acts through the bodies; the hinge rows still hold).
## NEUTRAL INPUT: steering == 0 is a target lean of 0 (upright), NOT a release. The PID keeps running (no reset, so no jump of the integral or
## derivative when a key is released) and balances the machine only through the same steering torque a rider would apply: the bars are
## torqued toward the side of the fall (counter-steering), and the tyre side forces and caster / trail / gyroscopic dynamics do the rest.
## Nothing else is added (no roll torque, no force, no pose or velocity write). Limits that remain physical: the torque is bounded by
## max_steering_torque and the hinge limit, and counter-steering needs forward speed (tyre side force), so at standstill or very low speed
## the controller has little authority and the machine can still fall. The gains are not tuned.
## Removing the provider needs no cleanup (no motor state is left in the hinge); release_steering() clears the PID.
##
## ---- Airborne: manual handlebar rotation (mid-air whip) ----
## When BOTH wheels have been off the ground for AIR_DELAY seconds, the lean PID is suspended (and reset): in the air there is no tyre side force,
## so the only thing the lean loop could do is act on the chassis attitude through the steering-axis reaction, i.e. artificial in-air
## stabilization, and it would also fight the rider. Instead a second PID (handlebar_pid) drives the steering HINGE ANGLE to
## steering * steering_limit (+1 = full left lock). Its output is again only a torque on the steering hinge (+T on the steering assembly,
## -T on the chassis): no chassis-lean feedback, no roll torque, no motor, no pose or velocity write. On landing the lean PID takes over again.
##
## ---- Gain scheduling and PID protections ----
## When spec.gain_schedule is set, every fixed step the forward speed (|chassis COM velocity . chassis forward axis|) is mapped to kp / ki / kd
## (SteeringGainSchedule) and written into the PID BEFORE update(); without a schedule the static spec gains are used. The PID stores its
## integral already multiplied by ki, so changing ki every step does not make the torque jump. The derivative is always taken on the
## measurement (analytic -lean_rate passed as error_rate), so a setpoint change never causes a derivative kick; spec.d_filter_alpha low-passes
## that rate and spec.max_output_rate limits how fast the steering torque may change.

## Both wheels must be off the ground this long (s) before the airborne handlebar mode is entered (debounce against bounces / single-step hops).
const AIR_DELAY: float = 0.05

var throttle: float = 0.0
## What the player asks for before the input layer's throttle ramp, and that ramp's rates (1/s). Read by the rider's
## anticipation only; no physics uses them. NAN = not reported.
var throttle_request: float = NAN
var throttle_rate_up: float = NAN
var throttle_rate_down: float = NAN
var brake: float = 0.0
## Independent brake inputs in [0, 1] (S / `brake` applies both).
var front_brake: float = 0.0
var rear_brake: float = 0.0
var steering: float = 0.0
## Clutch lever: 0 = released (engaged), 1 = fully pulled in (disengaged).
var clutch: float = 0.0

var spec = null
var chassis = null
var steering_body = null
var fork_slider = null
var swingarm = null
var front_wheel = null
var rear_wheel = null
var steering_joint = null
var front_axle_joint = null
var rear_axle_joint = null
var steering_pid = null
## Airborne handlebar-angle PID (hinge angle -> hinge torque) and the wheel contacts used to detect flight (either may be null = never airborne).
var handlebar_pid = null
var front_contact = null
var rear_contact = null
## Powertrain (null without spec.drivetrain) and its clutch constraint, which the builder registers in the world.
var drivetrain = null
var clutch_constraint = null

## Torque / command applied in the last evaluated step (read-only diagnostics).
var last_front_brake_torque: float = 0.0
var last_rear_brake_torque: float = 0.0
var last_steering_torque: float = 0.0
## Applied (ramped) brake levers in [0, 1].
var front_lever: float = 0.0
var rear_lever: float = 0.0
var last_lean: float = 0.0
## false (default): the controls apply nothing to the steering; the rider steers.
## true: the legacy target-lean PID, a direct steering torque (kept for its tests, not used by the game).
var lean_pid_enabled: bool = false
var last_lean_target: float = 0.0
## True while the airborne handlebar mode is active (read-only diagnostics).
var airborne: bool = false
var _air_time: float = 0.0
## Forward speed (m/s) and the gains the PID used in the last step (telemetry of the gain schedule).
var last_speed: float = 0.0
var last_kp: float = 0.0
var last_ki: float = 0.0
var last_kd: float = 0.0
## Target lean after the slew-rate limit (the setpoint the PID actually tracks).
var _target_lean: float = 0.0


## Builds the controls for an assembly (a MotorcycleAssembly) and a control spec. Returns null (with an error) for invalid input.
static func create(assembly, p_spec):
	if assembly == null or p_spec == null:
		push_error("MotorcycleControls.create: assembly and spec must not be null.")
		return null
	var errors: PackedStringArray = p_spec.validate()
	if not errors.is_empty():
		push_error("MotorcycleControls.create: %s" % "; ".join(errors))
		return null
	var controls = (load("res://Simulation/Motorcycle/motorcycle_controls.gd")).new()
	controls.spec = p_spec.duplicate_spec()
	controls.chassis = assembly.chassis
	controls.steering_body = assembly.steering
	controls.fork_slider = assembly.fork_slider
	controls.swingarm = assembly.swingarm
	controls.front_wheel = assembly.front_wheel
	controls.rear_wheel = assembly.rear_wheel
	controls.steering_joint = assembly.steering_joint
	controls.front_axle_joint = assembly.front_axle_joint
	controls.rear_axle_joint = assembly.rear_axle_joint
	controls.steering_pid = PidController.new(p_spec.steering_kp, p_spec.steering_ki, p_spec.steering_kd, p_spec.max_steering_torque)
	controls.steering_pid.d_filter_alpha = p_spec.d_filter_alpha
	controls.steering_pid.max_output_rate = p_spec.max_output_rate
	controls.handlebar_pid = PidController.new(p_spec.airborne_steering_kp, 0.0, p_spec.airborne_steering_kd, p_spec.max_steering_torque)
	controls.front_contact = assembly.front_wheel_contact
	controls.rear_contact = assembly.rear_wheel_contact
	if p_spec.drivetrain != null:
		controls.drivetrain = Drivetrain.create(p_spec.drivetrain, assembly.chassis, assembly.rear_wheel)
		if controls.drivetrain == null:
			return null
		controls.clutch_constraint = ClutchConstraint.new(assembly.chassis, assembly.rear_wheel, controls.drivetrain)
	return controls


func involved_bodies() -> Array:
	return [chassis, steering_body, fork_slider, swingarm, front_wheel, rear_wheel]


## Validated assignment of all three inputs; false (nothing changed) when any value is not finite or out of range.
func set_inputs(p_throttle: float, p_brake: float, p_steering: float, p_clutch: float = 0.0, p_front_brake: float = 0.0, p_rear_brake: float = 0.0) -> bool:
	if not input_errors(p_throttle, p_brake, p_steering, p_clutch, p_front_brake, p_rear_brake).is_empty():
		return false
	throttle = p_throttle
	brake = p_brake
	front_brake = p_front_brake
	rear_brake = p_rear_brake
	steering = p_steering
	clutch = p_clutch
	return true


## Reports the throttle target of the input layer (which owns the ramp). False (nothing changed) when invalid.
func set_throttle_request(target: float, rate_up: float, rate_down: float) -> bool:
	if not (is_finite(target) and target >= 0.0 and target <= 1.0 and rate_up > 0.0 and rate_down > 0.0):
		return false
	throttle_request = target
	throttle_rate_up = rate_up
	throttle_rate_down = rate_down
	return true


## Gear commands (no-ops returning false without a drivetrain or outside the gear range). shift_up / shift_down take shift_time; set_gear is immediate.
func shift_up() -> bool:
	return drivetrain != null and drivetrain.shift_up()


func shift_down() -> bool:
	return drivetrain != null and drivetrain.shift_down()


func set_gear(p_gear: int) -> bool:
	return drivetrain != null and drivetrain.set_gear(p_gear)


static func input_errors(p_throttle: float, p_brake: float, p_steering: float, p_clutch: float = 0.0, p_front_brake: float = 0.0, p_rear_brake: float = 0.0) -> PackedStringArray:
	var errors: PackedStringArray = PackedStringArray()
	if not (is_finite(p_throttle) and p_throttle >= 0.0 and p_throttle <= 1.0):
		errors.append("throttle must be finite and in [0, 1] (got %s)" % p_throttle)
	if not (is_finite(p_brake) and p_brake >= 0.0 and p_brake <= 1.0):
		errors.append("brake must be finite and in [0, 1] (got %s)" % p_brake)
	for pair in [["front_brake", p_front_brake], ["rear_brake", p_rear_brake]]:
		if not (is_finite(pair[1]) and pair[1] >= 0.0 and pair[1] <= 1.0):
			errors.append("%s must be finite and in [0, 1] (got %s)" % [pair[0], pair[1]])
	if not (is_finite(p_steering) and p_steering >= -1.0 and p_steering <= 1.0):
		errors.append("steering must be finite and in [-1, 1] (got %s)" % p_steering)
	if not (is_finite(p_clutch) and p_clutch >= 0.0 and p_clutch <= 1.0):
		errors.append("clutch must be finite and in [0, 1] (got %s)" % p_clutch)
	return errors


func validate() -> PackedStringArray:
	var errors: PackedStringArray = input_errors(throttle, brake, steering, clutch, front_brake, rear_brake)
	if spec == null:
		errors.append("controls: spec is null")
	else:
		errors.append_array(spec.validate())
	if steering_pid != null:
		errors.append_array(steering_pid.validate())
	if handlebar_pid != null:
		errors.append_array(handlebar_pid.validate())
	return errors


## Zero inputs (the neutral command).
func release_inputs() -> void:
	throttle = 0.0
	throttle_request = NAN
	brake = 0.0
	front_brake = 0.0
	rear_brake = 0.0
	steering = 0.0
	clutch = 0.0


## Lets go of both brakes (levers to 0, axle motors off). Used when the controls are removed or the machine is reset.
func release_brakes() -> void:
	front_lever = 0.0
	rear_lever = 0.0
	last_front_brake_torque = 0.0
	last_rear_brake_torque = 0.0
	for joint in [front_axle_joint, rear_axle_joint]:
		if joint != null:
			joint.motor_enabled = false
			joint.motor_max_torque = 0.0
			joint.motor_target_speed = 0.0


## Clears the steering PID state (integral, derivative memory); used when the controls are removed or the machine is reset.
func release_steering() -> void:
	last_steering_torque = 0.0
	_target_lean = 0.0
	airborne = false
	_air_time = 0.0
	if steering_pid != null:
		steering_pid.reset()
	if handlebar_pid != null:
		handlebar_pid.reset()


func apply_forces(dt: float, _config) -> void:
	last_front_brake_torque = 0.0
	last_rear_brake_torque = 0.0
	# Powertrain: engine torque on the crank (reaction on the chassis); the clutch constraint does the rest in the solve.
	if drivetrain != null:
		drivetrain.begin_step(dt, throttle, clutch)
	# Brakes (both wheels).
	front_lever = _ramp_lever(front_lever, maxf(brake, front_brake), spec.front_brake_ramp_time, dt)
	rear_lever = _ramp_lever(rear_lever, maxf(brake, rear_brake), spec.rear_brake_ramp_time, dt)
	last_front_brake_torque = _apply_brake(front_axle_joint, front_lever * spec.max_front_brake_torque, dt)
	last_rear_brake_torque = _apply_brake(rear_axle_joint, rear_lever * spec.max_rear_brake_torque, dt)
	_apply_steering(dt)


## True when a wheel contact reports the tyre geometrically touching (contacts without is_touching() count as touching).
func _wheel_touching(contact) -> bool:
	return contact != null and (not contact.has_method("is_touching") or contact.is_touching())


## Both wheels off the ground for AIR_DELAY seconds; a touch ends the airborne state immediately.
func _update_airborne(dt: float) -> void:
	if front_contact == null and rear_contact == null:
		airborne = false
		return
	if _wheel_touching(front_contact) or _wheel_touching(rear_contact):
		_air_time = 0.0
	else:
		_air_time += dt
	airborne = _air_time >= AIR_DELAY


## Steering torque on the steering hinge only. Grounded: lean PID (counter-steering). Airborne: handlebar-angle PID (manual whip).
func _apply_steering(dt: float) -> void:
	last_steering_torque = 0.0
	if dt <= 0.0:
		return
	if not lean_pid_enabled:
		# The controls do not steer: `steering` is only the command the rider reads (RiderSteeringPose). Telemetry and flight detection only.
		_update_airborne(dt)
		var up_now: Vector3 = chassis.orientation.inverse() * Vector3.UP
		last_lean = atan2(up_now.x, up_now.y)
		last_lean_target = last_lean
		return
	var was_airborne: bool = airborne
	_update_airborne(dt)
	if airborne != was_airborne:
		# Hand-over: the controller that stops acting forgets its state (no integral / derivative jump when it resumes).
		steering_pid.reset()
		handlebar_pid.reset()
		_target_lean = last_lean if not airborne else 0.0
	if airborne:
		_apply_handlebar(dt)
	else:
		_apply_lean_pid(dt)


func _apply_handlebar(dt: float) -> void:
	var up_c: Vector3 = chassis.orientation.inverse() * Vector3.UP
	last_lean = atan2(up_c.x, up_c.y)  # telemetry only: nothing in the airborne path reads the chassis attitude
	last_lean_target = last_lean
	handlebar_pid.kp = spec.airborne_steering_kp
	handlebar_pid.kd = spec.airborne_steering_kd
	handlebar_pid.output_limit = spec.max_steering_torque
	var target_angle: float = steering * spec.steering_limit
	# Derivative on measurement: d(error)/dt = -hinge angle rate (constant target).
	last_steering_torque = handlebar_pid.update(target_angle - steering_joint.angle(), dt, -steering_joint.angle_rate())
	var axis: Vector3 = steering_joint.world_axis_a()
	steering_body.apply_torque(axis * last_steering_torque)
	chassis.apply_torque(-axis * last_steering_torque)


## Lean PID -> steering torque (see header). Zero input = target lean 0 (keep the machine upright), not a release.
func _apply_lean_pid(dt: float) -> void:
	var up_c: Vector3 = chassis.orientation.inverse() * Vector3.UP
	last_lean = atan2(up_c.x, up_c.y)
	var lean_rate: float = chassis.angular_velocity.dot(chassis.orientation * Vector3.BACK)
	var goal: float = steering * spec.max_lean_angle
	if spec.lean_rate_limit > 0.0:
		_target_lean = move_toward(_target_lean, goal, spec.lean_rate_limit * dt)
	else:
		_target_lean = goal
	last_lean_target = _target_lean
	# Gain scheduling: forward speed -> kp / ki / kd, before update().
	last_speed = absf(chassis.linear_velocity.dot(chassis.orientation * Vector3.FORWARD))
	var gains: Vector3 = spec.gain_schedule.gains_at(last_speed) if spec.gain_schedule != null else Vector3(spec.steering_kp, spec.steering_ki, spec.steering_kd)
	steering_pid.kp = gains.x
	steering_pid.ki = gains.y
	steering_pid.kd = gains.z
	last_kp = gains.x
	last_ki = gains.y
	last_kd = gains.z
	# Derivative on measurement: error = target - lean, so d(error)/dt = -lean_rate (no kick when the target moves).
	var u: float = steering_pid.update(last_lean_target - last_lean, dt, -lean_rate)
	last_steering_torque = -u
	var axis: Vector3 = steering_joint.world_axis_a()
	steering_body.apply_torque(axis * last_steering_torque)
	chassis.apply_torque(-axis * last_steering_torque)


## Live retuning of the lean PID (debug panel). Validated like the spec; returns false (nothing changed) when invalid. Schedule and limits
## only: no state is touched, so the machine keeps its pose and velocity. The integral is clamped to a reduced torque limit on the next step.
## p_schedule is copied (the caller keeps its own object); the PID gains themselves are rewritten by the schedule at the next step.
func apply_tuning(p_max_lean: float, p_lean_rate: float, p_schedule, p_d_filter_alpha: float, p_max_output_rate: float, p_max_torque: float,
		p_front_brake_torque: float = -1.0, p_rear_brake_torque: float = -1.0, p_front_ramp: float = -1.0, p_rear_ramp: float = -1.0) -> bool:
	var trial = spec.duplicate_spec()
	trial.max_lean_angle = p_max_lean
	trial.lean_rate_limit = p_lean_rate
	trial.gain_schedule = p_schedule.duplicate_schedule() if p_schedule != null else null
	trial.d_filter_alpha = p_d_filter_alpha
	trial.max_output_rate = p_max_output_rate
	trial.max_steering_torque = p_max_torque
	# Brake options (negative = keep the current value).
	if p_front_brake_torque >= 0.0:
		trial.max_front_brake_torque = p_front_brake_torque
	if p_rear_brake_torque >= 0.0:
		trial.max_rear_brake_torque = p_rear_brake_torque
	if p_front_ramp >= 0.0:
		trial.front_brake_ramp_time = p_front_ramp
	if p_rear_ramp >= 0.0:
		trial.rear_brake_ramp_time = p_rear_ramp
	if not trial.validate().is_empty():
		return false
	spec = trial
	steering_pid.d_filter_alpha = p_d_filter_alpha
	steering_pid.max_output_rate = p_max_output_rate
	steering_pid.output_limit = p_max_torque
	if handlebar_pid != null:
		handlebar_pid.output_limit = p_max_torque
	steering_pid.integral = clampf(steering_pid.integral, -p_max_torque, p_max_torque)
	return true


## Moves an applied brake lever toward its target at 1 / ramp_time per second (0 = instant).
func _ramp_lever(lever: float, target: float, ramp_time: float, dt: float) -> float:
	if ramp_time <= 0.0:
		return target
	return move_toward(lever, target, dt / ramp_time)


## Sets the axle hinge's motor as a friction brake (target relative spin 0, torque bound `torque`); returns the torque it applied in the last
## solved step (telemetry, from the motor impulse). No torque is applied here: the solver does it, as an internal pair.
func _apply_brake(axle_joint, torque: float, dt: float) -> float:
	if axle_joint == null:
		return 0.0
	if torque <= 0.0:
		axle_joint.motor_enabled = false
		axle_joint.motor_max_torque = 0.0
		return 0.0
	axle_joint.motor_target_speed = 0.0
	axle_joint.motor_max_torque = torque
	axle_joint.motor_enabled = true
	return absf(axle_joint.motor_impulse()) / dt if dt > 0.0 else 0.0
