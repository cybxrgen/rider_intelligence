extends RefCounted
## One simplified contractile unit of the experimental elbow muscle pair (M3 Stage 3A prototype): a straight line of action between a fixed point on an
## origin body and a fixed point on an insertion body, a Hill-style tension model and first-order activation dynamics. Illustrative parameters
## (RiderMuscleConfig), not anatomy: no tendon compliance, no wrapping, not biarticular.
##
## ---- Geometry (world space, every step) ----
##   O = origin_body.position + origin_body.orientation * origin_local          I likewise for the insertion
##   L = |I - O|,   u = (I - O) / L                                              (muscle-tendon path length, unit direction origin -> insertion)
##   L_dot = (v_I - v_O) . u,   v_X = body.velocity_at_point(X)                  (negative = shortening / concentric, positive = lengthening)
##   moment arm  r = -dL/d(angle) = -u . (a x (I - J))                           a = world hinge axis (positive angle = flexion), J = hinge pivot
##   Derivation: with the origin fixed on the parent the insertion turns about a through J, dI/d(angle) = a x (I - J), hence dL/d(angle) = u . (a x (I - J)).
##   A tension F therefore gives the generalized torque r F about the hinge coordinate (virtual work): r > 0 flexes, r < 0 extends.
## ---- Tension ----
##   F = F_max * activation * f_L(L / L_opt) * f_V(L_dot / (L_opt * v_max))   >= 0
##   f_L(l) = exp(-((l - 1) / w)^2)                         Gaussian: 1 at l = 1, smooth, in (0, 1]
##   f_V(x) = 0                                x <= -1      shortening at v_max or faster: no force
##            (1 + x) / (1 - x / K)             -1 < x < 0   Hill hyperbola, K = 0.25 (K = HILL_CURVATURE); 1 at x = 0, 0 at x = -1
##            1 + (f_ecc - 1) x / (x + C)       x >= 0       lengthening: rises to the finite bound f_ecc (C = ECCENTRIC_RATE = 0.3), never above it
##   Both multipliers are finite and bounded (f_L in (0, 1], f_V in [0, f_ecc]); the tension is never negative: the muscle only pulls the two points
##   together, it cannot push them apart.
## ---- Activation ----
##   a_next = u + (a - u) exp(-dt / tau)   with u the command in [0, 1] and tau = tau_activation if u > a else tau_deactivation
##   The exact solution of a' = (u - a) / tau for a command held over the step: a convex combination of a and u, so it stays in [0, 1], approaches u
##   monotonically, never jumps to it for finite tau and is stable for any dt. Activation is STAGED (pending) and committed by the actuator only after
##   the world step completed (see RiderMuscleActuator, "Activation commit").
## ---- Safety ----
##   A degenerate geometry (path shorter than MIN_LENGTH, a moment arm of the wrong sign or smaller than min_moment_arm) switches the muscle OFF for that step:
##   zero capacity, zero tension, geometry_fault_count + 1, geometry_ok false. It can never produce the opposite joint torque.

const RiderMuscleConfig = preload("res://Simulation/Rider/rider_muscle_config.gd")

const HILL_CURVATURE: float = 0.25
const ECCENTRIC_RATE: float = 0.3
## Shortest path (m) for which the direction is meaningful.
const MIN_LENGTH: float = 1.0e-4

var muscle_name: String = ""
## +1 for a muscle that must flex (positive moment arm), -1 for one that must extend (negative moment arm).
var expected_sign: float = 1.0
var origin_body = null
var insertion_body = null
var origin_local: Vector3 = Vector3.ZERO
var insertion_local: Vector3 = Vector3.ZERO

# --- Parameters (public: validated live, see is_config_valid) ---
var max_force: float = 0.0
var optimal_length: float = 0.0
var width: float = 0.0
var max_shortening_speed: float = 0.0
var eccentric_factor: float = 1.0
var tau_activation: float = 0.0
var tau_deactivation: float = 0.0

# --- Activation state ---
## Committed activation in [0, 1].
var activation: float = 0.0
## Activation command in [0, 1] of the last step.
var command: float = 0.0
## Staged activation of the step in progress (committed by commit()).
var pending_activation: float = 0.0

# --- Geometry and force outputs of the last apply() (plain fields, no allocation) ---
var origin_world: Vector3 = Vector3.ZERO
var insertion_world: Vector3 = Vector3.ZERO
var direction: Vector3 = Vector3.ZERO
var length: float = 0.0
var norm_length: float = 0.0
## L_dot in m/s: negative while shortening, positive while lengthening.
var contraction_velocity: float = 0.0
var force_length: float = 0.0
var force_velocity: float = 0.0
## Force available at full activation, N (zero when the geometry is switched off).
var capacity: float = 0.0
var moment_arm: float = 0.0
## moment_arm * capacity, N m: the generalized torque at full activation (zero when switched off).
var torque_capacity: float = 0.0
## Tension applied this step, N (>= 0).
var tension: float = 0.0
var geometry_ok: bool = false
## Why the muscle is off (NONE while geometry_ok).
enum Unavailable { NONE, DEGENERATE_PATH, NON_FINITE, MOMENT_ARM }
var unavailable_reason: int = Unavailable.NONE
var geometry_fault_count: int = 0

var _seen_force: float = NAN
var _seen_length: float = NAN
var _seen_width: float = NAN
var _seen_speed: float = NAN
var _seen_ecc: float = NAN
var _seen_tau_a: float = NAN
var _seen_tau_d: float = NAN
var _config_ok: bool = false


# --- Pure curves (static, finite for any finite input) ---

static func force_length_curve(l_norm: float, p_width: float) -> float:
	var z: float = (l_norm - 1.0) / p_width
	return exp(-z * z)


## x = L_dot / (L_opt * v_max): negative = shortening.
static func force_velocity_curve(x: float, p_eccentric: float) -> float:
	if x <= -1.0:
		return 0.0
	if x < 0.0:
		return (1.0 + x) / (1.0 - x / HILL_CURVATURE)
	return 1.0 + (p_eccentric - 1.0) * x / (x + ECCENTRIC_RATE)


## The exact activation update for a command held over dt (static so that it is testable on its own).
static func next_activation(a: float, u: float, dt: float, p_tau_up: float, p_tau_down: float) -> float:
	var target: float = clampf(u, 0.0, 1.0)
	var tau: float = p_tau_up if target > a else p_tau_down
	return clampf(target + (a - target) * exp(-dt / tau), 0.0, 1.0)


# --- Construction ---

## `values`: one muscle dictionary of RiderMuscleConfig. Attachments are LOCAL points. No validation here (the actuator validates before use).
static func make(p_name: String, p_sign: float, p_origin_body, p_origin_local: Vector3, p_insertion_body, p_insertion_local: Vector3, values: Dictionary):
	var m = (load("res://Simulation/Rider/rider_muscle.gd")).new()
	m.muscle_name = p_name
	m.expected_sign = p_sign
	m.origin_body = p_origin_body
	m.insertion_body = p_insertion_body
	m.origin_local = p_origin_local
	m.insertion_local = p_insertion_local
	m.max_force = float(values.get("max_force", 0.0))
	m.optimal_length = float(values.get("optimal_length", 0.0))
	m.width = float(values.get("width", 0.0))
	m.max_shortening_speed = float(values.get("max_shortening_speed", 0.0))
	m.eccentric_factor = float(values.get("eccentric_factor", 1.0))
	m.tau_activation = float(values.get("tau_activation", 0.0))
	m.tau_deactivation = float(values.get("tau_deactivation", 0.0))
	return m


# --- Validation (the rule set lives in RiderMuscleConfig) ---

func validate() -> PackedStringArray:
	var errors: PackedStringArray = PackedStringArray()
	for pair in [["max_force", max_force], ["optimal_length", optimal_length], ["width", width], ["max_shortening_speed", max_shortening_speed],
			["eccentric_factor", eccentric_factor], ["tau_activation", tau_activation], ["tau_deactivation", tau_deactivation]]:
		var message: String = RiderMuscleConfig.problem(pair[0], pair[1])
		if message != "":
			errors.append("muscle '%s': %s" % [muscle_name, message])
	if origin_body == null or insertion_body == null:
		errors.append("muscle '%s': origin and insertion bodies are required" % muscle_name)
	if not (origin_local.is_finite() and insertion_local.is_finite()):
		errors.append("muscle '%s': attachment points must be finite" % muscle_name)
	return errors


## Allocation-free: the seven tunables obey RiderMuscleConfig.value_ok (cached against their values; a NaN is re-checked every step), the bodies exist
## and the attachment points are finite.
func is_config_valid() -> bool:
	if origin_body == null or insertion_body == null or not origin_local.is_finite() or not insertion_local.is_finite():
		return false
	if max_force == _seen_force and optimal_length == _seen_length and width == _seen_width and max_shortening_speed == _seen_speed \
			and eccentric_factor == _seen_ecc and tau_activation == _seen_tau_a and tau_deactivation == _seen_tau_d:
		return _config_ok
	_seen_force = max_force
	_seen_length = optimal_length
	_seen_width = width
	_seen_speed = max_shortening_speed
	_seen_ecc = eccentric_factor
	_seen_tau_a = tau_activation
	_seen_tau_d = tau_deactivation
	_config_ok = RiderMuscleConfig.value_ok("max_force", max_force) and RiderMuscleConfig.value_ok("optimal_length", optimal_length) \
		and RiderMuscleConfig.value_ok("width", width) and RiderMuscleConfig.value_ok("max_shortening_speed", max_shortening_speed) \
		and RiderMuscleConfig.value_ok("eccentric_factor", eccentric_factor) and RiderMuscleConfig.value_ok("tau_activation", tau_activation) \
		and RiderMuscleConfig.value_ok("tau_deactivation", tau_deactivation)
	return _config_ok


# --- Per-step computation ---

## World-space geometry, moment arm and tension capacity at the current state. `axis`: world hinge axis (positive angle = flexion); `pivot`: world hinge
## pivot. Returns geometry_ok (false switches the muscle off for this step). Reads the bodies, changes nothing in them.
func update_geometry(axis: Vector3, pivot: Vector3, min_moment_arm: float) -> bool:
	origin_world = origin_body.position + origin_body.orientation * origin_local
	insertion_world = insertion_body.position + insertion_body.orientation * insertion_local
	var path: Vector3 = insertion_world - origin_world
	length = path.length()
	if not (is_finite(length) and length > MIN_LENGTH):
		return _switch_off(Unavailable.DEGENERATE_PATH)
	direction = path / length
	var relative_velocity: Vector3 = insertion_body.velocity_at_point(insertion_world) - origin_body.velocity_at_point(origin_world)
	contraction_velocity = relative_velocity.dot(direction)
	moment_arm = -direction.dot(axis.cross(insertion_world - pivot))
	norm_length = length / optimal_length
	force_length = force_length_curve(norm_length, width)
	force_velocity = force_velocity_curve(contraction_velocity / (optimal_length * max_shortening_speed), eccentric_factor)
	if not (is_finite(moment_arm) and is_finite(contraction_velocity) and is_finite(force_length) and is_finite(force_velocity)):
		return _switch_off(Unavailable.NON_FINITE)
	if moment_arm * expected_sign < min_moment_arm:  # wrong sign (it would produce the opposite torque) or too small to be meaningful
		return _switch_off(Unavailable.MOMENT_ARM)
	geometry_ok = true
	unavailable_reason = Unavailable.NONE
	capacity = max_force * force_length * force_velocity
	torque_capacity = moment_arm * capacity
	return true


## Signed isometric full-activation torque (N m, expected_sign * it >= 0 when useful) and moment arm at the hinge angle reached by rotating the insertion
## by `delta` about `axis` from the bodies' current pose. Pure query. Returns (moment arm, torque); (0, 0) for a degenerate path.
func isometric_at(delta: float, axis: Vector3, pivot: Vector3) -> Vector2:
	var o: Vector3 = origin_body.position + origin_body.orientation * origin_local
	var i: Vector3 = pivot + Quaternion(axis, delta) * (insertion_body.position + insertion_body.orientation * insertion_local - pivot)
	var path: Vector3 = i - o
	var l: float = path.length()
	if not (is_finite(l) and l > MIN_LENGTH):
		return Vector2.ZERO
	var r: float = -(path / l).dot(axis.cross(i - pivot))
	return Vector2(r, r * max_force * force_length_curve(l / optimal_length, width))


func _switch_off(reason: int) -> bool:
	geometry_ok = false
	unavailable_reason = reason
	geometry_fault_count += 1
	capacity = 0.0
	torque_capacity = 0.0
	tension = 0.0
	return false


## Stages the activation of this step for `cmd` (clamped to [0, 1]); the committed activation is not changed.
func stage_activation(cmd: float, dt: float) -> void:
	command = clampf(cmd, 0.0, 1.0)
	pending_activation = next_activation(activation, command, dt, tau_activation, tau_deactivation)


func commit() -> void:
	activation = pending_activation


## Tension from the staged activation. Applies nothing: RiderMuscleActuator turns the tensions into a torque pair about the hinge.
func update_tension() -> void:
	tension = 0.0
	if not geometry_ok:
		return
	tension = maxf(0.0, pending_activation * capacity)
	if not is_finite(tension):
		tension = 0.0



## Back to rest: zero activation, command and tension (a disabled / released muscle is relaxed).
func relax() -> void:
	activation = 0.0
	command = 0.0
	pending_activation = 0.0
	tension = 0.0


## One dictionary per call (diagnostic queries only, never in the fixed step).
func diagnostic() -> Dictionary:
	return {"name": muscle_name, "length": length, "normalized_length": norm_length, "contraction_velocity": contraction_velocity,
		"force_length": force_length, "force_velocity": force_velocity, "activation_command": command, "activation": activation,
		"tension": tension, "capacity": capacity, "moment_arm": moment_arm, "torque_capacity": torque_capacity, "geometry_ok": geometry_ok,
		"unavailable_reason": Unavailable.keys()[unavailable_reason],
		"geometry_faults": geometry_fault_count}
