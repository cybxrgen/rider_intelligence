extends RefCounted
## Predicts where the two tyres will run, from a RiderMotionState. Pure function of that state and the parameters below:
## it holds no reference to any body, rider or control, and nothing in the simulation reads it back.
##
## Model: the frame keeps its turning geometry. The velocity at the rear contact keeps its angle to the heading and the
## path keeps the curvature yaw_rate / speed, so at constant speed this is exactly the constant-yaw-rate model. The front
## contact is carried rigidly with the frame, so it runs outside the rear by the wheelbase's off-tracking. Its
## initial position includes the present steering articulation, which is then assumed frozen. With
## acceleration_hold > 0 the measured acceleration changes the TIMING along that path for that long; the shape does not
## change.

const State = preload("res://Simulation/Rider/rider_motion_state.gd")
const Prediction = preload("res://Simulation/Rider/rider_trajectory_prediction.gd")
const Trajectory = preload("res://Simulation/Rider/rider_trajectory.gd")

const GRAVITY: float = 9.81

# ---- Horizon ----
## Preview time (s).
var horizon_time: float = 2.0
## When horizon_time covers less than this distance, the time is extended (m), up to max_horizon_time (s).
var min_distance: float = 5.0
var max_horizon_time: float = 4.0
## The path is cut here (m).
var max_distance: float = 60.0
## Finest point spacing (m). Longer paths spread RiderTrajectory.CAPACITY points evenly.
var point_spacing: float = 0.25
## How long a reliable measured acceleration is assumed to last (s). 0 = constant speed.
var acceleration_hold: float = 2.0

# ---- Validity ----
var min_speed: float = 1.0
var max_lean: float = 1.1
var max_sideslip: float = 0.35

# ---- Confidence: fitted on the tuning manoeuvres only (Tests/prediction_scenarios.gd), 8 to 25 m/s, flat ground ----
## Target of the fit: both wheel contacts staying within this horizontal distance (m). The result is a heuristic score, not a probability.
const TOLERANCE: float = 0.5
var sigma_reference: float = 1.424
var sigma_exponent: float = 1.759
var sigma_floor: float = 0.02
## Yaw-rate doubt (rad/s): always present, per unit of the present trend, and per unit of yaw noise.
var yaw_rate_doubt: float = 0.016
var trend_time: float = 0.123
var yaw_noise_gain: float = 0.083
## Acceleration doubt (m/s^2): always present and per unit of acceleration noise.
var accel_doubt: float = 0.38
var accel_noise_gain: float = 0.576
## Not fitted (no data): acceleration doubt when constant speed is assumed, the factor for a lifted wheel or
## filters younger than settle_time, and the ceiling beyond 2 s.
var fallback_accel_doubt: float = 1.64
var unusual_factor: float = 0.5
var settle_time: float = 0.25

var prediction: Prediction = Prediction.new()


func predict(state: State) -> Prediction:
	var p: Prediction = prediction
	p.clear(Prediction.Validity.INVALID_STATE)
	p.acceleration_used = false
	if state == null or not state.valid or not _finite(state):
		return p
	var speed: float = state.velocity.length()
	if state.airborne:
		p.clear(Prediction.Validity.AIRBORNE)
		return p
	if absf(state.lean) > max_lean:
		p.clear(Prediction.Validity.FALLEN)
		return p
	if speed < min_speed:
		p.clear(Prediction.Validity.TOO_SLOW)
		return p
	var sideslip: float = state.heading.signed_angle_to(state.velocity, Vector3.UP)
	if absf(sideslip) > max_sideslip:
		p.clear(Prediction.Validity.SLIDING)
		return p
	var curvature: float = state.yaw_rate / speed
	var direction: Vector3 = state.velocity / speed
	var left: Vector3 = Vector3.UP.cross(direction)
	var offset: Vector3 = state.front_contact - state.rear_contact
	offset.y = 0.0
	# Front arc length per metre of rear arc length: |direction + curvature (up x offset)|.
	var front_ratio: float = (direction + curvature * Vector3.UP.cross(offset)).length()
	# A missing or doubtful acceleration is not a reason to refuse: assume constant speed and say so.
	p.acceleration_used = acceleration_hold > 0.0 and state.long_accel_reliable and is_finite(state.long_accel)
	var acceleration: float = state.long_accel if p.acceleration_used else 0.0

	var duration: float = horizon_time
	if _travel(speed, acceleration, duration) < min_distance:
		duration = minf(maxf(_time_at(speed, acceleration, min_distance), horizon_time), max_horizon_time)
	# A path that comes to a stop covers only the time until then.
	if acceleration < 0.0 and speed + acceleration * acceleration_hold <= 0.0:
		duration = minf(duration, speed / -acceleration)
	var length: float = minf(_travel(speed, acceleration, duration), max_distance)
	if length < max_distance:
		p.horizon = duration
	else:
		p.horizon = _time_at(speed, acceleration, max_distance)
	var intervals: int = clampi(ceili(length / point_spacing), 1, Trajectory.CAPACITY - 1)

	p.validity = Prediction.Validity.VALID
	p.speed = speed
	p.curvature = curvature
	p.sideslip = sideslip
	var yaw_doubt: float = yaw_rate_doubt + yaw_noise_gain * state.yaw_noise + trend_time * (absf(state.yaw_accel)
		+ GRAVITY * absf(state.lean_rate) / (speed * pow(cos(state.lean), 2)))
	var along_doubt: float = accel_doubt + accel_noise_gain * state.accel_noise if p.acceleration_used else fallback_accel_doubt
	var factor: float = unusual_factor if state.wheel_lifted or state.history < settle_time else 1.0
	for i in intervals + 1:
		var s: float = length * i / intervals
		var time: float = minf(_time_at(speed, acceleration, s), p.horizon)
		var angle: float = curvature * s
		var rear_point: Vector3 = state.rear_contact
		if absf(curvature) < 1.0e-6:
			rear_point += direction * s + left * (0.5 * angle * s)
		else:
			rear_point += direction * (sin(angle) / curvature) + left * ((1.0 - cos(angle)) / curvature)
		var front_point: Vector3 = rear_point + offset.rotated(Vector3.UP, angle)
		front_point.y = state.front_contact.y
		p.rear.add(rear_point, s, time)
		p.front.add(front_point, s * front_ratio, time)
		p.headings[i] = angle
		var lateral: float = sigma_floor + 0.5 * speed * yaw_doubt * time * time
		var along: float = sigma_floor + 0.5 * along_doubt * time * time
		p.lateral_sigma[i] = lateral
		p.along_sigma[i] = along
		var grade: float = 1.0 / (1.0 + pow(Vector2(lateral, along).length() / sigma_reference, sigma_exponent))
		p.confidence[i] = factor * minf(grade, confidence_ceiling(time))
	return p


## Upper bound of confidence at a horizon. A calm-looking state cannot be told from one just before a manoeuvre,
## so long horizons are never graded high: 1 up to 1 s, 0.5 at 2 s, 0.25 beyond (not validated).
static func confidence_ceiling(time: float) -> float:
	if time <= 1.0:
		return 1.0
	return 1.0 - 0.5 * (time - 1.0) if time <= 2.0 + 1.0e-9 else 0.25


## Distance covered after `time`, the acceleration lasting acceleration_hold and never reversing the motion.
func _travel(speed: float, acceleration: float, time: float) -> float:
	var held: float = _held(speed, acceleration)
	var t: float = minf(time, held)
	return speed * t + 0.5 * acceleration * t * t + maxf(speed + acceleration * held, 0.0) * maxf(time - held, 0.0)


## Inverse of _travel; INF when the machine would stop before `distance`.
func _time_at(speed: float, acceleration: float, distance: float) -> float:
	var held: float = _held(speed, acceleration)
	var covered: float = speed * held + 0.5 * acceleration * held * held
	if distance <= covered:
		if absf(acceleration) < 1.0e-6:
			return distance / speed
		return (sqrt(maxf(speed * speed + 2.0 * acceleration * distance, 0.0)) - speed) / acceleration
	var after: float = speed + acceleration * held
	return held + (distance - covered) / after if after > 1.0e-6 else INF


## Time for which the acceleration applies: acceleration_hold, or until standstill.
func _held(speed: float, acceleration: float) -> float:
	if acceleration < -1.0e-6:
		return minf(acceleration_hold, speed / -acceleration)
	return acceleration_hold


func _finite(s: State) -> bool:
	return s.rear_contact.is_finite() and s.front_contact.is_finite() and s.heading.is_finite() and s.velocity.is_finite() \
		and is_finite(s.yaw_rate) and is_finite(s.yaw_accel) and is_finite(s.yaw_noise) and is_finite(s.accel_noise) and is_finite(s.lean) and is_finite(s.lean_rate)
