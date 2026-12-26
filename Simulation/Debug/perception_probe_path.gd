extends RefCounted
## TEST INPUT for the perception debug view, not a rider prediction (trajectory prediction is Stage 3 and does not exist).
## Fills a RiderTrajectory with a constant-curvature arc on the ground (y = 0) from a pose, curvature chosen by the person testing.

const Trajectory = preload("res://Simulation/Rider/rider_trajectory.gd")

## Below this speed (m/s) point times assume it, so that time horizons still mean something while parked.
const NOMINAL_SPEED: float = 5.0


static func time_speed(speed: float) -> float:
	return maxf(speed, NOMINAL_SPEED) if is_finite(speed) else NOMINAL_SPEED


## `forward` is flattened to the ground; curvature in 1/m, + turns left (the profile's convention).
static func fill(out: Trajectory, origin: Vector3, forward: Vector3, curvature: float, spacing: float, speed: float) -> void:
	out.clear()
	var heading: Vector3 = Vector3(forward.x, 0.0, forward.z)
	if heading.length_squared() < 1.0e-8:
		return
	heading = heading.normalized()
	var left: Vector3 = Vector3.UP.cross(heading)
	for i in Trajectory.CAPACITY:
		var s: float = i * spacing
		var at: Vector3 = Vector3(origin.x, 0.0, origin.z)
		if absf(curvature) < 1.0e-6:
			at += heading * s
		else:
			at += heading * (sin(curvature * s) / curvature) + left * ((1.0 - cos(curvature * s)) / curvature)
		out.add(at, s, s / time_speed(speed))
