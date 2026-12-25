extends RefCounted
## Queries the provider at each point of a supplied trajectory and fills a RiderHorizonProfile. Reads only.

const Profile = preload("res://Simulation/Rider/rider_horizon_profile.gd")
const Trajectory = preload("res://Simulation/Rider/rider_trajectory.gd")
const SurfaceSample = preload("res://Simulation/Rider/rider_surface_sample.gd")

## Preview limits; at most Profile.MAX_HORIZONS of each are reported.
var preview_distances: PackedFloat64Array = PackedFloat64Array([5.0, 15.0, 30.0])
var preview_times: PackedFloat64Array = PackedFloat64Array([0.5, 1.0, 2.0])
var profile: Profile = Profile.new()


## A null provider or trajectory gives an empty profile.
func sample(provider, trajectory: Trajectory) -> Profile:
	profile.clear()
	if provider == null or trajectory == null:
		return profile
	profile.moving_geometry = provider.has_moving_geometry()
	var last_distance: float = -INF
	var last_time: float = -INF
	for i in mini(trajectory.count, Trajectory.CAPACITY):
		var at: Vector3 = trajectory.positions[i]
		var distance: float = trajectory.distances[i]
		var time: float = trajectory.times[i]
		if distance < 0.0 or time < 0.0:
			profile.skipped_behind += 1
			continue
		var point = profile.points[profile.count]
		point.query_position = at
		point.distance = distance
		point.time = time
		point.has_slope = false
		point.has_curvature = false
		# Out of order or non-finite entries are kept, flagged, and do not move the ordering reference.
		if at.is_finite() and is_finite(distance) and is_finite(time) and distance >= last_distance and time >= last_time:
			if last_distance != -INF:
				profile.max_spacing = maxf(profile.max_spacing, distance - last_distance)
			last_distance = distance
			last_time = time
			provider.query(at, time, point.sample)
		else:
			point.sample.reset()
			point.sample.status = SurfaceSample.Status.INVALID_QUERY
		_check(point.sample)
		profile.count += 1
	_geometry()
	_features()
	for limit in preview_distances:
		_horizon(limit, false)
	for limit in preview_times:
		_horizon(limit, true)
	return profile


## A provider that claims a surface but returns unusable numbers is not believed.
func _check(s: SurfaceSample) -> void:
	if s.has_surface() and not (s.position.is_finite() and s.normal.is_finite() and s.normal.is_normalized()):
		s.reset()
		s.status = SurfaceSample.Status.INVALID_GEOMETRY


func _geometry() -> void:
	for i in profile.count:
		var point = profile.points[i]
		if point.sample.status == SurfaceSample.Status.INVALID_QUERY:
			continue
		# Travel direction in plan view, from the neighbours that have usable positions.
		var before: Vector3 = point.query_position
		var after: Vector3 = point.query_position
		if i > 0 and profile.points[i - 1].query_position.is_finite():
			before = profile.points[i - 1].query_position
		if i + 1 < profile.count and profile.points[i + 1].query_position.is_finite():
			after = profile.points[i + 1].query_position
		var travel: Vector3 = after - before
		travel.y = 0.0
		if travel.length_squared() > 1.0e-8 and point.sample.has_surface() and point.sample.normal.y > 0.1:
			var forward: Vector3 = travel.normalized()
			var right: Vector3 = forward.cross(Vector3.UP)
			point.has_slope = true
			point.longitudinal_slope = -point.sample.normal.dot(forward) / point.sample.normal.y
			point.lateral_slope = -point.sample.normal.dot(right) / point.sample.normal.y
		var first: Vector3 = point.query_position - before
		var second: Vector3 = after - point.query_position
		first.y = 0.0
		second.y = 0.0
		var chord: Vector3 = first + second
		var product: float = first.length() * second.length() * chord.length()
		if product > 1.0e-8:
			# Curvature of the circle through three points.
			point.has_curvature = true
			point.trajectory_curvature = 2.0 * first.cross(second).y / product


func _features() -> void:
	for i in range(1, profile.count):
		var previous = profile.points[i - 1]
		var point = profile.points[i]
		if not (previous.sample.has_surface() and point.sample.has_surface()) or previous.sample.source_id == point.sample.source_id:
			continue
		var feature = profile.features[profile.feature_count]
		feature.index = i
		feature.distance_after = previous.distance
		feature.distance = point.distance
		feature.time = point.time
		feature.height_change = point.sample.position.y - previous.sample.position.y
		feature.surface = point.sample.surface
		feature.source_id = point.sample.source_id
		profile.feature_count += 1


func _horizon(limit: float, by_time: bool) -> void:
	if profile.horizon_count >= profile.horizons.size():
		return
	var horizon = profile.horizons[profile.horizon_count]
	horizon.limit = limit
	horizon.by_time = by_time
	horizon.count = 0
	horizon.valid_count = 0
	var reached: bool = false
	for i in profile.count:
		var point = profile.points[i]
		var value: float = point.time if by_time else point.distance
		if not is_finite(value):
			horizon.count += 1
			continue
		if value >= limit - 1.0e-9:
			reached = true
		if value > limit + 1.0e-9:
			break
		horizon.count += 1
		if point.sample.status == SurfaceSample.Status.VALID:
			horizon.valid_count += 1
	horizon.complete = reached and horizon.count > 0 and horizon.valid_count == horizon.count
	profile.horizon_count += 1
