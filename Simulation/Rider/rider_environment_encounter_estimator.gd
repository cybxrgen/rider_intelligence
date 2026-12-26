extends RefCounted
## Turns predicted front and rear contact paths plus segment queries into encounter descriptions. Reads only; holds no
## reference to the simulation, and nothing in the rider consumes it.

const Prediction = preload("res://Simulation/Rider/rider_trajectory_prediction.gd")
const Trajectory = preload("res://Simulation/Rider/rider_trajectory.gd")
const SurfaceSample = preload("res://Simulation/Rider/rider_surface_sample.gd")
const SegmentResult = preload("res://Simulation/Rider/rider_segment_result.gd")
const Encounter = preload("res://Simulation/Rider/rider_encounter.gd")

## Of the whole predicted path. CLEAR means: every corridor was fully queried and nothing is in it, ALONG THE PREDICTED PATH
## up to clear_time. It is never produced from missing, unsupported, uncertain or stale information.
enum Horizon { UNKNOWN, CLEAR, ENCOUNTERS }

## Tyre seen by the query and by the timing correction.
class Footprint:
	var radius: float = 0.31
	var half_width: float = 0.06
	## Static radial deflection under load (m). The tyre first touches an edge sqrt(r^2 - (r - d - h)^2) before its contact point.
	var deflection: float = 0.012


var front_footprint: Footprint = Footprint.new()
var rear_footprint: Footprint = Footprint.new()
var max_age: float = 0.2
## Solids closer than this along a path form one obstacle (m).
var merge_gap: float = 0.05
## Trajectory points are joined into one chord while they stay this close to it (m).
var chord_tolerance: float = 0.001
## Entry times this close agree (consecutive-observation count), and this close may be the same event.
var stable_tolerance: float = 0.05
var match_tolerance: float = 0.35
var y_below: float = 0.5
var y_above: float = 1.0

## An event the path missed is remembered this long (s), unseen by consumers, so that it returns under the same identity.
var memory_time: float = 0.35

var events: Array = []
var _missed: Array = []
var horizon_status: int = Horizon.UNKNOWN
## Path time covered by the last observation (s).
var clear_time: float = 0.0
var observation_time: float = 0.0
var segment_queries: int = 0
var intersections: int = 0

var _next_id: int = 1
var _result: SegmentResult = SegmentResult.new()
var _unknown: PackedStringArray = PackedStringArray()


func reset() -> void:
	events.clear()
	_missed.clear()
	horizon_status = Horizon.UNKNOWN


## True if `event` may be used at `now`. A future consumer also has to require three observations.
func accepted(event: Encounter, now: float) -> bool:
	return event.status == Encounter.Status.KNOWN and event.age(now) <= max_age + 1.0e-9 and event.age(now) >= -1.0e-9


## Horizon status as seen at `now`: a stale observation says nothing.
func status_at(now: float) -> int:
	return horizon_status if now - observation_time <= max_age + 1.0e-9 else Horizon.UNKNOWN


## `prediction` was made at simulation time `observed`; `now` is the present.
func update(provider, prediction: Prediction, observed: float, now: float) -> void:
	segment_queries = 0
	intersections = 0
	_unknown.clear()
	observation_time = observed
	clear_time = 0.0
	var usable: bool = provider != null and prediction != null and prediction.is_usable() and prediction.rear.count > 1 \
			and prediction.front.count > 1 and now - observed <= max_age + 1.0e-9 and now >= observed - 1.0e-9
	if not usable:
		horizon_status = Horizon.UNKNOWN
		for i in range(events.size() - 1, -1, -1):
			var e: Encounter = events[i]
			e.status = Encounter.Status.UNKNOWN
			e.observations = 0
			e.reasons = PackedStringArray(["no usable prediction"])
			e.prediction_validity = prediction.validity if prediction != null else 0
			if now - e.observation_time > 1.5 * max_age:
				events.remove_at(i)
		return
	var low: Vector3 = prediction.rear.positions[0]
	var high: Vector3 = low
	for path in [prediction.rear, prediction.front]:
		for i in path.count:
			low = low.min(path.positions[i])
			high = high.max(path.positions[i])
	var margin: Vector3 = Vector3.ONE * (maxf(front_footprint.half_width, rear_footprint.half_width) + 0.01)
	provider.begin_sweep(low - margin, high + margin)
	var front_groups: Array = _wheel_groups(provider, prediction, prediction.front, front_footprint, observed)
	var rear_groups: Array = _wheel_groups(provider, prediction, prediction.rear, rear_footprint, observed)
	provider.end_sweep()
	clear_time = prediction.horizon
	_track(_pair(front_groups, rear_groups), prediction, observed)
	for e in events:
		if e.status != Encounter.Status.KNOWN:
			_doubt("an event is unknown")
	if not _unknown.is_empty():
		horizon_status = Horizon.UNKNOWN
	else:
		horizon_status = Horizon.ENCOUNTERS if not events.is_empty() else Horizon.CLEAR


func _doubt(reason: String) -> void:
	if not _unknown.has(reason):
		_unknown.append(reason)


## Obstacles under one wheel's corridor, in order of path distance.
func _wheel_groups(provider, prediction: Prediction, path: Trajectory, tyre: Footprint, observed: float) -> Array:
	var hits: Array = []
	var y: float = path.positions[0].y
	var start: int = 0
	while start < path.count - 1:
		# Longest chord from `start` that stays within chord_tolerance of the points it replaces.
		var end: int = start + 1
		while end + 1 < path.count and _fits(path, start, end + 1):
			end += 1
		var a: Vector3 = path.positions[start]
		var b: Vector3 = path.positions[end]
		var chord: Vector3 = Vector3(b.x - a.x, 0.0, b.z - a.z)
		var length: float = chord.length()
		if length > 1.0e-6:
			var forward: Vector3 = chord / length
			# Cover the wedge left open where the next chord turns.
			var extra: float = 0.0
			if end + 1 < path.count:
				var next: Vector3 = path.positions[end + 1] - b
				next.y = 0.0
				extra = tyre.half_width * forward.cross(next.normalized()).length()
			provider.query_segment(a, b + forward * extra, tyre.half_width, y - y_below, y + y_above, path.times[start], _result)
			segment_queries += 1
			if _result.status != SurfaceSample.Status.VALID:
				_doubt("query status %d" % _result.status)
			if _result.moving_geometry:
				_doubt("moving geometry")
			if _result.overflow:
				_doubt("too many solids")
			var scale: float = (path.distances[end] - path.distances[start]) / length
			for i in _result.count:
				var interval = _result.intervals[i]
				if interval.top <= _result.ground_height + 0.001:
					continue
				intersections += 1
				if interval.status != SurfaceSample.Status.VALID:
					_doubt("unsupported or uncertain solid")
				hits.append({"ids": [interval.source_id], "in": path.distances[start] + minf(interval.s_enter, length) * scale,
					"out": path.distances[start] + minf(interval.s_exit, length) * scale, "entry": interval.entry_height - _result.ground_height,
					"height": interval.top - _result.ground_height, "lat_min": interval.lateral_min, "lat_max": interval.lateral_max,
					"status": interval.status, "ground": _result.status})
		start = end
	hits.sort_custom(func(p, q): return p["in"] < q["in"])
	var groups: Array = []
	for hit in hits:
		var g = null if groups.is_empty() else groups.back()
		if g == null or hit["in"] > g["out"] + merge_gap:
			groups.append(hit)
			continue
		if not g.ids.has(hit.ids[0]):
			g.ids.append(hit.ids[0])
		if hit["in"] <= g["in"] + 1.0e-4:
			g.entry = maxf(g.entry, hit.entry)
		g["out"] = maxf(g["out"], hit["out"])
		g.height = maxf(g.height, hit.height)
		g.lat_min = minf(g.lat_min, hit.lat_min)
		g.lat_max = maxf(g.lat_max, hit.lat_max)
		if hit.status != SurfaceSample.Status.VALID:
			g.status = hit.status
		if hit.ground != SurfaceSample.Status.VALID:
			g.ground = hit.ground
	for g in groups:
		g.wheel = _wheel(prediction, path, tyre, g, observed)
	return groups


func _fits(path: Trajectory, start: int, end: int) -> bool:
	var a: Vector3 = path.positions[start]
	var chord: Vector3 = path.positions[end] - a
	chord.y = 0.0
	if chord.length_squared() < 1.0e-12:
		return true
	var direction: Vector3 = chord.normalized()
	for i in range(start + 1, end):
		var d: Vector3 = path.positions[i] - a
		d.y = 0.0
		if (d - direction * d.dot(direction)).length() > chord_tolerance:
			return false
	return true


func _wheel(prediction: Prediction, path: Trajectory, tyre: Footprint, g: Dictionary, observed: float) -> Encounter.Wheel:
	var w: Encounter.Wheel = Encounter.Wheel.new()
	var end: float = path.distances[path.count - 1]
	w.present = true
	w.entry_distance = g["in"]
	w.exit_distance = g["out"]
	w.entry_position = _at(path, path.positions, g["in"])
	w.exit_position = _at(path, path.positions, g["out"])
	var first: float = g["in"] - _lead(tyre, g.entry)
	var last: float = g["out"] + _lead(tyre, 0.0)
	w.already_entered = first <= 0.0
	w.truncated = g["out"] >= end - 0.001
	w.entry_time = observed + _time(path, maxf(first, 0.0)) if first <= end else -1.0
	w.exit_time = observed + _time(path, last) if last <= end else -1.0
	w.height = g.height
	w.length = g["out"] - g["in"]
	w.lateral_min = g.lat_min
	w.lateral_max = g.lat_max
	var i: int = 0
	while i < path.count - 1 and path.distances[i] < g["in"]:
		i += 1
	w.lateral_sigma = prediction.lateral_sigma[i]
	return w


func _lead(tyre: Footprint, edge_height: float) -> float:
	var centre: float = tyre.radius - tyre.deflection - clampf(edge_height, 0.0, tyre.radius)
	return sqrt(maxf(tyre.radius * tyre.radius - centre * centre, 0.0))


func _segment(path: Trajectory, distance: float) -> int:
	var i: int = 1
	while i < path.count - 1 and path.distances[i] < distance:
		i += 1
	return i


func _time(path: Trajectory, distance: float) -> float:
	var i: int = _segment(path, distance)
	var w: float = clampf((distance - path.distances[i - 1]) / maxf(path.distances[i] - path.distances[i - 1], 1.0e-9), 0.0, 1.0)
	return lerpf(path.times[i - 1], path.times[i], w)


func _at(path: Trajectory, positions: PackedVector3Array, distance: float) -> Vector3:
	var i: int = _segment(path, distance)
	var w: float = clampf((distance - path.distances[i - 1]) / maxf(path.distances[i] - path.distances[i - 1], 1.0e-9), 0.0, 1.0)
	return positions[i - 1].lerp(positions[i], w)


## Front and rear obstacles sharing a source are one event.
func _pair(front_groups: Array, rear_groups: Array) -> Array:
	var found: Array = []
	for entry in [["front", front_groups], ["rear", rear_groups]]:
		for g in entry[1]:
			var target = null
			for c in found:
				if not c.has(entry[0]) and g.ids.any(func(id): return c.ids.has(id)):
					target = c
					break
			if target == null:
				target = {"ids": [], "groups": []}
				found.append(target)
			target[entry[0]] = g.wheel
			target.groups.append(g)
			for id in g.ids:
				if not target.ids.has(id):
					target.ids.append(id)
	return found


## Carries identity, the held (passed) wheel and the agreement count from one observation to the next.
func _track(found: Array, prediction: Prediction, observed: float) -> void:
	var old: Array = events.duplicate()
	old.append_array(_missed.filter(func(p): return observed - p.observation_time <= memory_time))
	var was_missed: Array = _missed
	events = []
	for c in found:
		var e: Encounter = Encounter.new()
		e.source_ids = c.ids
		e.front = c.get("front", Encounter.Wheel.new())
		e.rear = c.get("rear", Encounter.Wheel.new())
		var previous: Encounter = null
		for p in old:
			if not p.source_ids.any(func(id): return c.ids.has(id)):
				continue
			var same: bool = false
			for name in ["front", "rear"]:
				var a = p.get(name)
				var b = e.get(name)
				if a.present and b.present and (b.already_entered or absf(a.entry_time - b.entry_time) <= match_tolerance):
					same = true
			if same or (p.front.present and p.front.entry_time <= observed and not e.front.present):
				previous = p
				break
		if previous != null:
			old.erase(previous)
			e.id = previous.id
			# Compare absolute entry times of a wheel that is still approaching in both observations.
			var agreed: bool = true
			for name in ["front", "rear"]:
				var a = previous.get(name)
				var b = e.get(name)
				if not a.present:
					continue
				if not b.present:
					if a.entry_time >= 0.0 and a.entry_time <= observed:
						a.held = true
						e.set(name, a)
				elif b.already_entered and a.entry_time >= 0.0:
					# Only the part ahead of the contact is seen now: keep what was known of the whole.
					b.entry_time = minf(a.entry_time, b.entry_time)
					b.entry_position = a.entry_position
					b.height = maxf(a.height, b.height)
					b.length = maxf(a.length, b.length)
				elif absf(a.entry_time - b.entry_time) > stable_tolerance:
					agreed = false
			e.observations = previous.observations + 1 if agreed and not was_missed.has(previous) else 1
		else:
			e.id = _next_id
			_next_id += 1
		e.observation_time = observed
		e.prediction_validity = prediction.validity
		for name in ["front", "rear"]:
			var w = e.get(name)
			if w.present:
				e.height = maxf(e.height, w.height)
				e.length = maxf(e.length, w.length)
		e.confidence = prediction.confidence_at(maxf(e.first_entry() - observed, 0.0)) if e.first_entry() >= 0.0 else 0.0
		var reasons: PackedStringArray = PackedStringArray()
		for g in c.groups:
			if g.status != SurfaceSample.Status.VALID:
				reasons.append("solid status %d" % g.status)
			if g.ground != SurfaceSample.Status.VALID:
				reasons.append("query status %d" % g.ground)
		if (e.front.present and e.front.truncated) or (e.rear.present and e.rear.truncated):
			reasons.append("continues beyond the predicted path")
		if e.first_entry() < 0.0:
			reasons.append("entry beyond the predicted path")
		e.reasons = reasons
		e.status = Encounter.Status.KNOWN if reasons.is_empty() else Encounter.Status.UNKNOWN
		events.append(e)
	# Events that matched nothing leave `events` at once: passed, or the predicted path no longer crosses them.
	_missed = old.filter(func(p): return observed - p.observation_time <= memory_time and p.first_entry() > observed)
	events.sort_custom(func(a, b): return a.first_entry() < b.first_entry())
