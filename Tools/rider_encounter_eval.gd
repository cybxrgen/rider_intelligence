extends SceneTree
## Stage 3B-a evaluation: the estimator at 10 Hz on the baseline bump experiment, judged against the first tyre load on the bump.
## Usage: godot --headless --path . --script res://Tools/rider_encounter_eval.gd -- --out=<dir> [--speed=N] [--cost]

const Rig = preload("res://Tests/encounter_rig.gd")
const Shape = preload("res://Simulation/Scene/scene_shape.gd")
const Reader = preload("res://Simulation/Rider/rider_motion_reader.gd")
const Predictor = preload("res://Simulation/Rider/rider_trajectory_predictor.gd")
const Estimator = preload("res://Simulation/Rider/rider_environment_encounter_estimator.gd")

const DT: float = 1.0 / 120.0
const HEIGHT: float = 0.05


func _initialize() -> void:
	var out: String = "user://encounter"
	var speeds: Array = [5.0, 8.0, 12.0]
	var cost: bool = false
	var name: String = "timing"
	for a in OS.get_cmdline_user_args():
		if a.begins_with("--out="):
			out = a.substr(6)
		elif a.begins_with("--speed="):
			speeds = [a.substr(8).to_float()]
			name = "timing_v%02d" % int(speeds[0])
		elif a == "--cost":
			cost = true
	DirAccess.make_dir_recursive_absolute(out)
	var results = []
	if cost:
		name = "cost"
		results = _cost()
	else:
		for speed in speeds:
			# Phases of the baseline experiment (3.0 s approach), then one short approach inside the launch transient.
			for approach in [2.9, 2.95, 3.0, 3.05, 3.1, 2.0]:
				results.append(_timing(speed, approach))
				print("v%d approach %.2f done" % [int(speed), approach])
	var f := FileAccess.open("%s/%s.json" % [out, name], FileAccess.WRITE)
	f.store_string(JSON.stringify(results, " "))
	f.close()
	quit(0)


func _timing(speed: float, approach: float) -> Dictionary:
	var rig = Rig.new(true)
	var bike = rig.bike
	for body in rig.world.bodies:
		body.linear_velocity = Vector3(0.0, 0.0, -speed)
	for pair in [[bike.front_wheel, bike.config.front_wheel_radius], [bike.rear_wheel, bike.config.rear_wheel_radius]]:
		pair[0].angular_velocity = (pair[0].orientation * Vector3.RIGHT) * (-speed / pair[1])
	var reader = Reader.new()
	var toe: float = reader.read(bike, DT).front_contact.z - speed * approach
	rig.bump(toe, HEIGHT)
	var predictor = Predictor.new()
	var estimator = Estimator.new()
	estimator.front_footprint.radius = bike.config.front_wheel_radius
	estimator.front_footprint.half_width = bike.config.front_wheel_width * 0.5
	estimator.rear_footprint.radius = bike.config.rear_wheel_radius
	estimator.rear_footprint.half_width = bike.config.rear_wheel_width * 0.5
	var measured: Dictionary = {}
	var observations: Array = []
	var ids: Dictionary = {}
	var max_agreeing: int = 0
	var deflections: Array = []
	for k in roundi((approach + 1.0) / DT):
		rig.world.step()
		var state = reader.read(bike, DT)
		var now: float = rig.world.simulation_time
		for rec in rig.layer._pairs:
			if not rec.wheel:
				continue
			var wheel: String = "front" if rec.x.body == bike.front_wheel else "rear"
			if not measured.has(wheel) and rec.slots[0].enabled and rec.slots[0].is_touching():
				measured[wheel] = now
		if k % 12 != 0:
			continue
		# Static deflection as the ground tyre patch reports it (read only).
		for pair in [[bike.front_wheel_contact, estimator.front_footprint], [bike.rear_wheel_contact, estimator.rear_footprint]]:
			if pair[0].is_touching():
				pair[1].deflection = pair[0].max_penetration()
		deflections.append([estimator.front_footprint.deflection, estimator.rear_footprint.deflection])
		estimator.update(rig.adapter, predictor.predict(state), now, now)
		for event in estimator.events:
			ids[event.id] = true
			max_agreeing = maxi(max_agreeing, event.observations)
			for wheel in ["front", "rear"]:
				var w = event.get(wheel)
				if w.present and not w.held and not w.already_entered and w.entry_time >= 0.0:
					observations.append({"wheel": wheel, "t": now, "predicted": w.entry_time, "height_error": w.height - HEIGHT,
						"entry_edge_error": -w.entry_position.z + toe, "exit_edge_error": -w.exit_position.z + toe - 0.5,
						"known": event.status == 0, "truncated": w.truncated, "sources": event.source_ids.size()})
	var summary: Dictionary = {"speed": speed, "approach": approach, "first_load": measured, "event_ids": ids.size(),
		"max_agreeing": max_agreeing, "deflection_last": deflections.back(), "observations": observations}
	for wheel in ["front", "rear"]:
		var bins: Dictionary = {}
		for o in observations:
			if o.wheel != wheel or not measured.has(wheel) or o.t >= measured[wheel]:
				continue
			var lead: float = measured[wheel] - o.t
			var key: String = "0.0-0.5" if lead <= 0.5 else ("0.5-1.0" if lead <= 1.0 else ("1.0-1.5" if lead <= 1.5 else "above 1.5"))
			if not bins.has(key):
				bins[key] = {"n": 0, "min": INF, "max": -INF, "height_error_max": 0.0, "edge_error_max": 0.0}
			var b: Dictionary = bins[key]
			var error: float = o.predicted - measured[wheel]
			if not o.known:
				b.unknown = b.get("unknown", 0) + 1
			b.n += 1
			b.min = minf(b.min, error)
			b.max = maxf(b.max, error)
			# Geometry is claimed only for KNOWN observations.
			if o.known:
				b.height_error_max = maxf(b.height_error_max, absf(o.height_error))
				b.edge_error_max = maxf(b.edge_error_max, maxf(absf(o.entry_edge_error), absf(o.exit_edge_error)))
		summary[wheel] = bins
	rig.free_nodes()
	return summary


## Cost of one observation (both wheels) against object count; and of several solids stacked in the corridor.
func _cost() -> Array:
	var out: Array = []
	for case in [[2, "beside", 0.0], [2, "beside", 0.02], [12, "beside", 0.02], [24, "beside", 0.02], [2, "in path", 0.02],
			[12, "in path", 0.02], [24, "in path", 0.02]]:
		var rig = Rig.new()
		var n: int = case[0]
		for i in n:
			if case[1] == "in path":
				rig.add(Shape.Kind.BOX, 0.0, -4.0 - 0.3 * i, Vector3(1.0, 0.04, 0.2))
			else:
				rig.add(Shape.Kind.BOX, 4.0 if i % 2 == 0 else -4.0, -2.0 - 0.6 * i, Vector3(1.0, 0.04, 0.2))
		var prediction = Rig.prediction(8.0, case[2] * 8.0)
		var estimator = Estimator.new()
		var times: Array = []
		var objects_before: int = 0
		var memory_before: int = 0
		for k in 320:
			if k == 20:
				objects_before = int(Performance.get_monitor(Performance.OBJECT_COUNT))
				memory_before = OS.get_static_memory_usage()
			var start: int = Time.get_ticks_usec()
			estimator.update(rig.adapter, prediction, 0.0, 0.0)
			if k >= 20:
				times.append(Time.get_ticks_usec() - start)
		var grown: int = OS.get_static_memory_usage() - memory_before
		var leaked: int = int(Performance.get_monitor(Performance.OBJECT_COUNT)) - objects_before
		times.sort()
		out.append({"objects": n, "placement": case[1], "curvature": case[2], "median_us": times[times.size() / 2],
			"p95_us": times[int(times.size() * 0.95)], "segment_queries": estimator.segment_queries,
			"intersections": estimator.intersections, "events": estimator.events.size(), "object_growth": leaked,
			"static_memory_growth_bytes": grown})
		rig.free_nodes()
	return out
