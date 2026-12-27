extends SceneTree
## Stage 3B0 measurement tool: the EXISTING rider over a static bump, with no anticipatory behaviour. Reads only; it changes no
## physics, rider or predictor parameter. Specification: Documentation/TESTING.md, "Stationary bump experiment".
## Usage: godot --headless --path . --script res://Tools/rider_bump_baseline.gd -- --out=<dir>
## Writes <dir>/summary[_vNN].json and time series CSVs. Add --speed=N to run one approach speed only (for short shell limits).

const SimWorld = preload("res://Simulation/Core/sim_world.gd")
const Prototype = preload("res://Simulation/Motorcycle/motorcycle_prototype.gd")
const BikeBuilder = preload("res://Simulation/Motorcycle/motorcycle_builder.gd")
const RiderBuilder = preload("res://Simulation/Rider/rider_builder.gd")
const SceneLayer = preload("res://Simulation/Scene/scene_layer.gd")
const Shape = preload("res://Simulation/Scene/scene_shape.gd")
const Renderer = preload("res://Simulation/Presentation/simulation_renderer.gd")
const Adapter = preload("res://Simulation/Scene/scene_layer_environment_adapter.gd")
const Reader = preload("res://Simulation/Rider/rider_motion_reader.gd")
const Predictor = preload("res://Simulation/Rider/rider_trajectory_predictor.gd")
const Sampler = preload("res://Simulation/Rider/rider_horizon_sampler.gd")

const RAMP_LENGTH: float = 0.25   # each of the two wedges (m)
const RAMP_WIDTH: float = 2.0
const APPROACH_TIME: float = 3.0  # nominal time from launch to the toe (s)
const DURATION: float = 5.5
const PREDICT_STRIDE: int = 12    # 10 Hz at 120 Hz
const HINGES: Array = ["knee_r", "knee_l", "elbow_r", "elbow_l"]
const JOINTS: Array = ["hip_r", "hip_l", "knee_r", "knee_l", "ankle_r", "ankle_l", "lumbar", "neck", "shoulder_r", "shoulder_l", "elbow_r", "elbow_l", "wrist_r", "wrist_l"]

var _renderer
## Run length (s), and whether the 10 Hz prediction audit runs. Subclassing tools may change them.
var duration: float = DURATION
var audit_predictions: bool = true


## Hooks for tools built on this experiment (Stage 3B-b); the baseline adds nothing.
func _prepare(_world, _bike, _rider, _toe_z: float) -> void:
	pass


func _extra(_row: Dictionary, _rider, _dt: float) -> void:
	pass


func _initialize() -> void:
	var out: String = "user://bump"
	var speeds: Array = [5.0, 8.0, 12.0]
	var suffix_name: String = ""
	for a in OS.get_cmdline_user_args():
		if a.begins_with("--out="):
			out = a.substr(6)
		elif a.begins_with("--speed="):
			speeds = [a.substr(8).to_float()]
			suffix_name = "_v%02d" % int(speeds[0])
	DirAccess.make_dir_recursive_absolute(out)
	_renderer = Renderer.new()
	var results: Array = []
	# [speed, height, dt, iterations, label, keep time series, approach time]. Flat controls precede the runs compared with them.
	var cases: Array = []
	for speed in speeds:
		var v: String = "v%02d" % int(speed)
		for height in [0.0, 0.03, 0.05, 0.08]:
			cases.append([speed, height, 1.0 / 120.0, 10, "%s_h%03d" % [v, roundi(height * 1000.0)], height == 0.0 or height == 0.05, APPROACH_TIME])
		# Same bump placed at other points of the rider's own oscillation: the spread an acceptance threshold has to exceed.
		for shift in [-0.10, -0.05, 0.05, 0.10]:
			cases.append([speed, 0.05, 1.0 / 120.0, 10, "%s_h050_phase%+d" % [v, roundi(shift * 1000.0)], false, APPROACH_TIME + shift])
		cases.append([speed, 0.05, 1.0 / 120.0, 10, "%s_h050_repeat" % v, false, APPROACH_TIME])
		for height in [0.0, 0.05]:
			cases.append([speed, height, 1.0 / 240.0, 10, "%s_h%03d_dt240" % [v, roundi(height * 1000.0)], false, APPROACH_TIME])
			cases.append([speed, height, 1.0 / 120.0, 40, "%s_h%03d_it40" % [v, roundi(height * 1000.0)], false, APPROACH_TIME])
	var flat: Dictionary = {}
	for c in cases:
		var run: Dictionary = _run(c[0], c[1], c[2], c[3], c[6])
		var suffix: String = "_dt240" if str(c[4]).ends_with("_dt240") else ("_it40" if str(c[4]).ends_with("_it40") else "")
		var key: String = "%d%s" % [int(c[0]), suffix]
		if c[1] == 0.0:
			flat[key] = run
		var summary: Dictionary = _summarize(run, flat[key])
		summary.merge({"case": c[4], "speed": c[0], "height": c[1], "dt": c[2], "iterations": c[3], "approach_time": c[6], "digest": _digest(run)})
		results.append(summary)
		if c[5]:
			_write_csv("%s/%s.csv" % [out, c[4]], run)
		print(c[4], " done")
	var f := FileAccess.open(out + "/summary%s.json" % suffix_name, FileAccess.WRITE)
	f.store_string(JSON.stringify({"cases": results, "sampling": _sampling_audit()}, " "))
	f.close()
	_renderer.free()
	quit(0)


func _bump(layer, toe_z: float, height: float) -> void:
	for i in 2:
		var o = layer.add_object(Shape.Kind.RAMP, 0.0, toe_z - RAMP_LENGTH * (0.5 + i))
		o.size = Vector3(RAMP_WIDTH, height, RAMP_LENGTH)
		o.euler_deg = Vector3(0.0, 180.0 * i, 0.0)
		o.mu = layer._ground.mu
		layer.rebuild_object(o)


func _run(speed: float, height: float, dt: float, iterations: int, approach: float) -> Dictionary:
	var world = SimWorld.new()
	world.config.fixed_timestep = dt
	world.config.solver_iterations = iterations
	var bike = BikeBuilder.build(Prototype.config_with_patches(), world)
	var rider = RiderBuilder.build(bike)
	for body in world.bodies:
		body.linear_velocity = Vector3(0.0, 0.0, -speed)
	for pair in [[bike.front_wheel, bike.config.front_wheel_radius], [bike.rear_wheel, bike.config.rear_wheel_radius]]:
		pair[0].angular_velocity = (pair[0].orientation * Vector3.RIGHT) * (-speed / pair[1])
	var reader = Reader.new()
	var first = reader.read(bike, dt)
	var toe_z: float = first.front_contact.z - speed * approach
	_renderer.world = world
	var layer = SceneLayer.new()
	layer.attach(world, bike, _renderer)
	if height > 0.0:
		_bump(layer, toe_z, height)
	var patches: Dictionary = {"front": [], "rear": []}
	for rec in layer._pairs:
		if rec.wheel:
			patches["front" if rec.x.body == bike.front_wheel else "rear"].append(rec.slots[0])
	var ground: Dictionary = {"front": bike.front_wheel_contact, "rear": bike.rear_wheel_contact}
	var adapter = Adapter.new(bike, layer)
	_prepare(world, bike, rider, toe_z)
	var predictor = Predictor.new()
	var sampler = Sampler.new()

	var rows: Array = []
	var predictions: Array = []
	var last_vy: Dictionary = {}
	var state = first
	var steps: int = roundi(duration / dt)
	var stride: int = roundi(PREDICT_STRIDE / 120.0 / dt)
	for k in steps:
		if not world.step():
			break
		state = reader.read(bike, dt)
		var t: float = (k + 1) * dt
		var row: Dictionary = {"t": t}
		for wheel in ["front", "rear"]:
			var hub = bike.front_wheel if wheel == "front" else bike.rear_wheel
			row[wheel + "_hub_y"] = hub.position.y
			row[wheel + "_contact_z"] = state.front_contact.z if wheel == "front" else state.rear_contact.z
			var bump_load: float = 0.0
			for p in patches[wheel]:
				if p.enabled and p.is_touching():
					bump_load += p.normal_load()
			row[wheel + "_bump_load"] = bump_load
			row[wheel + "_load"] = bump_load + (ground[wheel].normal_load() if ground[wheel].is_touching() else 0.0)
		for n in ["pelvis", "torso", "head", "chassis"]:
			var body = bike.chassis if n == "chassis" else rider.bodies[n]
			var vy: float = body.linear_velocity.y
			row[n + "_ay"] = (vy - last_vy.get(n, vy)) / dt
			last_vy[n] = vy
		row["pelvis_rel_y"] = (bike.chassis.orientation.inverse() * (rider.bodies.pelvis.position - bike.chassis.position)).y
		for j in JOINTS:
			var actuator = rider.controller.actuators[j]
			row[j + "_err"] = actuator.error_magnitude
			if j in HINGES:
				row[j + "_angle"] = rider.joints[j].angle()
				row[j + "_rate"] = rider.joints[j].angle_rate()
			elif j.begins_with("hip"):
				var side: String = j.substr(4)
				row[j + "_angle"] = actuator.actual_angle
				row[j + "_rate"] = (rider.bodies["thigh_" + side].angular_velocity - rider.bodies.pelvis.angular_velocity).length()
		# Loads on the rider (N): grips, then sphere contacts, as forces on the rider's segments.
		var peg_vertical: float = 0.0
		var seat_vertical: float = 0.0
		var hand_vertical: float = 0.0
		var other_contacts: int = 0
		for side in ["right", "left"]:
			var s: String = side.substr(0, 1)
			var foot_grip = rider.foot_grips[side]
			var hand_grip = rider.grips[side]
			var foot_force: Vector3 = foot_grip.accumulated_impulse_on_b() / dt if foot_grip.gripped else Vector3.ZERO
			if hand_grip.gripped:
				hand_vertical += hand_grip.accumulated_impulse_on_b().y / dt
			row["hand_%s_force" % s] = hand_grip.last_force
			row["hand_%s_torque" % s] = hand_grip.last_torque
			for c in rider.contacts:
				if c.contact_active and c.collider_name == "peg_" + s:
					foot_force += (c.world_normal() * c.normal_impulse() + c.friction_impulse_world()) / dt
			row["peg_%s_load" % s] = foot_force.length()
			# Signed: > 0 the peg holds the rider up, < 0 the bilateral foot grip pulls him down.
			row["peg_%s_vertical" % s] = foot_force.y
			peg_vertical += foot_force.y
		for c in rider.contacts:
			if not c.contact_active or c.collider_name.begins_with("peg"):
				continue
			var force: Vector3 = (c.world_normal() * c.normal_impulse() + c.friction_impulse_world()) / dt
			if c.collider_name == "chassis" and c.segment_name == "pelvis":
				seat_vertical += force.y
			elif force.length() > 1.0:
				other_contacts += 1
		row["peg_vertical"] = peg_vertical
		row["seat_vertical"] = seat_vertical
		row["hand_vertical"] = hand_vertical
		var other_vertical: float = 0.0
		for c in rider.contacts:
			if c.contact_active and not c.collider_name.begins_with("peg") and not (c.collider_name == "chassis" and c.segment_name == "pelvis"):
				other_vertical += (c.world_normal() * c.normal_impulse() + c.friction_impulse_world()).y / dt
		row["other_vertical"] = other_vertical
		row["other_rider_contacts"] = other_contacts
		row["structure_contacts"] = layer.active_contact_count()
		var forward: Vector3 = bike.chassis.orientation * Vector3.FORWARD
		row["speed"] = Vector2(bike.chassis.linear_velocity.x, bike.chassis.linear_velocity.z).length()
		row["roll"] = state.lean
		row["pitch"] = asin(clampf(forward.y, -1.0, 1.0))
		row["yaw"] = atan2(-forward.x, -forward.z)
		row["x"] = bike.chassis.position.x
		row["hands"] = rider.hands_gripped()
		row["feet"] = rider.feet_attached()
		row["saturated"] = rider.controller.saturated_count
		_extra(row, rider, dt)
		rows.append(row)
		if audit_predictions and (k + 1) % stride == 0 and height > 0.0:
			var p = predictor.predict(state)
			var entry: Dictionary = {"t": t, "validity": p.validity}
			if p.is_usable():
				for wheel in ["front", "rear"]:
					var profile = sampler.sample(adapter, p.get(wheel))
					var found: float = -1.0
					var peak: float = 0.0
					var unknown: int = 0
					for i in profile.count:
						var point = profile.points[i]
						if not point.sample.has_surface():
							unknown += 1
							continue
						if point.sample.surface == 3:  # SurfaceSample.Surface.RAMP
							if found < 0.0:
								found = t + point.time
							peak = maxf(peak, point.sample.position.y)
					# Time at which the predicted contact reaches the toe plane, interpolated (independent of the sampled surface).
					var path = p.get(wheel)
					var toe_time: float = -1.0
					for i in range(1, path.count):
						if path.positions[i - 1].z > toe_z and path.positions[i].z <= toe_z:
							toe_time = t + lerpf(path.times[i - 1], path.times[i], (path.positions[i - 1].z - toe_z) / (path.positions[i - 1].z - path.positions[i].z))
							break
					entry[wheel] = {"toe_time": toe_time, "first_ramp_sample_time": found, "peak": peak, "spacing": profile.max_spacing,
						"unknown": unknown, "confidence_at_toe": p.confidence_at(toe_time - t) if toe_time >= 0.0 else 0.0}
			predictions.append(entry)
	var faults: Dictionary = {"numerical_fault": world.numerical_fault, "rejected_steps": world.rejected_step_count, "completed_steps": rows.size(),
		"expected_steps": steps, "actuator_faults": 0, "release_reasons": []}
	for a in rider.controller.actuators.values():
		faults.actuator_faults += a.fault_count
	for g in rider.grips.values() + rider.foot_grips.values():
		if not g.gripped:
			faults.release_reasons.append(g.release_reason)
	# Acceleration averaged over 50 ms (= velocity change / 50 ms): much less sensitive to step size than one-step differences.
	var half: int = roundi(0.025 / dt)
	for n in ["pelvis", "torso", "head", "chassis"]:
		for i in rows.size():
			var sum: float = 0.0
			var count: int = 0
			for j in range(maxi(i - half, 0), mini(i + half, rows.size())):
				sum += rows[j][n + "_ay"]
				count += 1
			rows[i][n + "_ay50"] = sum / count
	return {"rows": rows, "toe_z": toe_z, "height": height, "dt": dt, "predictions": predictions, "faults": faults}


func _stats(values: Array) -> Dictionary:
	if values.is_empty():
		return {}
	var sorted: Array = values.duplicate()
	sorted.sort()
	var sum: float = 0.0
	var squares: float = 0.0
	for v in values:
		sum += v
		squares += v * v
	var n: int = values.size()
	return {"min": sorted[0], "max": sorted[n - 1], "abs_peak": maxf(absf(sorted[0]), absf(sorted[n - 1])), "mean": sum / n, "rms": sqrt(squares / n),
		"p05": sorted[int(0.05 * (n - 1))], "p95": sorted[int(0.95 * (n - 1))]}


## Window: 0.2 s before the geometric arrival of the front contact at the toe until 1.0 s after the rear contact leaves the bump.
## The flat control run of the same speed and solver settings is read over the SAME time window.
func _summarize(run: Dictionary, flat: Dictionary) -> Dictionary:
	var rows: Array = run.rows
	var toe_z: float = run.toe_z
	var t_front: float = -1.0
	var t_rear_out: float = -1.0
	var contact: Dictionary = {}
	for row in rows:
		if t_front < 0.0 and row.front_contact_z <= toe_z:
			t_front = row.t
		if t_rear_out < 0.0 and row.rear_contact_z <= toe_z - 2.0 * RAMP_LENGTH:
			t_rear_out = row.t
		for wheel in ["front", "rear"]:
			if row[wheel + "_bump_load"] > 0.0:
				if not contact.has(wheel):
					contact[wheel] = {"first_t": row.t, "first_z": row[wheel + "_contact_z"]}
				contact[wheel].last_t = row.t
	# The flat run has its own toe plane at the same place, so its window times agree with the bump run's.
	var t0: float = t_front - 0.2
	var t1: float = t_rear_out + 1.0
	var out: Dictionary = {"window": [t0, t1], "toe_time_front": t_front, "bump_contact": contact, "faults": run.faults, "metrics": {}, "flat": {}}
	for key in rows[0].keys():
		if key == "t" or key.ends_with("_contact_z"):
			continue
		var a: Array = []
		var b: Array = []
		for i in rows.size():
			if rows[i].t >= t0 and rows[i].t <= t1:
				a.append(rows[i][key])
				b.append(flat.rows[i][key])
		out.metrics[key] = _stats(a)
		out.flat[key] = _stats(b)
	# Hub lift relative to the flat run: the effective bump the machine felt.
	for wheel in ["front", "rear"]:
		var lift: float = 0.0
		for i in rows.size():
			if rows[i].t >= t0 and rows[i].t <= t1:
				lift = maxf(lift, rows[i][wheel + "_hub_y"] - flat.rows[i][wheel + "_hub_y"])
		out[wheel + "_hub_lift"] = lift
	for wheel in ["front", "rear"]:
		var on_bump: int = 0
		var both: int = 0
		for row in rows:
			if row[wheel + "_bump_load"] > 0.0:
				on_bump += 1
				if row[wheel + "_load"] - row[wheel + "_bump_load"] > 0.0:
					both += 1
		out[wheel + "_bump_steps"] = on_bump
		out[wheel + "_bump_and_ground_steps"] = both
	# Rider vertical force balance over the whole second before the bump (mean should be the rider's weight).
	var support: Array = []
	for row in rows:
		if row.t >= t_front - 1.2 and row.t < t_front - 0.2:
			support.append(row.peg_vertical + row.seat_vertical + row.hand_vertical + row.other_vertical)
	out["pre_bump_support_mean_N"] = _stats(support).get("mean", 0.0)
	out["predictions"] = _prediction_errors(run.predictions, contact)
	return out


## Prediction error against the measured first bump contact, by lead time.
func _prediction_errors(predictions: Array, contact: Dictionary) -> Dictionary:
	var out: Dictionary = {}
	for wheel in ["front", "rear"]:
		if not contact.has(wheel):
			continue
		var actual: float = contact[wheel].first_t
		var list: Array = []
		for p in predictions:
			if not p.has(wheel) or p.t >= actual:
				continue
			var w: Dictionary = p[wheel]
			list.append({"lead": actual - p.t, "toe_time_error": w.toe_time - actual if w.toe_time >= 0.0 else null,
				"detected": w.first_ramp_sample_time >= 0.0,
				"sample_time_error": w.first_ramp_sample_time - actual if w.first_ramp_sample_time >= 0.0 else null,
				"peak": w.peak, "spacing": w.spacing, "unknown": w.unknown, "confidence": w.confidence_at_toe})
		out[wheel] = list
	return out


## Pure geometry: a straight constant-speed preview as the predictor lays it out (min 0.25 m, 64 points, 2 s or >= 5 m, max 60 m) over the
## 0.5 m long bump, at 200 sampling phases. Returns how often any sample lands on it and the sampled peak as a fraction of its height.
func _sampling_audit() -> Array:
	var out: Array = []
	for speed in [5.0, 8.0, 12.0, 20.0, 30.0]:
		var length: float = minf(speed * maxf(2.0, minf(5.0 / speed, 4.0)), 60.0)
		var spacing: float = length / clampi(ceili(length / 0.25), 1, 63)
		var hit: int = 0
		var peaks: Array = []
		for phase in 200:
			var best: float = -1.0
			var x: float = spacing * phase / 200.0
			while x <= 2.0 * RAMP_LENGTH:
				best = maxf(best, 1.0 - absf(x - RAMP_LENGTH) / RAMP_LENGTH)
				x += spacing
			if best >= 0.0:
				hit += 1
			peaks.append(maxf(best, 0.0))
		out.append({"speed": speed, "spacing": spacing, "detection_fraction": hit / 200.0, "peak_fraction": _stats(peaks)})
	return out


func _digest(run: Dictionary) -> String:
	return JSON.stringify(run.rows).sha256_text()


func _write_csv(path: String, run: Dictionary) -> void:
	var f := FileAccess.open(path, FileAccess.WRITE)
	var keys: Array = run.rows[0].keys()
	f.store_line(",".join(PackedStringArray(keys)))
	for row in run.rows:
		var values := PackedStringArray()
		for k in keys:
			values.append(String.num(row[k], 5))
		f.store_line(",".join(values))
	f.close()
