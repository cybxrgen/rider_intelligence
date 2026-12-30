extends SceneTree
## Bump-entry timing against the phase between physics steps and the 10 Hz environment sampling. Real adapter + estimator.
## Signed error = predicted FRONT entry time - measured, for every observation with 0 < lead <= 1.0 s.
##  "gate"  measured = end of the first step in which the front tyre reports is_touching() on a ramp (the accepted definition).
##  "pose"  measured = the START of that step: is_touching() is decided in prepare() from the start-of-step pose. Reported
##          for attribution only; the 40 ms gate is not moved.
##   godot --headless --path . --script res://Tools/girc_bump_timing.gd

const Rig = preload("res://Tests/girc_bump_rig.gd")


func _initialize() -> void:
	var csv := "speed,phase,observations,min_agreeing,max_agreeing,gate_min_ms,gate_max_ms,gate_worst_ms,pose_worst_ms,identities,front_is_first\n"
	for speed in [5.0, 8.0, 12.0]:
		var worst := 0.0
		var worst_pose := 0.0
		var failing := 0
		for phase in 12:
			var rig = Rig.new(speed)
			rig.observer.environment_phase = phase
			var seen: Array = []
			var ids: Dictionary = {}
			var front_first := true
			while rig.world.simulation_time < 3.4 and not rig.first_load.has("front"):
				var tasks = rig.step()
				for ev in rig.observer.prediction.events:
					ids[ev.id] = true
					if ev.age < 1.0e-9 and ev.known:
						var e = rig.observer.encounters.events.filter(func(x): return x.id == ev.id)[0]
						front_first = front_first and e.front.present and e.first_entry() == e.front.entry_time
						seen.append([tasks.timestamp, e.front.entry_time, ev.observations])
			var load_time: float = rig.first_load.get("front", NAN)
			var dt: float = rig.world.config.fixed_timestep
			var errors: Array = []
			var pose: Array = []
			var counts: Array = []
			for o in seen:
				var lead: float = load_time - o[0]
				if lead > 0.0 and lead <= 1.0:
					errors.append((o[1] - load_time) * 1000.0)
					pose.append((o[1] - (load_time - dt)) * 1000.0)
					counts.append(o[2])
			var g: float = maxf(absf(errors.min()), absf(errors.max()))
			var p: float = maxf(absf(pose.min()), absf(pose.max()))
			worst = maxf(worst, g)
			worst_pose = maxf(worst_pose, p)
			failing += 1 if g > 40.0 else 0
			csv += "%d,%d,%d,%d,%d,%.2f,%.2f,%.2f,%.2f,%d,%s\n" % [speed, phase, errors.size(), counts.min(), counts.max(),
				errors.min(), errors.max(), g, p, ids.size(), front_first]
			rig.free_nodes()
		print("v=%d: worst gate %.2f ms, %d of 12 phases over 40 ms; worst pose-time %.2f ms" % [speed, worst, failing, worst_pose])
	FileAccess.open("res://Tests/girc_planner/bump_timing_phases.csv", FileAccess.WRITE).store_string(csv)
	print(csv)
	quit(0)
