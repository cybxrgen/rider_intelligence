extends SceneTree
## Per-component cost of the shadow pipeline on the one-bump scenario (headless; viewer refresh without drawing).
const Rig = preload("res://Tests/girc_bump_rig.gd")
const Tap = preload("res://Simulation/Debug/girc_tap.gd")
const View = preload("res://Simulation/Debug/girc_view.gd")


func _initialize() -> void:
	var rig = Rig.new(8.0, 2.5, true, false)
	var tap = Tap.new(rig.bike, rig.rider)
	tap.observer.attach_environment(rig.adapter)
	rig.world.add_force_provider(tap)
	var view = View.new()
	view.source = func(): return tap
	view.toggle_record()
	var costs: Dictionary = {"state_load": [], "prediction": [], "planning": [], "environment (10 Hz updates)": [],
		"recording (20 Hz samples)": [], "viewer refresh (10 Hz)": []}
	for i in 600:
		rig.bike.controls.set_inputs(0.12, 0.0, 0.0)
		rig.world.step()
		if i == 0:
			continue
		for key in ["state_load", "prediction", "planning"]:
			costs[key].append(tap.observer.cost_us[key])
		if tap.observer.cost_us.environment > 0:
			costs["environment (10 Hz updates)"].append(tap.observer.cost_us.environment)
		if tap.record_us > 0:
			costs["recording (20 Hz samples)"].append(tap.record_us)
		if i % 12 == 0:
			view.refresh()
			costs["viewer refresh (10 Hz)"].append(view.refresh_us)
	var csv := "component,n,median_us,p95_us,p99_us,max_us\n"
	for key in costs:
		var v: Array = costs[key]
		v.sort()
		csv += "%s,%d,%d,%d,%d,%d\n" % [key, v.size(), v[v.size() / 2], v[int(0.95 * (v.size() - 1))], v[int(0.99 * (v.size() - 1))], v.back()]
	print(csv)
	FileAccess.open("res://Tests/girc_planner/performance.csv", FileAccess.WRITE).store_string(csv)
	view.free()
	quit(0)
