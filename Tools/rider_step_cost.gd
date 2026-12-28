extends "res://Tools/rider_bump_baseline.gd"
## Stage 3B-b.2: wall-clock cost of world.step() alone (no logging) in the unchanged bump scenario.
## Usage: godot --headless --path . --script res://Tools/rider_step_cost.gd -- --out=<file.json> --hz=120 --speed=5 --iterations=10,160

var _world
var _rider


func _prepare(world, _bike, rider, _toe_z: float) -> void:
	_world = world
	_rider = rider


func _initialize() -> void:
	var args: Dictionary = {}
	for a in OS.get_cmdline_user_args():
		var parts: PackedStringArray = a.trim_prefix("--").split("=")
		args[parts[0]] = parts[1]
	_renderer = Renderer.new()
	audit_predictions = false
	duration = 0.0  # build the scenario with the baseline's own code, then step it here
	var hz: int = int(args.hz)
	var out: Array = []
	for text in args.iterations.split(","):
		_run(float(args.speed), 0.05, 1.0 / hz, int(text), APPROACH_TIME)
		var steps: int = roundi(5.5 * hz)
		var micros: Array = []
		for k in steps:
			var before: int = Time.get_ticks_usec()
			if not _world.step():
				break
			micros.append(Time.get_ticks_usec() - before)
		var torso: Vector3 = _rider.bodies.torso.position
		micros.sort()
		out.append({"speed": int(args.speed), "hz": hz, "iterations": int(text), "steps": micros.size(), "expected_steps": steps,
			"median_ms": micros[micros.size() / 2] / 1000.0, "p95_ms": micros[int(0.95 * (micros.size() - 1))] / 1000.0,
			"final_torso": [torso.x, torso.y, torso.z], "hinge_limits": _hinge_limits()})
		print(out[-1])
	var f := FileAccess.open(args.out, FileAccess.WRITE)
	f.store_string(JSON.stringify(out, " "))
	f.close()
	_renderer.free()
	quit(0)


func _hinge_limits() -> Dictionary:
	var out: Dictionary = {}
	for j in HINGES:
		out[j] = [_rider.joints[j].lower_limit, _rider.joints[j].upper_limit]
	return out
