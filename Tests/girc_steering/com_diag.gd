extends SceneTree
## Section 4 diagnostic (tool): GIRC posture only, held motorcycle. Desired / planned (target pose) / actual rider COM.
const Rig = preload("res://Tests/prediction_rig.gd")
const Hold = preload("res://Tests/muscle_rig.gd")
const Source = preload("res://Simulation/Rider/girc/rider_pose_source.gd")
const State = preload("res://Simulation/Rider/girc/rider_dynamic_state.gd")
const TaskSet = preload("res://Simulation/Rider/girc/rider_task_set.gd")


func _sequence(label: String, phases: Array, release_at: int = -1) -> void:
	var rig = Rig.new(0.0)
	Hold.hold_motorcycle(rig.world, rig.bike, rig.rider.controller)
	var source = Source.install(rig.rider)
	source.set_mode(Source.Mode.GIRC_LIVE)
	var want := {"v": Vector3.ZERO, "brace": 0.0}
	source.scripted = func() -> Array:
		var s := State.new()
		s.time = rig.world.simulation_time
		s.put("orientation", Quaternion.IDENTITY)
		s.put("roll", 0.0)
		s.put("forward_speed", 20.0)
		s.put("steering_angle", rig.bike.steering_joint.angle())
		for f in ["grip_held_left", "grip_held_right", "peg_held_left", "peg_held_right", "front_contact", "rear_contact"]:
			s.put(f, true)
		for side in ["left", "right"]:
			s.put("grip_held_" + side, rig.rider.grips[side].gripped)
		var t = TaskSet.new()
		t.timestamp = s.time
		t.state_validity = true
		t.balance = {"valid": true, "confidence": 1.0, "desired_com_displacement": want.v}
		t.bracing = {"trunk_demand": want.brace, "leg_support_demand": want.brace}
		t.posture = {"tuck": 0.0, "crouch": 0.0}
		t.event_readiness = {}
		return [s, t]
	for i in 240:
		rig.world.step()
	var base: Vector3 = source.rider_com_chassis()
	print("== ", label)
	var step := 0
	for phase in phases:
		want.v = phase[1]
		want.brace = phase[2]
		var sat := {}
		for i in 360:
			if step == release_at:
				rig.rider.grips["right"].release("test")
			step += 1
			rig.world.step()
			for n in rig.rider.controller.actuators:
				if rig.rider.controller.actuators[n].saturated:
					sat[n] = sat.get(n, 0) + 1
		var actual: Vector3 = source.rider_com_chassis() - base
		var planned: Vector3 = source.generator.planned_com_shift
		var errors := ""
		for n in ["lumbar", "hip_r", "hip_l", "elbow_r", "elbow_l"]:
			var a = rig.rider.controller.actuators[n]
			a.measure()
			errors += " %s %.3f" % [n, a.error_magnitude]
		print("%-8s want x %+.3f z %+.3f | planned %+.4f %+.4f | actual %+.4f %+.4f | reach %.3f | err%s | sat %s" % [
			phase[0], want.v.x, want.v.z, planned.x, planned.z, actual.x, actual.z, source.generator.target.max_reach_error, errors, sat])


func _initialize() -> void:
	var zero := Vector3.ZERO
	var l := Vector3(-0.06, 0, 0)
	var r := Vector3(0.06, 0, 0)
	_sequence("left first", [["left", l, 0.0], ["neutral", zero, 0.0], ["right", r, 0.0], ["neutral", zero, 0.0]])
	_sequence("right first", [["right", r, 0.0], ["neutral", zero, 0.0], ["left", l, 0.0], ["neutral", zero, 0.0]])
	_sequence("rearward, braced", [["rear", Vector3(0, 0, 0.06), 1.0], ["neutral", zero, 0.0], ["forward", Vector3(0, 0, -0.06), 1.0]])
	_sequence("right grip released", [["neutral", zero, 0.0], ["rear", Vector3(0, 0, 0.06), 1.0]], 1)
	quit()
