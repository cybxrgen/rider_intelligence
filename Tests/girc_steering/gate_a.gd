extends SceneTree
## Gate A (tool, not a test): arm-target bar offset -> measured steering-axis moment on a held motorcycle.
const Rig = preload("res://Tests/prediction_rig.gd")
const Hold = preload("res://Tests/muscle_rig.gd")
const Generator = preload("res://Simulation/Rider/girc/girc_pose_generator.gd")
const State = preload("res://Simulation/Rider/girc/rider_dynamic_state.gd")
const Estimator = preload("res://Simulation/Rider/girc/motorcycle_state_estimator.gd")
const DT: float = 1.0 / 120.0
const ARMS = Generator.ARM_JOINTS


func _run(offset: float, release: Array = [], bar: float = 0.0) -> Dictionary:
	var rig = Rig.new(0.0)
	Hold.hold_motorcycle(rig.world, rig.bike, rig.rider.controller)
	var g := Generator.new()
	g.setup(rig.rider)
	var st := State.new()
	st.time = 0.0
	st.put("orientation", Quaternion.IDENTITY)
	st.put("steering_angle", rig.bike.steering_joint.angle())
	st.put("forward_speed", 15.0)
	for f in ["grip_held_left", "grip_held_right", "peg_held_left", "peg_held_right", "front_contact", "rear_contact"]:
		st.put(f, true)
	for side in release:
		rig.rider.grips[side].release("test")
		st.put("grip_held_" + side, false)
	var cmd := {"shift": 0.0}
	rig.rider.controller.target_generator = func(controller, dt: float) -> void:
		g.compute(st, null, 0.0, {}, dt)
		var joints: Dictionary = g.target.joints.duplicate()
		joints.merge(g.arm_solution(cmd.shift), true)
		for n in joints:
			controller.pose.set_continuous_target(n, joints[n], null, true)
	var sum := {"total": 0.0, "right": 0.0, "left": 0.0, "force_r": 0.0, "force_l": 0.0, "sq": 0.0, "n": 0}
	var saturated := {}
	for n in ARMS:
		saturated[n] = 0
	var steps: int = 480
	for i in steps:
		# settle 1 s, then ramp the offset over 0.25 s
		cmd.shift = offset * clampf((i - 120) / 30.0, 0.0, 1.0)
		if not rig.world.step():
			return {"fault": true}
		if i < steps - 120:
			continue
		var pivot: Vector3 = rig.bike.steering_joint.world_anchor_a()
		var axis: Vector3 = rig.bike.steering_joint.world_axis_a()
		var total: float = 0.0
		for side in ["right", "left"]:
			var grip = rig.rider.grips[side]
			if grip.gripped:
				var t: float = Estimator.grip_torque_on_bar(grip, DT, pivot, axis)
				sum[side] += t
				sum["force_" + side[0]] += grip.last_force
				total += t
		sum.total += total
		sum.sq += total * total
		sum.n += 1
		for n in ARMS:
			saturated[n] += 1 if rig.rider.controller.actuators[n].saturated else 0
	for k in ["total", "right", "left", "force_r", "force_l"]:
		sum[k] /= sum.n
	sum["std"] = sqrt(maxf(sum.sq / sum.n - sum.total * sum.total, 0.0))
	sum["sat"] = saturated
	sum["held"] = rig.rider.hands_gripped()
	return sum


func _line(label: String, r: Dictionary) -> void:
	if r.has("fault"):
		print(label, " FAULT")
		return
	var sat := ""
	for n in r.sat:
		if r.sat[n] > 0:
			sat += " %s:%d" % [n, r.sat[n]]
	print("%-22s tau %8.3f (R %8.3f L %8.3f) std %.3f F %5.1f/%5.1f held %s sat[%s]" % [label, r.total, r.right, r.left, r.std, r.force_r, r.force_l, r.held, sat])


func _initialize() -> void:
	for off in [0.0, 0.01, -0.01, 0.025, -0.025, 0.05, -0.05, 0.1, -0.1, 0.15, -0.15, 0.25, -0.25]:
		_line("offset %+.3f" % off, _run(off))
	for off in [0.0, 0.05, -0.05]:
		_line("no right hand %+.2f" % off, _run(off, ["right"]))
		_line("no hands %+.2f" % off, _run(off, ["right", "left"]))
	_line("repeat +0.05", _run(0.05))
	quit()
