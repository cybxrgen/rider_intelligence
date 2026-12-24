extends SceneTree
## Wrist / grip diagnosis of the active rider (M3 Stage 2.1, Fix D). Reproduces the measurements quoted in Documentation/PROJECT_STATE.md.
##
##   godot --headless --path <project_dir> --script res://Tools/rider_wrist_diag.gd
##
## Four runs of the neutral posture on the free prototype motorcycle (2.4 s, before it topples), identical except for the wrist actuator settings:
##   default            the shipped configuration
##   wrist actuator off kp = kd = 0 on both wrists (what the arm does on its own)
##   wrist kp/kd/torque x4   the configured gains times four: the inertia clamp (stability_scale 1) leaves the effective gains where they were
##   ... and scale 8    the same gains with the clamp relaxed 8x: the wrist saturates and the rider drifts
## Reported per run: peak wrist error, swing / twist of the wrist ball joint, effective gains, torque saturation, peak grip force, the elbow and
## shoulder errors, and "ratio" = wrist swing / elbow error over t > 1.2 s (the geometric amplification of arm posture into wrist angle).

const SimWorld = preload("res://Simulation/Core/sim_world.gd")
const MotorcyclePrototype = preload("res://Simulation/Motorcycle/motorcycle_prototype.gd")
const MotorcycleBuilder = preload("res://Simulation/Motorcycle/motorcycle_builder.gd")
const RiderBuilder = preload("res://Simulation/Rider/rider_builder.gd")
const RiderSpec = preload("res://Simulation/Rider/rider_spec.gd")
const RiderActuatorConfig = preload("res://Simulation/Rider/rider_actuator_config.gd")


func _init() -> void:
	_run("default", func(_c): pass)
	_run("wrist actuator off", func(c): c.overrides["wrist_r"] = {"kp": 0.0, "kd": 0.0}; c.overrides["wrist_l"] = {"kp": 0.0, "kd": 0.0})
	_run("wrist kp/kd/torque x4", func(c): c.regions["wrist"]["kp"] = 32.0; c.regions["wrist"]["kd"] = 2.4; c.regions["wrist"]["max_torque"] = 32.0)
	_run("... and stability_scale 8", func(c): c.regions["wrist"]["kp"] = 32.0; c.regions["wrist"]["kd"] = 2.4; c.regions["wrist"]["max_torque"] = 32.0; c.regions["wrist"]["stability_scale"] = 8.0)
	quit()


func _run(label: String, mutate: Callable) -> void:
	var world: SimWorld = SimWorld.new()
	var bike = MotorcycleBuilder.build(MotorcyclePrototype.config_with_patches(), world)
	var config = RiderActuatorConfig.new()
	mutate.call(config)
	var spec: RiderSpec = RiderSpec.new()
	spec.actuator_config = config
	var rider = RiderBuilder.build(bike, spec)
	var controller = rider.controller
	var wrist_peak: float = 0.0
	var swing_peak: float = 0.0
	var twist_peak: float = 0.0
	var grip_peak: float = 0.0
	var saturated_steps: int = 0
	var elbow_peak: float = 0.0
	var shoulder_peak: float = 0.0
	var torque_peak: float = 0.0
	var ratio_min: float = INF
	var ratio_max: float = 0.0
	for i in 288:
		world.step()
		var wrist = controller.actuators["wrist_r"]
		var elbow = controller.actuators["elbow_r"]
		var shoulder = controller.actuators["shoulder_r"]
		for a in [wrist, elbow, shoulder]:
			a.measure()
		wrist_peak = maxf(wrist_peak, wrist.error_magnitude)
		swing_peak = maxf(swing_peak, rider.joints["wrist_r"].swing_angle())
		twist_peak = maxf(twist_peak, absf(rider.joints["wrist_r"].twist_angle()))
		grip_peak = maxf(grip_peak, maxf(rider.grips["right"].last_force, rider.grips["left"].last_force))
		saturated_steps += 1 if wrist.saturated else 0
		torque_peak = maxf(torque_peak, absf(wrist.torque_magnitude))
		elbow_peak = maxf(elbow_peak, elbow.error_magnitude)
		shoulder_peak = maxf(shoulder_peak, shoulder.error_magnitude)
		if i >= 144 and elbow.error_magnitude > 0.05:
			var ratio: float = rider.joints["wrist_r"].swing_angle() / elbow.error_magnitude
			ratio_min = minf(ratio_min, ratio)
			ratio_max = maxf(ratio_max, ratio)
	var w = controller.actuators["wrist_r"]
	print("%-26s wrist err peak %.3f | swing %.3f twist %.3f (cone %.2f, twist limit %.2f) | torque peak %.2f of %.1f N m, saturated %d steps | gains cfg %.1f/%.2f -> effective %.2f/%.3f | grip peak %.0f N, hands gripped %d | elbow err %.3f shoulder err %.3f | ratio %s"
			% [label, wrist_peak, swing_peak, twist_peak, rider.joints["wrist_r"].cone_half_angle, rider.joints["wrist_r"].twist_half_angle, torque_peak, w.max_torque, saturated_steps,
			w.kp, w.kd, w.effective_kp, w.effective_kd, grip_peak, rider.hands_gripped(), elbow_peak, shoulder_peak, ("%.2f to %.2f" % [ratio_min, ratio_max]) if ratio_max > 0.0 else "n/a"])
