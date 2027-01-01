extends SceneTree
## Characterization (tool): raw drive forecast against measured acceleration.
const Run = preload("res://Tests/girc_longitudinal/run.gd")


func _initialize() -> void:
	for arg in OS.get_cmdline_user_args():
		var a: PackedStringArray = arg.split(",")
		var gear: int = int(a[0])
		var rig = Run.Rig.new(float(a[2]), gear)
		var source = Run.Source.install(rig.rider)
		source.set_mode(Run.Source.Mode.GIRC_LIVE)
		source.neutral_posture = true
		source.set_steering_mode(Run.Source.SteeringMode.LIVE)
		var throttle := 0.0
		var v0 := 0.0
		var raw := 0.0
		for i in 240:
			throttle = minf(float(a[1]), throttle + 2.5 / 120.0) if i >= 60 else 0.0
			rig.bike.controls.set_inputs(throttle, 0.0, 0.0)
			rig.world.step()
			var v: float = rig.bike.chassis.linear_velocity.dot(rig.bike.chassis.orientation * Vector3.FORWARD)
			if i == 150:
				v0 = v
			if i >= 150:
				var d = rig.bike.controls.drivetrain
				var intent = Run.Source.Intent.new().read(rig.bike, rig.world.simulation_time)
				raw += Run.Source.Anticipator.new()._drive_accel(intent.throttle_delivered, rig.bike, 270.0, INF) / 90.0
		var v1: float = rig.bike.chassis.linear_velocity.dot(rig.bike.chassis.orientation * Vector3.FORWARD)
		var measured: float = (v1 - v0) / (89.0 / 120.0)
		print("gear %d throttle %.2f from %4.0f: forecast %6.2f measured %6.2f ratio %.2f" % [gear, float(a[1]), float(a[2]), raw, measured, measured / raw])
	quit()
