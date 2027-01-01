extends SceneTree
## Characterization (tool): straight-line braking of the free prototype, rider holding it upright. Args: front,rear[,speed] ...
const Rig = preload("res://Tests/prediction_rig.gd")
const Source = preload("res://Simulation/Rider/girc/rider_pose_source.gd")


func _initialize() -> void:
	for arg in OS.get_cmdline_user_args():
		var a: PackedStringArray = arg.split(",")
		var rig = Rig.new(float(a[2]) if a.size() > 2 else 25.0)
		var source = Source.install(rig.rider)
		source.set_mode(Source.Mode.GIRC_LIVE)
		source.neutral_posture = true
		source.set_steering_mode(Source.SteeringMode.LIVE)
		var front: float = float(a[0])
		var rear: float = float(a[1])
		var s = rig.bike.controls.spec
		s.max_front_brake_torque = front
		s.max_rear_brake_torque = rear
		var sum := 0.0
		var n := 0
		var tf := 0.0
		var tr := 0.0
		var peak := 0.0
		var last_v := 0.0
		var min_pitch := 0.0
		var fault := false
		for i in 360:
			rig.bike.controls.set_inputs(0.0, 1.0 if i >= 120 else 0.0, 0.0)
			if not rig.world.step():
				fault = true
				break
			var v: float = rig.bike.chassis.linear_velocity.dot(rig.bike.chassis.orientation * Vector3.FORWARD)
			var up: Vector3 = rig.bike.chassis.orientation.inverse() * Vector3.UP
			min_pitch = minf(min_pitch, asin(clampf((rig.bike.chassis.orientation * Vector3.FORWARD).y, -1.0, 1.0)))
			# 0.5 to 1.5 s after the request
			if i >= 180 and i < 300:
				if i == 180:
					last_v = v
				n += 1
				tf += rig.bike.controls.last_front_brake_torque
				tr += rig.bike.controls.last_rear_brake_torque
				if i == 299:
					sum = (last_v - v) / (119.0 / 120.0)
		var mass := 0.0
		for b in rig.world.bodies:
			if b.mass > 0.0 and b.mass < 1.0e6:
				mass += b.mass
		print("front %4.0f rear %4.0f | decel %6.3f | torque F %6.1f R %6.1f | ideal(T/r/m) %6.3f | min pitch %.3f mass %.1f%s" % [front, rear, sum, tf / maxi(n, 1), tr / maxi(n, 1), (front / 0.31 + rear / 0.32) / mass, min_pitch, mass, " FAULT" if fault else ""])
	quit()
