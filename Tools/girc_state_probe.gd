extends SceneTree
## Read-only measurement of GIRC Stage 1 on the prototype motorcycle and rider: load, acceleration jitter and cost.
##   godot --headless --path . --script res://Tools/girc_state_probe.gd

const Estimator = preload("res://Simulation/Rider/girc/motorcycle_state_estimator.gd")
const Load = preload("res://Simulation/Rider/girc/gravito_inertial_load_estimator.gd")
const Prototype = preload("res://Simulation/Motorcycle/motorcycle_prototype.gd")
const Builder = preload("res://Simulation/Motorcycle/motorcycle_builder.gd")
const RiderBuilder = preload("res://Simulation/Rider/rider_builder.gd")
const SimWorld = preload("res://Simulation/Core/sim_world.gd")


func _initialize() -> void:
	for tau in [0.0, 0.03]:
		print("--- accel_filter_tau = %.3f s (t = 0.5..2.0 s) ---" % tau)
		_run("parked", 0.0, 0.0, 0.0, tau)
		_run("brake at rest", 0.0, 0.0, 1.0, tau)
		_run("coast 15 m/s", 15.0, 0.0, 0.0, tau)
		_run("throttle 0.6 15 m/s", 15.0, 0.6, 0.0, tau)
		_run("brake 0.3 15 m/s", 15.0, 0.0, 0.3, tau)
		_run("brake 0.8 15 m/s", 15.0, 0.0, 0.8, tau)
	quit(0)


func _run(label: String, speed: float, throttle: float, brake: float, tau: float) -> void:
	var world = SimWorld.new()
	var bike = Builder.build(Prototype.config_with_patches(), world)
	var rider = RiderBuilder.build(bike)
	for body in world.bodies:
		if not body.is_static():
			body.linear_velocity = Vector3(0, 0, -speed)
	for wheel in [[bike.front_wheel, bike.config.front_wheel_radius], [bike.rear_wheel, bike.config.rear_wheel_radius]]:
		wheel[0].angular_velocity = Vector3.LEFT * (speed / wheel[1])
	if bike.controls != null:
		bike.controls.set_inputs(throttle, brake, 0.0)
		if throttle > 0.0:
			bike.controls.set_gear(2)
	var e = Estimator.new()
	e.accel_filter_tau = tau
	var l = Load.new()
	var n := 0
	var sum := Vector3.ZERO
	var sq := Vector3.ZERO
	var jump := 0.0
	var last := NAN
	var pitch := 0.0
	var kinematic := 0.0
	var vstep := 0.0
	var lastv := NAN
	var t_state := 0
	var t_load := 0
	var costs: Array = []
	for i in 240:
		world.step()
		var t0 := Time.get_ticks_usec()
		var s = e.read(bike, rider)
		var t1 := Time.get_ticks_usec()
		l.update_rider_points(bike, rider)
		l.estimate(s)
		var t2 := Time.get_ticks_usec()
		t_state += t1 - t0
		t_load += t2 - t1
		costs.append(t2 - t0)
		if i >= 60 and l.valid:
			var v := Vector3(l.longitudinal, l.lateral, l.vertical)
			sum += v
			sq += v * v
			if not is_nan(last):
				jump = maxf(jump, absf(l.longitudinal - last))
			last = l.longitudinal
			pitch += s.pitch
			kinematic += -s.linear_accel.z
			if not is_nan(lastv):
				vstep = maxf(vstep, absf(l.vertical - lastv))
			lastv = l.vertical
			n += 1
	costs.sort()
	var mean := sum / n
	var sd := (sq / n - mean * mean).abs()
	print("%-20s speed %5.2f  long %6.2f sd %.2f step %.2f | lat %5.2f sd %.2f | vert %5.2f sd %.2f | us state %d load %d p99 %d | pitch %.2f deg, fwd accel %.2f, vert step %.2f" % [
		label, e.state.forward_speed, mean.x, sqrt(sd.x), jump, mean.y, sqrt(sd.y), mean.z, sqrt(sd.z),
		t_state / 240, t_load / 240, costs[237], rad_to_deg(pitch / n), kinematic / n, vstep])
