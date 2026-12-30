extends SceneTree
## GIRC pose validation (scripted, headless; not a manual ride).
##   godot --headless --path . --script res://Tools/girc_pose_validation.gd -- --part=isolated|bike [--out=<dir>] [--left-first] [--handover]
## isolated: live rider on a HELD motorcycle with scripted snapshots.
## bike: LEGACY and GIRC_LIVE from identical initial conditions and driver inputs; one CSV per run with --out.

const Rig = preload("res://Tests/prediction_rig.gd")
const MuscleRig = preload("res://Tests/muscle_rig.gd")
const Source = preload("res://Simulation/Rider/girc/rider_pose_source.gd")
const Observer = preload("res://Simulation/Rider/girc/girc_shadow_observer.gd")
const State = preload("res://Simulation/Rider/girc/rider_dynamic_state.gd")
const TaskSet = preload("res://Simulation/Rider/girc/rider_task_set.gd")
const DT: float = 1.0 / 120.0

var out_dir: String = ""


func _initialize() -> void:
	var part := "isolated"
	for arg in OS.get_cmdline_user_args():
		if arg.begins_with("--part="):
			part = arg.substr(7)
		if arg.begins_with("--out="):
			out_dir = arg.substr(6)
			DirAccess.make_dir_recursive_absolute(out_dir)
	if part == "isolated":
		_isolated()
	else:
		_bike()
	quit()


# ---- Isolated rider ----

func _isolated() -> void:
	var rig = Rig.new(0.0)
	MuscleRig.hold_motorcycle(rig.world, rig.bike, rig.rider.controller)
	var source = Source.install(rig.rider)
	source.set_mode(Source.Mode.GIRC_LIVE)
	source.use_intent = false
	# name, com_x, com_z, brace, tuck, invalid. 3 s each.
	var phases: Array = [["neutral", 0, 0, 0, 0, false], ["braking", 0, 0.08, 1, 0, false], ["driving", 0, -0.04, 0.5, 0, false],
		["right", 0.06, 0, 0, 0, false], ["left", -0.06, 0, 0, 0, false], ["tuck", 0, 0, 0, 1, false],
		["invalid", 0.06, 0.08, 1, 1, true], ["release_r", 0, 0.06, 1, 0, false], ["recover", 0, 0, 0, 0, false]]
	if OS.get_cmdline_user_args().has("--left-first"):
		var right: Array = phases[3]
		phases[3] = phases[4]
		phases[4] = right
	var holder: Array = [phases[0]]
	source.scripted = func() -> Array:
		var current: Array = holder[0]
		if current[5]:
			return [null, null]
		var now: float = rig.world.simulation_time
		var s := State.new()
		s.time = now
		s.put("orientation", rig.bike.chassis.orientation)
		s.put("roll", 0.0)
		s.put("forward_speed", 20.0)
		s.put("steering_angle", rig.bike.steering_joint.angle())
		for side in ["right", "left"]:
			s.put("grip_held_" + side, rig.rider.grips[side].gripped)
			s.put("peg_held_" + side, rig.rider.foot_grips[side].gripped)
		s.put("front_contact", true)
		s.put("rear_contact", true)
		var t = TaskSet.new()
		t.timestamp = now
		t.state_validity = true
		t.balance = {"valid": true, "confidence": 1.0, "desired_com_displacement": Vector3(current[1], 0.0, current[2])}
		t.bracing = {"trunk_demand": current[3], "leg_support_demand": current[3]}
		t.posture = {"tuck": current[4], "crouch": 0.0}
		t.event_readiness = {}
		return [s, t]
	var neutral_com := Vector3.ZERO
	print("phase     planned_com(x,z)  actual_com(x,z)  max_err  sat_steps  late_joint_speed  grips")
	for phase in phases:
		holder[0] = phase
		if phase[0] == "release_r":
			rig.rider.grips.right.release()
		var worst := 0.0
		var saturated := 0
		var late := 0.0
		for i in 360:
			rig.world.step()
			worst = maxf(worst, rig.rider.controller.max_error)
			saturated += 1 if rig.rider.controller.saturated_count > 0 else 0
			if i >= 300:
				for joint in rig.rider.joints.values():
					late = maxf(late, (joint.body_b.angular_velocity - joint.body_a.angular_velocity).length())
		var com: Vector3 = source.rider_com_chassis()
		if phase[0] == "neutral":
			neutral_com = com
		var d: Vector3 = com - neutral_com
		var p: Vector3 = source.generator.planned_com_shift
		print("%-9s %+.3f %+.3f     %+.3f %+.3f    %.3f    %4d       %.3f             %d" % [phase[0], p.x, p.z, d.x, d.z, worst, saturated, late,
			int(rig.rider.grips.right.gripped) + int(rig.rider.grips.left.gripped)])


# ---- Motorcycle ----

static func _c(throttle: float, brake: float, steering: float) -> Callable:
	return func(_t: float) -> Array: return [throttle, brake, steering]


func _bike() -> void:
	var turn := func(dir: float) -> Callable:
		return func(t: float) -> Array: return [0.0, 0.0, 0.4 * dir if t > 0.5 and t < 3.0 else 0.0]
	# name, speed, gear, seconds, command, special
	var scenarios: Array = [
		["straight_8", 8.0, 0, 8.0, _c(0, 0, 0), ""], ["straight_20", 20.0, 0, 8.0, _c(0, 0, 0), ""],
		["straight_30", 30.0, 0, 8.0, _c(0, 0, 0), ""],
		["accel_release", 15.0, 3, 5.0, func(t: float) -> Array: return [clampf(t, 0.0, 1.0) * 0.6 if t < 3.0 else 0.0, 0.0, 0.0], ""],
		["brake_gradual", 25.0, 0, 4.0, func(t: float) -> Array: return [0.0, clampf(t * 0.15, 0.0, 0.3), 0.0], ""],
		["brake_strong", 25.0, 0, 3.0, func(t: float) -> Array: return [0.0, 0.6 if t > 0.5 else 0.0, 0.0], ""],
		["turn_left", 20.0, 0, 5.0, turn.call(1.0), ""], ["turn_right", 20.0, 0, 5.0, turn.call(-1.0), ""],
		["slalom", 18.0, 0, 6.0, func(t: float) -> Array: return [0.0, 0.0, 0.4 * sin(t * 2.5)], ""],
		["brake_in_turn", 22.0, 0, 4.0, func(t: float) -> Array: return [0.0, 0.3 if t > 1.5 else 0.0, 0.4 if t > 0.5 else 0.0], ""],
		["release_grips", 20.0, 0, 4.0, _c(0, 0, 0), "release"], ["low_speed_3", 3.0, 0, 3.0, _c(0, 0, 0.3), ""],
		["standstill", 0.0, 0, 3.0, _c(0, 0, 0), ""], ["snapshot_loss", 20.0, 0, 5.0, _c(0, 0.2, 0), "block"],
	]
	print("scenario        mode       fell_s  end_roll  bar_rms_2_15Hz  bar_hz  max_err  sat  com_dx  com_dz  peak_grip_N  peak_peg_N  peak_seat_N  lat_auth")
	# Legacy steers into the turn, live takes over at 2.5 s with the command held.
	if OS.get_cmdline_user_args().has("--handover"):
		for dir in [1.0, -1.0]:
			_scenario(["handover_%s" % ("left" if dir > 0 else "right"), 20.0, 0, 4.5, _c(0, 0, 0.6 * dir), "handover"], Source.Mode.LEGACY)
		return
	for s in scenarios:
		for mode in [Source.Mode.LEGACY, Source.Mode.GIRC_LIVE]:
			_scenario(s, mode)


func _scenario(s: Array, mode: int) -> void:
	var rig = Rig.new(s[1], s[2])
	var source = Source.install(rig.rider)
	source.set_mode(mode)
	source.recording = not out_dir.is_empty()
	var observer := Observer.new()
	var start := Vector3.ZERO
	var fell := -1.0
	var bar: Array = []
	var worst := 0.0
	var saturated := 0
	var dx := 0.0
	var dz := 0.0
	var grip := 0.0
	var peg := 0.0
	var seat := 0.0
	var authority := 0.0
	for i in roundi(s[3] / DT):
		var t: float = i * DT
		var c: Array = s[4].call(t)
		rig.bike.controls.set_inputs(c[0], c[1], c[2])
		if s[5] == "release" and i == 120:
			rig.rider.grips.right.release()
			rig.rider.grips.left.release()
		source.block_snapshot = s[5] == "block" and t > 1.5 and t < 3.0
		if s[5].begins_with("handover") and i == 300:
			source.set_mode(Source.Mode.GIRC_LIVE)
		if s[5].begins_with("handover") and i >= 300 and i % 30 == 0 and source.observer.tasks != null:
			print("    t=%.2f roll=%+.3f authority=%.2f desired_x=%+.3f planned_x=%+.3f com_x=%+.3f max_err=%.3f" % [t, _roll(rig),
				source.generator.lateral_authority, source.observer.tasks.balance.desired_com_displacement.x,
				source.generator.planned_com_shift.x, source.rider_com_chassis().x, rig.rider.controller.max_error])
		if not rig.world.step():
			fell = t
			break
		observer.observe(rig.bike, rig.rider)
		var com: Vector3 = source.rider_com_chassis()
		if i == 0:
			start = com
		var up: Vector3 = rig.bike.chassis.orientation.inverse() * Vector3.UP
		if fell < 0.0 and absf(atan2(up.x, up.y)) > 0.8:
			fell = t
		# Metrics stop at the fall: afterwards they describe a crash, not a posture.
		if fell >= 0.0:
			continue
		bar.append(rig.bike.steering_joint.angle())
		worst = maxf(worst, rig.rider.controller.max_error)
		saturated += 1 if rig.rider.controller.saturated_count > 0 else 0
		if absf(com.x - start.x) > absf(dx):
			dx = com.x - start.x
		if absf(com.z - start.z) > absf(dz):
			dz = com.z - start.z
		var st = observer.state
		for pair in [["grip_load_left", "grip_load_right"], ["peg_load_left", "peg_load_right"]]:
			var load_n := 0.0
			for f in pair:
				if st.is_valid(f):
					load_n = maxf(load_n, st.get(f))
			if pair[0].begins_with("grip"):
				grip = maxf(grip, load_n)
			else:
				peg = maxf(peg, load_n)
		if st.is_valid("seat_load"):
			seat = maxf(seat, st.seat_load)
		authority = maxf(authority, source.generator.lateral_authority)
	var spectrum: Array = _band(bar)
	print("%-15s %-10s %6s  %+.3f    %.5f         %4.1f    %.3f   %4d %+.3f  %+.3f  %7.0f      %7.0f     %7.0f      %.2f" % [s[0], Source.MODE_NAMES[mode],
		"-" if fell < 0.0 else "%.1f" % fell, _roll(rig), spectrum[0], spectrum[1], worst, saturated, dx, dz, grip, peg, seat, authority])
	if source.recording:
		source.export_csv("%s/%s_%s.csv" % [out_dir, s[0], Source.MODE_NAMES[mode]])


static func _roll(rig) -> float:
	var up: Vector3 = rig.bike.chassis.orientation.inverse() * Vector3.UP
	return atan2(up.x, up.y)


## RMS and dominant frequency of the bar angle in 2-15 Hz (DFT after linear detrend, first 0.5 s skipped).
static func _band(series: Array) -> Array:
	var x: Array = series.slice(60)
	var n: int = x.size()
	if n < 120:
		return [NAN, NAN]
	var sum := 0.0
	var best := 0.0
	var best_hz := 0.0
	for k in range(ceili(2.0 * n * DT), floori(15.0 * n * DT) + 1):
		var re := 0.0
		var im := 0.0
		for i in n:
			var v: float = x[i] - lerpf(x[0], x[n - 1], float(i) / (n - 1))
			var w: float = 0.5 - 0.5 * cos(TAU * i / (n - 1))
			re += v * w * cos(TAU * k * i / n)
			im -= v * w * sin(TAU * k * i / n)
		var power: float = (re * re + im * im) * 2.0 * 8.0 / (3.0 * n * n)
		sum += power
		if power > best:
			best = power
			best_hz = k / (n * DT)
	return [sqrt(sum), best_hz]
