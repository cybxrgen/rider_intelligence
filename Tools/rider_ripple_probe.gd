extends "res://Tools/rider_bump_baseline.gd"
## Diagnostic: what drives the neutral-posture ripple? Flat road, one change per case, applied from T0. Not production code.
## Usage: godot --headless --path . --script res://Tools/rider_ripple_probe.gd -- --cases=name:steer:ablation:iterations,... --speed=5

const T0: float = 1.5
const FROM: float = 2.5
const ARMS: Array = ["shoulder_r", "shoulder_l", "elbow_r", "elbow_l", "wrist_r", "wrist_l"]
const BODY: Array = ["lumbar", "hip_r", "hip_l", "knee_r", "knee_l", "ankle_r", "ankle_l"]

var steer: float = 0.0
var ablation: String = "none"
var _world
var _bike
var _rider
var _held: Dictionary = {}
var _samples: Array = []


func _prepare(world, bike, rider, _toe_z: float) -> void:
	_world = world
	_bike = bike
	_rider = rider
	_held = {}
	_samples = []
	bike.controls.steering = steer
	if ablation != "none":
		rider.controller.target_generator = _generate


func _generate(controller, dt: float) -> void:
	var pose = controller.pose
	var tune = _rider.steering_pose
	if _world.simulation_time >= T0:
		if ablation.begins_with("gain_"):
			tune.drive_gain = float(ablation.substr(5))
		if ablation in ["no_bar_damping", "no_bar_feedback"]:
			tune.hand_damping = 0.0
		if ablation in ["unit_bar_gain", "no_bar_feedback"]:
			tune.drive_gain = 1.0
		if ablation == "compliant_arms":  # the hands aim at wherever the bar already is: no steering effort
			tune.max_bar_offset = 0.0
	pose.enabled = true
	_rider.steering_pose.update(controller, dt)
	pose.advance(dt)
	pose.enabled = false
	if _world.simulation_time < T0:
		return
	match ablation:
		"freeze_all", "freeze_arms", "freeze_body":
			var joints: Array = ARMS + BODY + ["neck"] if ablation == "freeze_all" else (ARMS if ablation == "freeze_arms" else BODY)
			for j in joints:
				var a = controller.actuators[j]
				if not _held.has(j):
					_held[j] = [a.target_angle, a.target_orientation]
				a.target_angle = _held[j][0]
				a.target_orientation = _held[j][1]
				a.target_velocity = 0.0
				a.target_angular_velocity = Vector3.ZERO
		"no_hands":
			_rider.release_grips()
		"one_hand":
			_rider.grips.right.release("diagnostic")
		"no_feet":
			_rider.release_feet()
		"elbow_offset":
			for j in ["elbow_r", "elbow_l"]:
				controller.actuators[j].target_angle += 0.15
		"lumbar_pitch":
			controller.actuators.lumbar.target_orientation *= Quaternion(Vector3.RIGHT, 0.08)
		"lumbar_roll":
			controller.actuators.lumbar.target_orientation *= Quaternion(Vector3.BACK, 0.08)


func _extra(row: Dictionary, rider, _dt: float) -> void:
	var seat: int = 0
	var pegs: int = 0
	for c in rider.contacts:
		if c.contact_active:
			if c.collider_name == "chassis" and c.segment_name == "pelvis":
				seat += 1
			elif c.collider_name.begins_with("peg"):
				pegs += 1
	var err: float = 0.0
	for j in ARMS + BODY:
		err += pow(rider.controller.actuators[j].error_magnitude, 2)
	_samples.append({"t": row.t, "v": rider.bodies.torso.linear_velocity, "steer": _bike.steering_joint.angle_rate(),
		"elbow": rider.controller.actuators.elbow_r.torque.length(), "seat": seat, "pegs": pegs, "lean": row.roll,
		"err": sqrt(err / (ARMS.size() + BODY.size()))})


## RMS of the part of a per-step signal that a 200 ms moving average does not explain.
func _ripple(values: Array, dt: float) -> float:
	var half: int = roundi(0.1 / dt)
	var sum: float = 0.0
	var count: int = 0
	for i in range(half, values.size() - half):
		if _samples[i].t < FROM:
			continue
		var mean = values[i] * 0.0
		for k in range(i - half, i + half):
			mean += values[k]
		var d = values[i] - mean / (2 * half)
		sum += d.length_squared() if d is Vector3 else d * d
		count += 1
	return sqrt(sum / maxi(count, 1))


func _initialize() -> void:
	var speed: float = 5.0
	var height: float = 0.0
	var cases: PackedStringArray = []
	for a in OS.get_cmdline_user_args():
		if a.begins_with("--speed="):
			speed = float(a.substr(8))
		elif a.begins_with("--height="):
			height = float(a.substr(9))
		elif a.begins_with("--cases="):
			cases = a.substr(8).split(",")
	_renderer = Renderer.new()
	audit_predictions = false
	duration = 4.6
	var dt: float = 1.0 / 120.0
	print("case                  lean_deg  accel_ripple  steer_rate_ripple  elbow_torque_ripple  joint_err_rad  seat_toggles  peg_toggles")
	for text in cases:
		var p: PackedStringArray = text.split(":")
		steer = float(p[1])
		ablation = p[2]
		var run: Dictionary = _run(speed, height, dt, int(p[3]), APPROACH_TIME)
		if height > 0.0:
			var peak: float = 0.0
			for row in run.rows:
				if row.t > 2.7 and row.t < 4.4:
					peak = maxf(peak, absf(row.torso_ay50))
			print("BUMP %s torso_peak %.2f faults %s" % [p[0], peak, run.faults.release_reasons])
		var accel: Array = []
		for i in _samples.size():
			accel.append((_samples[i].v - _samples[maxi(i - 1, 0)].v) / dt)
		var steering: Array = []
		var elbow: Array = []
		var seat: int = 0
		var pegs: int = 0
		var lean: float = 0.0
		var err: float = 0.0
		var n: int = 0
		for i in _samples.size():
			steering.append(_samples[i].steer)
			elbow.append(_samples[i].elbow)
			if _samples[i].t >= FROM:
				seat += int(_samples[i].seat != _samples[i - 1].seat)
				pegs += int(_samples[i].pegs != _samples[i - 1].pegs)
				lean += _samples[i].lean
				err += _samples[i].err
				n += 1
		# The measure reported in Stage 3B-b.1: vertical torso acceleration, centred 50 ms (6 steps), RMS about its mean.
		var a50: Array = []
		var crossings: int = 0
		var mean_rate: float = 0.0
		for i in range(3, _samples.size() - 3):
			if _samples[i].t >= FROM:
				a50.append((_samples[i + 3].v.y - _samples[i - 3].v.y) / (6.0 * dt))
				mean_rate += steering[i]
		mean_rate /= a50.size()
		for i in range(3, _samples.size() - 3):
			if _samples[i].t >= FROM:
				crossings += int((steering[i] - mean_rate) * (steering[i - 1] - mean_rate) < 0.0)
		var total: float = 0.0
		var square: float = 0.0
		for x in a50:
			total += x
			square += x * x
		print("    torso_vertical_a50_rms %.3f   steer_shake_hz %.1f" % [sqrt(maxf(square / a50.size() - pow(total / a50.size(), 2), 0.0)),
			crossings / (2.0 * a50.size() * dt)])
		print("%-22s %7.1f  %11.3f  %16.3f  %18.2f  %13.4f  %11d  %11d" % [p[0], rad_to_deg(lean / n), _ripple(accel, dt), _ripple(steering, dt),
			_ripple(elbow, dt), err / n, seat, pegs])
	_renderer.free()
	quit(0)
