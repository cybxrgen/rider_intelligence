extends "res://Tools/rider_bump_baseline.gd"
## Stage 3B-b.1 diagnostic (not a test, not production): the unchanged baseline experiment with read-only per-step logging
## ("d_" columns) and isolated diagnostic control modes. Specification: Documentation/TESTING.md.
## Usage: godot --headless --path . --script res://Tools/rider_sensitivity_probe.gd -- --out=<dir> --jobs=<jobs.json>
## Job: {id, speed, height, dt, iterations, approach, mode: normal|hold_ref|hold_all|replay|replay_body, tape: <job id>}
## A replay job needs its tape job earlier in the same list.

const CONTROL_DT: float = 1.0 / 120.0
## Joints replayed by replay_body. Arms and neck stay closed loop, so the rider keeps steering the motorcycle.
const BODY_JOINTS: Array = ["lumbar", "hip_r", "hip_l", "knee_r", "knee_l", "ankle_r", "ankle_l"]

var mode: String = "normal"
var tape: Array = []      # tape being replayed
var tape_dt: float = 0.0
var recording: Array = []
var _world
var _bike
var _rider


func _prepare(world, bike, rider, _toe_z: float) -> void:
	_world = world
	_bike = bike
	_rider = rider
	recording = []
	if mode != "normal":
		rider.controller.target_generator = _generate


## Replaces RiderController.target_generator in the diagnostic modes. The controller still calls pose.advance() afterwards;
## where this function advances the pose itself it leaves the pose controller disabled so that call returns at once.
func _generate(controller, dt: float) -> void:
	var pose = controller.pose
	var k: int = _world.step_count
	var every: int = maxi(roundi(CONTROL_DT / dt), 1)
	match mode:
		"hold_ref":  # observer, planner, manifold, scheduler at 120 Hz; pose advance and actuators every physics step
			if k % every == 0:
				_rider.steering_pose.update(controller, dt * every)
		"hold_all":  # as hold_ref, and the pose advance too: actuator targets and target velocities are sample-held
			pose.enabled = true
			if k % every == 0:
				_rider.steering_pose.update(controller, dt * every)
				pose.advance(dt * every)
			pose.enabled = false
		"replay":  # no observer, planner or manifold: recorded targets and gains, sample-held on the tape's time base
			pose.enabled = false
			_apply_tape(controller, JOINTS)
		"replay_body":  # controller runs normally, then BODY_JOINTS are overwritten from the tape
			pose.enabled = true
			_rider.steering_pose.update(controller, dt)
			pose.advance(dt)
			pose.enabled = false
			_apply_tape(controller, BODY_JOINTS)


func _apply_tape(controller, joints: Array) -> void:
	var frame: Dictionary = tape[mini(int(floor(_world.simulation_time / tape_dt + 1.0e-6)), tape.size() - 1)]
	for j in joints:
		var a = controller.actuators[j]
		var f: Array = frame[j]
		a.kp = f[0]
		a.kd = f[1]
		a.target_angle = f[2]
		a.target_velocity = f[3]
		a.target_orientation = f[4]
		a.target_angular_velocity = f[5]


static func _v(row: Dictionary, key: String, v: Vector3) -> void:
	row[key + "_x"] = v.x
	row[key + "_y"] = v.y
	row[key + "_z"] = v.z


static func _q(row: Dictionary, key: String, q: Quaternion) -> void:
	row[key + "_qx"] = q.x
	row[key + "_qy"] = q.y
	row[key + "_qz"] = q.z
	row[key + "_qw"] = q.w


## Read only. Controller values are those used during this step (computed from the start-of-step state); body states are
## end-of-step.
func _extra(row: Dictionary, rider, dt: float) -> void:
	var bodies: Dictionary = {"chassis": _bike.chassis, "pelvis": rider.bodies.pelvis, "torso": rider.bodies.torso, "head": rider.bodies.head}
	for n in bodies:
		var b = bodies[n]
		_v(row, "d_" + n + "_pos", b.position)
		_q(row, "d_" + n, b.orientation)
		_v(row, "d_" + n + "_vel", b.linear_velocity)
		_v(row, "d_" + n + "_angvel", b.angular_velocity)
	_v(row, "d_pelvis_rel", _bike.chassis.orientation.inverse() * (rider.bodies.pelvis.position - _bike.chassis.position))

	var pose = rider.steering_pose
	var snap = pose.observer.snapshot
	var p = pose.planner
	_v(row, "d_obs_accel", snap.inertial_accel)
	row["d_obs_jerk"] = snap.accel_rate
	_v(row, "d_plan_accel", p.effective_accel)
	for field in ["braking", "driving", "bracing", "lean_demand", "lean_target", "bar_target", "trunk_pitch", "lift"]:
		row["d_plan_" + field] = p.get(field)
	row["d_gain_scale"] = pose.scheduler.gain_scale
	_v(row, "d_ref_pelvis_pos", pose.manifold.target.pelvis.origin)
	_q(row, "d_ref_pelvis", pose.manifold.target.pelvis.basis.get_rotation_quaternion())

	var frame: Dictionary = {}
	for j in JOINTS:
		var a = rider.controller.actuators[j]
		var key: String = "d_" + j
		if a.kind == 0:
			row[key + "_target"] = a.target_angle
			row[key + "_target_vel"] = a.target_velocity
			row[key + "_actual"] = a.actual_angle
		else:
			_q(row, key + "_target", a.target_orientation)
			_v(row, key + "_target_vel", a.target_angular_velocity)
			_q(row, key + "_actual", a.actual_orientation)
		_v(row, key + "_joint_angvel", a.body_child.angular_velocity - a.body_parent.angular_velocity)
		_v(row, key + "_errv", a.error_vector)
		_v(row, key + "_torque", a.torque)  # solved by the implicit joint motor inside the constraint solve
		# The same PD law at the start-of-step state, without the implicit (end-of-step) evaluation or the torque limit.
		_v(row, key + "_requested", a.kp * a.error_vector + a.kd * a.velocity_error_vector)
		row[key + "_kp"] = a.kp
		row[key + "_kd"] = a.kd
		row[key + "_eff_kp"] = a.effective_kp
		row[key + "_eff_kd"] = a.effective_kd
		row[key + "_gain_limited"] = 1.0 if a.gain_limited else 0.0
		row[key + "_saturated"] = 1.0 if a.saturated else 0.0
		frame[j] = [a.kp, a.kd, a.target_angle, a.target_velocity, a.target_orientation, a.target_angular_velocity]
	recording.append(frame)

	var worst_position: float = 0.0
	var worst_velocity: float = 0.0
	for side in ["right", "left"]:
		var s: String = side.substr(0, 1)
		for pair in [["hand", rider.grips[side]], ["foot", rider.foot_grips[side]]]:
			var g = pair[1]
			var key: String = "d_%sgrip_%s" % [pair[0], s]
			_v(row, key + "_impulse", g.accumulated_impulse_on_b() if g.gripped else Vector3.ZERO)
			row[key + "_force"] = g.last_force
			row[key + "_torque"] = g.last_torque
			row[key + "_poserr"] = g.linear_error().length()
			# Anchor relative velocity of the post-step state: what the finished solve left unsatisfied (approximate).
			var va: Vector3 = g.body_a.linear_velocity + g.body_a.angular_velocity.cross(g.world_anchor_a() - g.body_a.position)
			var vb: Vector3 = g.body_b.linear_velocity + g.body_b.angular_velocity.cross(g.world_anchor_b() - g.body_b.position)
			row[key + "_velerr"] = (vb - va).length()
		var peg := Vector3.ZERO
		for c in rider.contacts:
			if c.contact_active and c.collider_name == "peg_" + s:
				peg += c.world_normal() * c.normal_impulse() + c.friction_impulse_world()
		_v(row, "d_pegcontact_%s_impulse" % s, peg)
	var seat := Vector3.ZERO
	for c in rider.contacts:
		if c.contact_active and c.collider_name == "chassis" and c.segment_name == "pelvis":
			seat += c.world_normal() * c.normal_impulse() + c.friction_impulse_world()
	_v(row, "d_seat_impulse", seat)
	for joint in rider.joints.values():
		if joint.has_method("linear_error"):
			worst_position = maxf(worst_position, joint.linear_error().length())
			var va: Vector3 = joint.body_a.linear_velocity + joint.body_a.angular_velocity.cross(joint.world_anchor_a() - joint.body_a.position)
			var vb: Vector3 = joint.body_b.linear_velocity + joint.body_b.angular_velocity.cross(joint.world_anchor_b() - joint.body_b.position)
			worst_velocity = maxf(worst_velocity, (vb - va).length())
	row["d_joint_poserr_max"] = worst_position
	row["d_joint_velerr_max"] = worst_velocity
	row["d_solver_iterations"] = _world._solver.last_iterations


## Digest of the columns the baseline tool itself writes: must equal the committed digest for the same case.
func _base_digest(run: Dictionary) -> String:
	var rows: Array = []
	for row in run.rows:
		var copy: Dictionary = {}
		for key in row:
			if not str(key).begins_with("d_"):
				copy[key] = row[key]
		rows.append(copy)
	return JSON.stringify(rows).sha256_text()


func _write_full_csv(path: String, rows: Array) -> void:
	var f := FileAccess.open(path, FileAccess.WRITE)
	var keys: Array = rows[0].keys()
	f.store_line(",".join(PackedStringArray(keys)))
	var values := PackedStringArray()
	values.resize(keys.size())
	for row in rows:
		for i in keys.size():
			values[i] = String.num(row[keys[i]], 6)
		f.store_line(",".join(values))
	f.close()


func _initialize() -> void:
	var out: String = "user://sensitivity"
	var jobs_path: String = ""
	for a in OS.get_cmdline_user_args():
		if a.begins_with("--out="):
			out = a.substr(6)
		elif a.begins_with("--jobs="):
			jobs_path = a.substr(7)
	DirAccess.make_dir_recursive_absolute(out)
	audit_predictions = false
	_renderer = Renderer.new()
	var jobs: Array = JSON.parse_string(FileAccess.get_file_as_string(jobs_path))
	var tapes: Dictionary = {}
	for job in jobs:
		mode = job.mode
		if mode.begins_with("replay"):
			tape = tapes[job.tape][0]
			tape_dt = tapes[job.tape][1]
		# Same floating-point expressions as the baseline tool: a JSON-parsed decimal can differ in the last bits.
		var dt: float = 1.0 / roundi(1.0 / job.dt)
		var approach: float = APPROACH_TIME + roundi((job.approach - APPROACH_TIME) * 1000.0) / 1000.0
		var run: Dictionary = _run(job.speed, job.height, dt, int(job.iterations), approach)
		tapes[job.id] = [recording, dt]
		_write_full_csv("%s/%s.csv" % [out, job.id], run.rows)
		var t_front: float = -1.0
		var t_rear_out: float = -1.0
		for row in run.rows:
			if t_front < 0.0 and row.front_contact_z <= run.toe_z:
				t_front = row.t
			if t_rear_out < 0.0 and row.rear_contact_z <= run.toe_z - 2.0 * RAMP_LENGTH:
				t_rear_out = row.t
		var meta: Dictionary = job.duplicate()
		meta.merge({"toe_z": run.toe_z, "window": [t_front - 0.2, t_rear_out + 1.0], "rows": run.rows.size(), "faults": run.faults,
			"base_digest": _base_digest(run), "engine": Engine.get_version_info().string})
		var f := FileAccess.open("%s/%s.json" % [out, job.id], FileAccess.WRITE)
		f.store_string(JSON.stringify(meta, " "))
		f.close()
		print(job.id, " done")
	_renderer.free()
	quit(0)
