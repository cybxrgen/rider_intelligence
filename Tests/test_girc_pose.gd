extends "res://Tests/sim_test_case.gd"
## GIRC pose generator (synthetic snapshots) and the LEGACY / GIRC_SHADOW / GIRC_LIVE source on the real rig.

const Rig = preload("res://Tests/prediction_rig.gd")
const Source = preload("res://Simulation/Rider/girc/rider_pose_source.gd")
const Generator = preload("res://Simulation/Rider/girc/girc_pose_generator.gd")
const State = preload("res://Simulation/Rider/girc/rider_dynamic_state.gd")
const TaskSet = preload("res://Simulation/Rider/girc/rider_task_set.gd")
const DT: float = 1.0 / 120.0


func _state(speed: float = 20.0, held: bool = true) -> State:
	var s := State.new()
	s.time = 0.0
	s.put("orientation", Quaternion.IDENTITY)
	s.put("roll", 0.0)
	s.put("forward_speed", speed)
	s.put("steering_angle", 0.0)
	for f in ["grip_held_left", "grip_held_right", "peg_held_left", "peg_held_right", "front_contact", "rear_contact"]:
		s.put(f, held)
	return s


func _tasks(com_x: float = 0.0, com_z: float = 0.0, brace: float = 0.0, tuck: float = 0.0):
	var t = TaskSet.new()
	t.timestamp = 0.0
	t.state_validity = true
	t.balance = {"valid": true, "confidence": 1.0, "desired_com_displacement": Vector3(com_x, 0.0, com_z)}
	t.bracing = {"trunk_demand": brace, "leg_support_demand": brace}
	t.posture = {"tuck": tuck, "crouch": 0.0}
	t.event_readiness = {"standing_readiness": 1.0}
	return t


func _generator() -> Generator:
	var rig = Rig.new(0.0)
	var g := Generator.new()
	g.setup(rig.rider)
	return g


func _run(g: Generator, state, tasks, steps: int, intent: Dictionary = {}) -> void:
	for i in steps:
		g.compute(state, tasks, 0.0, intent, DT)


static func _size(v) -> float:
	return absf(v) if v is float else 2.0 * acos(minf(absf(v.w), 1.0))


static func _diff(a, b) -> float:
	return absf(a - b) if a is float else 2.0 * acos(minf(absf(a.dot(b)), 1.0))


func test_a_neutral_reproduces_built_pose() -> void:
	var g := _generator()
	_run(g, _state(), _tasks(), 60)
	for n in g.target.joints:
		check(_size(g.target.joints[n]) < 1.0e-3, "%s neutral %.6f" % [n, _size(g.target.joints[n])])


func test_b_deterministic() -> void:
	var a := _generator()
	var b := _generator()
	for g in [a, b]:
		_run(g, _state(), _tasks(0.05, 0.06, 0.7, 0.3), 90, {"steering": 0.4})
	check(str(a.target.joints) == str(b.target.joints), "identical targets on replay")


func test_c_lateral_symmetry_sign_and_authority_gate() -> void:
	var left := _generator()
	var right := _generator()
	_run(left, _state(), _tasks(-0.04), 240)
	_run(right, _state(), _tasks(0.04), 240)
	check(right.planned_com_shift.x > 0.02 and left.planned_com_shift.x < -0.02,
		"planned COM follows the sign (%.3f / %.3f)" % [left.planned_com_shift.x, right.planned_com_shift.x])
	check_near(left.planned_com_shift.x, -right.planned_com_shift.x, 0.003, "mirrored planned COM")
	for pair in [["knee_r", "knee_l"], ["knee_l", "knee_r"], ["elbow_r", "elbow_l"]]:
		check_near(right.target.joints[pair[0]], left.target.joints[pair[1]], 0.01, "mirrored %s / %s" % pair)
	for speed in [0.0, 3.0, 8.0, 9.9]:
		var slow := _generator()
		_run(slow, _state(speed), _tasks(0.06), 120)
		check(slow.lateral_authority == 0.0 and absf(slow.planned_com_shift.x) < 1.0e-4, "no lateral authority at %s m/s" % speed)
	# Toppling: the planner loses confidence; the target (towards the fall) must not be pursued.
	var falling := _generator()
	var tasks = _tasks(0.06)
	tasks.balance.confidence = 0.0
	_run(falling, _state(20.0), tasks, 120)
	check(absf(falling.planned_com_shift.x) < 1.0e-4, "zero confidence gives neutral lateral posture")


func test_d_longitudinal_and_bracing_follow_tasks() -> void:
	var braking := _generator()
	var driving := _generator()
	_run(braking, _state(), _tasks(0.0, 0.06, 0.7), 240)
	_run(driving, _state(), _tasks(0.0, -0.03), 240)
	check(braking.planned_com_shift.z > 0.02, "braking moves the planned COM rearwards %.3f" % braking.planned_com_shift.z)
	check(driving.planned_com_shift.z < -0.01, "driving moves it forwards %.3f" % driving.planned_com_shift.z)
	# A brake command without measured load is not an input at all: intent carries steering only.
	var command_only := _generator()
	_run(command_only, _state(), _tasks(), 120, {"brake": 1.0, "throttle": 1.0})
	for n in command_only.target.joints:
		check(_size(command_only.target.joints[n]) < 1.0e-3, "brake/throttle commands move nothing: %s" % n)


func test_e_continuous_bounded_and_within_limits() -> void:
	var rig = Rig.new(0.0)
	var g := Generator.new()
	g.setup(rig.rider)
	var previous: Dictionary = g.target.joints.duplicate()
	var worst_step := 0.0
	var worst_clip := 0.0
	for i in 480:
		var sign_: float = 1.0 if (i / 120) % 2 == 0 else -1.0
		g.compute(_state(), _tasks(0.06 * sign_, 0.08 * sign_, 1.0, 1.0), 0.0, {"steering": sign_}, DT)
		for n in g.target.joints:
			var v = g.target.joints[n]
			worst_step = maxf(worst_step, _diff(v, previous[n]))
			var actuator = rig.rider.controller.actuators[n]
			var limited = actuator.limit_target_angle(v) if v is float else actuator.limit_target_orientation(v)
			worst_clip = maxf(worst_clip, _diff(v, limited))
			previous[n] = v
	check(worst_step < 0.03, "largest target change per step %.4f rad" % worst_step)
	check(worst_clip < 1.0e-3, "no target outside anatomical limits (%.4f)" % worst_clip)


func test_f_invalid_stale_and_mismatched_inputs_fall_back_to_neutral() -> void:
	var g := _generator()
	var cases: Array = [[null, null, 0.0]]
	cases.append([_state(), _tasks(0.06, 0.06, 1.0), 1.0])  # stale
	var mixed = _tasks(0.06, 0.06, 1.0)
	mixed.timestamp = -DT
	cases.append([_state(), mixed, 0.0])
	var invalid = _tasks(0.06, 0.06, 1.0)
	invalid.state_validity = false
	cases.append([_state(), invalid, 0.0])
	cases.append([State.new(), _tasks(NAN, NAN, NAN, NAN), 0.0])
	for c in cases:
		g.reset()
		_run(g, _state(), _tasks(0.06, 0.06, 1.0), 120)
		for i in 360:
			g.compute(c[0], c[1], c[2], {"steering": NAN}, DT)
		for k in Generator.COUNT:
			check(is_finite(g.value[k]) and absf(g.value[k]) < 1.0e-3, "parameter %d returns to neutral (%s)" % [k, g.status])
		for n in g.target.joints:
			check(g.target.joints[n].is_finite() if g.target.joints[n] is Quaternion else is_finite(g.target.joints[n]), "%s finite" % n)


func test_g_released_support_is_dropped_and_standing_is_diagnostic() -> void:
	var g := _generator()
	var free := _state()
	free.put("grip_held_right", false)
	_run(g, free, _tasks(0.0, 0.06, 1.0), 120)
	check(g.target.released[0] and not g.target.released[1], "only the released hand is dropped")
	check(_size(g.target.joints["elbow_r"]) < 1.0e-6 and _size(g.target.joints["shoulder_r"]) < 1.0e-6, "released arm neutral")
	check_near(g.standing_readiness, 1.0, 0.0, "readiness exposed")
	var upright := _generator()
	_run(upright, _state(), _tasks(), 120)
	check(upright.target.pelvis == g.target.pelvis or absf(upright.target.pelvis.origin.y - g.target.pelvis.origin.y) < 1.0e-6,
		"readiness never raises the pelvis")


# ---- Real rig ----

func _drive(mode: int, install: bool, speed: float = 20.0, seconds: float = 2.0) -> Dictionary:
	var rig = Rig.new(speed)
	var source = Source.install(rig.rider) if install else null
	if source != null:
		source.set_mode(mode)
	for i in roundi(seconds / DT):
		var t: float = i * DT
		rig.bike.controls.set_inputs(0.0, 0.4 if t >= 0.8 else 0.0, 0.3 if t >= 0.5 else 0.0)
		rig.world.step()
	var bodies: Array = []
	for b in rig.world.bodies:
		bodies.append_array([b.position, b.orientation, b.linear_velocity, b.angular_velocity])
	return {"bodies": str(bodies), "rig": rig, "source": source}


func test_h_legacy_and_shadow_are_bit_identical_to_the_reference() -> void:
	var reference := _drive(0, false)
	check(_drive(Source.Mode.LEGACY, true).bodies == reference.bodies, "LEGACY mode reproduces the legacy run")
	var shadow := _drive(Source.Mode.GIRC_SHADOW, true)
	check(shadow.bodies == reference.bodies, "GIRC_SHADOW changes nothing")
	check(shadow.source.generator.status == "tracking", "shadow computes")


func test_i_live_is_sole_writer_on_built_gains_with_no_steering_drive() -> void:
	var live := _drive(Source.Mode.GIRC_LIVE, true)
	var rig = live.rig
	var source = live.source
	check(live.bodies != _drive(0, false).bodies, "live changes the physical response")
	var controller = rig.rider.controller
	for n in controller.actuators:
		var published = controller.pose.current_target(n)
		check(_diff(published, source.generator.target.joints[n]) < 0.02, "%s: published target is the GIRC target" % n)
	for n in ["lumbar", "hip_r", "knee_r"]:
		check_near(controller.actuators[n].kp, controller.config.gains_for(n).kp, 1.0e-9, "%s built kp" % n)
	check(rig.bike.controls.last_steering_torque == 0.0, "no steering torque applied by controls")
	source.set_mode(Source.Mode.LEGACY)
	var legacy_before = source.legacy.planner
	rig.world.step()
	check(source.legacy.planner == legacy_before and controller.pose.current_target("elbow_r") != null, "back to legacy")


func test_j_blocked_snapshot_returns_live_rider_to_neutral() -> void:
	var rig = Rig.new(20.0)
	var source = Source.install(rig.rider)
	source.set_mode(Source.Mode.GIRC_LIVE)
	for i in 120:
		rig.bike.controls.set_inputs(0.0, 0.5, 0.0)
		rig.world.step()
	check(source.generator.value[Generator.P.Z] > 0.005, "braking posture before the block")
	source.block_snapshot = true
	for i in 240:
		rig.world.step()
	for k in Generator.COUNT:
		check(absf(source.generator.value[k]) < 1.0e-3, "parameter %d neutral after the snapshot is lost" % k)
