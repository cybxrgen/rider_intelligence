extends "res://Tests/sim_test_case.gd"
## M3 Stage 3B0: the passive (unconscious) rider baseline. Uses the experiment fixture (supported motorcycle, Tools/rider_passive_fixture.gd).
## Trajectory comparisons use tolerance 0: the simulator is deterministic and a mechanism that is absent must change no bit.

const Fixture = preload("res://Tools/rider_passive_fixture.gd")
const ActuatorConfig = preload("res://Simulation/Rider/rider_actuator_config.gd")

const STEPS: int = 240  # 2 s at 120 Hz


func _advance(f, steps: int) -> void:
	for i in steps:
		f.step()


func _trajectory(f, steps: int = STEPS) -> PackedFloat64Array:
	var all: PackedFloat64Array = PackedFloat64Array()
	for i in steps:
		f.step()
		if i % 24 == 23:
			all.append_array(f.state_vector())
	return all


## A posture far from neutral for every joint.
func _other_posture(controller) -> Dictionary:
	var posture: Dictionary = controller.pose.neutral_posture()
	for n in posture:
		posture[n] = 0.4 if posture[n] is float else Quaternion(Vector3.RIGHT, 0.4)
	return posture


func test_passive_has_no_controller_provider_or_motor() -> void:
	var f = Fixture.create("passive")
	check(f.rider.controller == null, "no controller object")
	check(f.world.force_providers.is_empty(), "no force provider at all")
	for n in f.rider.joints:
		var j = f.rider.joints[n]
		if "motor_enabled" in j:
			check(not j.motor_enabled, "%s motor off" % n)
	_advance(f, 120)
	check(f.world.force_providers.is_empty(), "still no provider after stepping")
	check(f.actuator_output() == 0.0, "no actuator torque")


func test_disable_and_detach_remove_all_control_effect() -> void:
	var passive: PackedFloat64Array = _trajectory(Fixture.create("passive"))
	for mode in ["active", "muscle"]:
		var disabled = Fixture.create(mode)
		disabled.rider.controller.set_enabled(false)
		check(Fixture.difference(passive, _trajectory(disabled)) == 0.0, "%s disabled == never built" % mode)
		var detached = Fixture.create(mode)
		detached.rider.controller.detach()
		check(detached.world.force_providers.is_empty(), "%s detach unregisters" % mode)
		check(Fixture.difference(passive, _trajectory(detached)) == 0.0, "%s detached == never built" % mode)


func test_neutral_targets_do_not_influence_passive_dynamics() -> void:
	var reference: PackedFloat64Array = _trajectory(Fixture.create("passive"))
	var moved = Fixture.create("active")
	moved.rider.controller.pose.snap_posture(_other_posture(moved.rider.controller))
	moved.rider.controller.set_enabled(false)
	check(Fixture.difference(reference, _trajectory(moved)) == 0.0, "changed targets, disabled controller: identical")
	var cfg = ActuatorConfig.new()
	cfg.experimental_muscle_elbow_r = false
	check(Fixture.difference(reference, _trajectory(Fixture.create("passive", cfg))) == 0.0, "actuator configuration is unused when passive")
	# Positive control: the same target change does move an enabled controller's rider, so the comparison is sensitive.
	var a = Fixture.create("active")
	var b = Fixture.create("active")
	b.rider.controller.pose.snap_posture(_other_posture(b.rider.controller))
	check(Fixture.difference(_trajectory(a), _trajectory(b)) > 0.01, "targets matter when control is on")


func test_joints_contacts_and_attachments_stay_operational() -> void:
	var f = Fixture.create("passive")
	check(f.rider.joints.size() == 14, "14 joints")
	_advance(f, 600)
	var worst_anchor: float = 0.0
	var worst_limit: float = 0.0
	for r in f.joint_report().values():
		worst_anchor = maxf(worst_anchor, r.anchor)
		worst_limit = maxf(worst_limit, r.violation)
	check(worst_anchor < 0.01, "anchor error %s m (measured peak 0.007)" % worst_anchor)
	check(worst_limit < 0.1, "limit violation %s rad (measured peak 0.068)" % worst_limit)
	check(f.rider.hands_gripped() == 2 and f.rider.feet_attached() == 2, "all four attachments hold under gravity")
	var contacts: Dictionary = f.contact_report()
	check(contacts.has("chassis") and contacts.chassis[1] > 100.0, "the seat / tank carries load")
	check(contacts.penetration < 0.01, "penetration %s m" % contacts.penetration)


func test_disturbance_moves_the_rider() -> void:
	var a = Fixture.create("passive")
	var b = Fixture.create("passive")
	_advance(a, 120)
	_advance(b, 120)
	b.impulse("torso", Vector3(20, 0, 0))
	_advance(a, 60)
	_advance(b, 60)
	var shift: float = (b.rider.bodies.torso.position - a.rider.bodies.torso.position).length()
	check(shift > 0.02, "torso displaced %s m by a 20 N s impulse" % shift)


func test_released_hand_and_foot_are_free() -> void:
	var held = Fixture.create("passive")
	var free = Fixture.create("passive")
	free.rider.grips["right"].release("test")
	_advance(held, STEPS)
	_advance(free, STEPS)
	var moved: float = (free.rider.bodies.hand_r.position - held.rider.bodies.hand_r.position).length()
	check(moved > 0.1, "released hand falls %s m away from the held one" % moved)
	check(free.rider.hands_gripped() == 1 and free.world.force_providers.is_empty(), "stays released, nothing registers")
	var foot = Fixture.create("passive")
	foot.rider.foot_grips["right"].release("test")
	foot.impulse("shank_r", Vector3(6, 4, 0))
	_advance(foot, STEPS)
	check(foot.rider.feet_attached() == 1, "foot stays released")
	check(foot.rider.foot_grips["right"].last_force == 0.0, "no force from the released attachment")


## No support, no contacts, no attachments, no gravity: only internal joint impulses remain, so momentum must be conserved.
func test_joints_and_limits_add_no_external_momentum() -> void:
	var f = Fixture.create("passive")
	f.world.config.gravity = Vector3.ZERO
	for c in f.rider.contacts + f.rider.grips.values() + f.rider.foot_grips.values():
		f.world.remove_constraint(c)
	f.impulse("forearm_r", Vector3(0.0, 4.0, 2.0))
	var before: Array = f.momentum()
	var e0: float = f.kinetic()
	_advance(f, 480)
	var after: Array = f.momentum()
	# Linear: exact up to float32 accumulation. Angular: the split-impulse position correction and frozen Jacobians are O(dt).
	check_vec3_near(after[0], before[0], 1.0e-3, "linear momentum (N s)")
	check((after[1] - before[1]).length() < 0.05 * before[1].length() + 0.05, "angular momentum %s -> %s" % [before[1], after[1]])
	check(f.kinetic() <= e0 * 1.001, "kinetic energy does not grow: %s -> %s J" % [e0, f.kinetic()])


func test_no_energy_growth_on_a_static_support() -> void:
	var f = Fixture.create("passive")
	var e0: float = f.kinetic() + f.potential()
	var previous: float = e0
	var peak: float = e0
	var worst_rise: float = 0.0
	for i in 1200:
		f.step()
		var e: float = f.kinetic() + f.potential()
		worst_rise = maxf(worst_rise, e - previous)
		peak = maxf(peak, e)
		previous = e
	check(peak <= e0 + 0.1, "energy never exceeds the start: %s vs %s J" % [peak, e0])
	check(worst_rise < 0.15, "largest one-step rise %s J (position correction; measured 0.06)" % worst_rise)
	check(previous < e0 - 30.0, "contacts and friction dissipate")


func test_identical_runs_are_identical() -> void:
	check(Fixture.difference(_trajectory(Fixture.create("passive"), 480), _trajectory(Fixture.create("passive"), 480)) == 0.0, "repeatable")
