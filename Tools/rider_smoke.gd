extends SceneTree
## Light headless check of the rider (not a test suite): godot --headless --path . --script res://Tools/rider_smoke.gd
## Builds the prototype motorcycle with the rider, checks mass, joints, grip release and a short run, and prints PASS / FAIL lines.
const SimWorld = preload("res://Simulation/Core/sim_world.gd")
const MotorcyclePrototype = preload("res://Simulation/Motorcycle/motorcycle_prototype.gd")
const MotorcycleBuilder = preload("res://Simulation/Motorcycle/motorcycle_builder.gd")
const RiderBuilder = preload("res://Simulation/Rider/rider_builder.gd")
const RiderSpec = preload("res://Simulation/Rider/rider_spec.gd")

var failures: int = 0


func check(label: String, ok: bool, detail: String = "") -> void:
	print("%s  %s %s" % ["PASS" if ok else "FAIL", label, detail])
	if not ok:
		failures += 1


func _init() -> void:
	check("mass fractions sum to 1", absf(RiderSpec.mass_fraction_sum() - 1.0) < 1.0e-6, str(RiderSpec.mass_fraction_sum()))
	var world: SimWorld = SimWorld.new()
	var bike = MotorcycleBuilder.build(MotorcyclePrototype.config_with_patches(), world)
	var rider = RiderBuilder.build(bike)
	check("rider builds", rider != null)
	if rider == null:
		quit(1)
		return
	check("total mass 70 kg", absf(rider.total_mass() - 70.0) < 1.0e-4, "%.4f" % rider.total_mass())
	check("15 bodies, 14 joints, 2 grips", rider.bodies.size() == 15 and rider.joints.size() == 14 and rider.grips.size() == 2)
	check("zero initial joint error", rider.max_anchor_error() < 1.0e-4, "%.3f mm" % (rider.max_anchor_error() * 1000.0))
	check("starts without deep penetration", rider.initial_penetration < 0.005, "%.2f mm" % (rider.initial_penetration * 1000.0))
	var suppressed: int = 0
	for contact in rider.contacts:
		if contact.suppressed:
			suppressed += 1
	check("hand-handlebar and ball-of-foot/peg contacts suppressed while attached", suppressed == 4, str(suppressed))
	check("both feet attached to the pegs", rider.feet_attached() == 2)
	var steps: int = int(2.0 / world.config.fixed_timestep)
	var t0: int = Time.get_ticks_usec()
	var faulted: bool = false
	var settle_over: float = 0.0
	for i in steps:
		if not world.step():
			faulted = true
			break
		for joint in rider.joints.values():
			if joint.has_method("swing_angle"):
				settle_over = maxf(settle_over, maxf(joint.swing_angle() - joint.cone_half_angle, absf(joint.twist_angle()) - joint.twist_half_angle))
	check("2 s settle without numerical fault", not faulted)
	check("limits hold during the settle (worst overshoot)", settle_over < 0.15, "%.3f rad" % settle_over)
	check("both hands still gripping, both feet still on the pegs", rider.hands_gripped() == 2 and rider.feet_attached() == 2)
	check("rider still on the bike", rider.bodies["pelvis"].position.distance_to(bike.chassis.position) < 0.6)
	check("joints held", rider.max_anchor_error() < 0.02, "%.1f mm" % (rider.max_anchor_error() * 1000.0))
	# M3 Stage 2: the active controller (RiderSpec.active_control, default true). The full A-H coverage is Tests/test_rider_active_control.gd.
	var controller = rider.controller
	check("active controller: 14 actuators, registered exactly once", controller != null and controller.actuator_count() == 14 and world.force_providers.count(controller) == 1)
	if controller != null:
		var worst_joint: float = 0.0
		for joint_name in ["lumbar", "neck", "shoulder_r", "shoulder_l", "elbow_r", "elbow_l", "hip_r", "hip_l", "knee_r", "knee_l", "ankle_r", "ankle_l"]:
			controller.actuators[joint_name].measure()
			worst_joint = maxf(worst_joint, controller.actuators[joint_name].error_magnitude)
		check("active posture held after the settle (worst non-wrist joint error)", worst_joint < 0.25, "%.3f rad" % worst_joint)
		check("no sustained torque saturation", controller.saturated_count <= 1 and controller.max_torque_ratio < 0.9, "%d saturated, peak %.0f %% of limit" % [controller.saturated_count, controller.max_torque_ratio * 100.0])
	print("cost: %.1f ms/step (bike + rider, headless GDScript)" % (float(Time.get_ticks_usec() - t0) / 1000.0 / steps))
	# Limits hold while the bike topples (no stabiliser: it falls after ~3 s) and the rider is thrown.
	var worst_over: float = 0.0
	for i in 600:
		world.step()
		for joint in rider.joints.values():
			if joint.has_method("swing_angle"):
				worst_over = maxf(worst_over, joint.swing_angle() - joint.cone_half_angle)
				worst_over = maxf(worst_over, absf(joint.twist_angle()) - joint.twist_half_angle)
	check("swing and twist overshoot stays small even in the topple impact (worst)", worst_over < 0.3, "%.3f rad" % worst_over)
	check("no numerical fault during the topple", world.numerical_fault == "")
	print("after topple: hands %d feet %d" % [rider.hands_gripped(), rider.feet_attached()])
	world = SimWorld.new()
	bike = MotorcycleBuilder.build(MotorcyclePrototype.config_with_patches(), world)
	rider = RiderBuilder.build(bike)
	for i in 120:
		world.step()
	var foot = rider.foot_grips["right"]
	# 1 N, below the peg load of both rider modes (about 4-8 N measured: the active rider carries ~4 N on this foot, so the former 5 N limit was never exceeded).
	foot.max_force = 1.0
	for i in 60:
		world.step()
	check("foot lets go when its force limit is exceeded", not foot.gripped, foot.release_reason)
	check("ball-of-foot contact resumes after release", not foot.suppressed_contacts[0].suppressed)
	# Limited grip: a 5 N limit must saturate under the arm's load and let go.
	var grip = rider.grips["right"]
	grip.max_force = 5.0
	for i in 60:
		world.step()
	check("grip releases when its force limit is exceeded", not grip.gripped, grip.release_reason)
	var resumed: bool = true
	for contact in grip.suppressed_contacts:
		resumed = resumed and not contact.suppressed
	check("hand-handlebar contacts resume after release", resumed)
	check("the other hand still grips", rider.grips["left"].gripped)
	rider.release_grips()
	check("release_grips lets go of both", rider.hands_gripped() == 0)
	rider.release_feet()
	check("release_feet lets go of both", rider.feet_attached() == 0)
	for i in 240:
		world.step()
	check("no numerical fault afterwards", world.numerical_fault == "")
	print("failures: ", failures)
	quit(1 if failures > 0 else 0)
