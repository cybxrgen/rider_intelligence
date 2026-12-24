extends RefCounted
## Shared fixtures of the Stage 3A.1 muscle tests and tools (test-only; nothing in Simulation/ uses it).

const MassProperties = preload("res://Simulation/Core/sim_mass_properties.gd")


## HELD-MOTORCYCLE fixture: the six motorcycle bodies become static and the constraints / providers that only join them are removed, so that
## the free bike's topple does not enter a rider measurement. The rider, its joints, grips, contacts and controller are unchanged.
static func hold_motorcycle(world, bike, controller) -> void:
	for body in [bike.chassis, bike.steering, bike.fork_slider, bike.swingarm, bike.front_wheel, bike.rear_wheel]:
		body.mass_properties = MassProperties.new()
		body.update_world_inertia()
	for constraint in world.constraints.duplicate():
		if constraint.body_a.is_static() and constraint.body_b.is_static():
			world.remove_constraint(constraint)
	for provider in world.force_providers.duplicate():
		if provider != controller:
			world.remove_force_provider(provider)


static func percentile95(values: Array) -> float:
	var sorted: Array = values.duplicate()
	sorted.sort()
	return sorted[mini(int(sorted.size() * 0.95), sorted.size() - 1)]


static func rms(values: Array) -> float:
	var sum: float = 0.0
	for v in values:
		sum += v * v
	return sqrt(sum / maxf(1.0, values.size()))


## 2.4 s from the build pose with `target` (rad) commanded on elbow_r at 0.4 s. Per joint: error series, saturated and target-limited step
## counts. For elbow_r: tensions, endpoint forces, torques, hinge errors and row impulses.
static func run(rig: Dictionary, target: float, steps: int = 288) -> Dictionary:
	var controller = rig.controller
	var joint = rig.rider.joints["elbow_r"]
	var out: Dictionary = {"ok": true, "errors": {}, "saturated": {}, "limited": {}, "elbow": {}}
	for name in controller.actuators:
		out.errors[name] = []
		out.saturated[name] = 0
		out.limited[name] = 0
	for key in ["flexor_n", "extensor_n", "flexor_nm", "extensor_nm", "net_nm", "force_n", "anchor_m", "axis_rad", "anchor_speed", "anchor_ns", "axis_nms", "limit_nms", "motor_nms"]:
		out.elbow[key] = []
	for i in steps:
		if i == 48 and target != 0.0:
			controller.pose.transition_joint("elbow_r", target, 0.4)
		out.ok = rig.world.step() and out.ok
		for name in controller.actuators:
			var a = controller.actuators[name]
			out.saturated[name] += 1 if a.saturated else 0
			out.limited[name] += 1 if a.target_limited else 0
			a.measure()
			out.errors[name].append(a.error_magnitude)
		var e = controller.actuators["elbow_r"]
		if e.get("flexor") != null:
			out.elbow.flexor_n.append(e.flexor.tension)
			out.elbow.extensor_n.append(e.extensor.tension)
			out.elbow.flexor_nm.append(e.flexor.moment_arm * e.flexor.tension)
			out.elbow.extensor_nm.append(e.extensor.moment_arm * e.extensor.tension)
			out.elbow.net_nm.append(e.generalized_torque)
			out.elbow.force_n.append(maxf(e.flexor.tension, e.extensor.tension))  # each endpoint force of a muscle has its tension's magnitude
		else:
			out.elbow.net_nm.append(e.torque_magnitude)
		var rows: Array = joint.rows
		out.elbow.anchor_m.append(joint.linear_error().length())
		out.elbow.axis_rad.append(absf(joint.axis_error_angle()))
		var pa: Vector3 = joint.world_anchor_a()
		var pb: Vector3 = joint.world_anchor_b()
		out.elbow.anchor_speed.append((joint.body_b.velocity_at_point(pb) - joint.body_a.velocity_at_point(pa)).length())
		out.elbow.anchor_ns.append(Vector3(rows[joint.ROW_ANCHOR].accumulated_impulse, rows[joint.ROW_ANCHOR + 1].accumulated_impulse, rows[joint.ROW_ANCHOR + 2].accumulated_impulse).length())
		out.elbow.axis_nms.append(Vector2(rows[joint.ROW_AXIS_P].accumulated_impulse, rows[joint.ROW_AXIS_Q].accumulated_impulse).length())
		out.elbow.limit_nms.append(maxf(absf(joint.lower_limit_impulse()), absf(joint.upper_limit_impulse())))
		out.elbow.motor_nms.append(absf(joint.motor_impulse()))
	out["grips"] = rig.rider.hands_gripped()
	out["feet"] = rig.rider.feet_attached()
	out["fault"] = rig.world.numerical_fault
	return out
