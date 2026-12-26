extends "res://Tests/sim_test_case.gd"
## Rider intelligence Stage 3B-b: the experimental reference generator. Feasibility figures are NOT tested here; they come from
## Tools/rider_bump_feasibility.gd.

const Rig = preload("res://Tests/encounter_rig.gd")
const Reference = preload("res://Simulation/Rider/experimental/rider_bump_reference.gd")


func test_a_schedule_is_continuous_and_bounded() -> void:
	for shape in ["hermite", "stop"]:
		var reference = Reference.new()
		reference.params.shape = shape
		reference.front_time = 3.0
		reference.rear_time = 3.19
		reference._build()
		var previous: float = 0.0
		var largest_step: float = 0.0
		var low: float = 0.0
		var high: float = 0.0
		for i in 600:
			var h: float = reference.sample(1.5 + i / 240.0, 1)
			largest_step = maxf(largest_step, absf(h - previous))
			previous = h
			low = minf(low, h)
			high = maxf(high, h)
		check(largest_step < 0.004, "%s: no jump (%f m per 1/240 s)" % [shape, largest_step])
		check(high <= reference.params.lift + 1.0e-6 and low >= -reference.params.flex, "%s: no overshoot" % shape)
		check(reference.sample(1.0, 1) == 0.0 and reference.sample(9.0, 1) == 0.0, "%s: zero outside the event" % shape)


## Every body's state after `steps`, with the reference installed (params) or not (null).
func _run(params, front: float, steps: int) -> Dictionary:
	var rig = Rig.new(true)
	if params != null:
		var reference = Reference.new()
		reference.params.merge(params, true)
		reference.install(rig.rider.controller, rig.rider.steering_pose, rig.world, front, front + 0.19)
	for body in rig.world.bodies:
		body.linear_velocity = Vector3(0.0, 0.0, -8.0)
	for pair in [[rig.bike.front_wheel, rig.bike.config.front_wheel_radius], [rig.bike.rear_wheel, rig.bike.config.rear_wheel_radius]]:
		pair[0].angular_velocity = (pair[0].orientation * Vector3.RIGHT) * (-8.0 / pair[1])
	for i in steps:
		rig.world.step()
	var state: Array = []
	for body in rig.world.bodies:
		state.append_array([body.position, body.orientation, body.linear_velocity, body.angular_velocity])
	var out: Dictionary = {"state": state, "pelvis": rig.rider.bodies.pelvis.position.y, "hands": rig.rider.hands_gripped(),
		"feet": rig.rider.feet_attached()}
	rig.free_nodes()
	return out


func test_b_no_offset_is_bit_identical_and_offsets_move_the_rider() -> void:
	var baseline: Dictionary = _run(null, 0.0, 150)
	check(_run({"lift": 0.0, "flex": 0.0}, 0.9, 150).state == baseline.state, "zero amplitude: bit-identical")
	check(_run({}, -100.0, 150).state == baseline.state, "no encounter: bit-identical")
	var moved: Dictionary = _run({"lift": 0.03, "flex": 0.0}, 1.0, 150)
	check(moved.state != baseline.state and moved.pelvis > baseline.pelvis + 0.005, "a lift raises the pelvis through the joints")
	check(moved.hands == 2 and moved.feet == 2, "hands and feet stay attached")
