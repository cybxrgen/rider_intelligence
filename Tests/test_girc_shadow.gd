extends "res://Tests/sim_test_case.gd"
## GIRC Stage 3 on the real motorcycle and rider: the shadow pipeline changes nothing, repeats exactly, and produces
## balance and bracing objectives together.

const Rig = preload("res://Tests/prediction_rig.gd")
const Observer = preload("res://Simulation/Rider/girc/girc_shadow_observer.gd")


## Brake in a left turn from 1.5 s.
func _run(observe: bool) -> Dictionary:
	var rig = Rig.new(20.0)
	var observer = Observer.new() if observe else null
	var records: Array = []
	var both := 0
	var synchronized := true
	for i in 270:
		var t: float = i / 120.0
		rig.bike.controls.set_inputs(0.0, 0.3 if t >= 1.5 else 0.0, 0.5 if t >= 0.6 else 0.0)
		rig.world.step()
		if observer == null:
			continue
		var tasks = observer.observe(rig.bike, rig.rider)
		synchronized = synchronized and tasks.timestamp == observer.state.time and (not observer.load.valid or observer.load.time == observer.state.time) \
			and observer.prediction.time == observer.state.time
		records.append(str([tasks.balance, tasks.posture, tasks.bracing, tasks.support, tasks.event_readiness]))
		if tasks.state_validity and t >= 1.8 and tasks.bracing.total_demand > 0.02 \
				and absf(tasks.balance.desired_com_displacement.x) > 0.005:
			both += 1
	return {"world": rig.world, "records": records, "both": both, "synchronized": synchronized}


func test_a_read_only_deterministic_and_concurrent() -> void:
	var plain := _run(false)
	var first := _run(true)
	var second := _run(true)
	for i in plain.world.bodies.size():
		var a = plain.world.bodies[i]
		var b = first.world.bodies[i]
		check(a.position == b.position and a.orientation == b.orientation and a.linear_velocity == b.linear_velocity
			and a.angular_velocity == b.angular_velocity, "bit-identical body %d" % i)
	check(first.records == second.records, "identical task sets on replay")
	check(first.synchronized, "one sample per update")
	check(first.both > 30, "balance and bracing together (%d steps)" % first.both)
