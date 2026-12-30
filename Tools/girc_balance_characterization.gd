extends SceneTree
## Stage 3 follow-up: what the balance parameters mean on the existing rider, and the mapping's sensitivity. Read only.
##   godot --headless --path . --script res://Tools/girc_balance_characterization.gd

const Rig = preload("res://Tests/prediction_rig.gd")
const Planner = preload("res://Simulation/Rider/girc/rider_task_planner.gd")
const Test = preload("res://Tests/test_girc_planner.gd")


func _initialize() -> void:
	var rig = Rig.new(0.0, 0)
	var rider_mass := 0.0
	var rider_com := Vector3.ZERO
	for body in rig.rider.bodies.values():
		rider_mass += body.mass
		rider_com += body.position * body.mass
	rider_com /= rider_mass
	var bike = rig.bike
	var bike_mass: float = bike.total_mass()
	var bike_com := Vector3.ZERO
	var sum := 0.0
	for body in rig.world.bodies:
		if not body.is_static() and not rig.rider.bodies.values().has(body):
			bike_com += body.position * body.mass
			sum += body.mass
	bike_com /= sum
	var pelvis = rig.rider.bodies.pelvis.position
	var system_height: float = (rider_com.y * rider_mass + bike_com.y * bike_mass) / (rider_mass + bike_mass)
	print("rider %.1f kg, bike %.1f kg | heights above ground (m): rider COM %.3f, pelvis COM %.3f, bike COM %.3f, combined %.3f" % [
		rider_mass, bike_mass, rider_com.y, pelvis.y, bike_com.y, system_height])
	print("rider COM above pelvis COM %.3f m; horizontal offset from pelvis %.3f m" % [rider_com.y - pelvis.y, Vector2(rider_com.x - pelvis.x, rider_com.z - pelvis.z).length()])
	var lines := "a_lat,equilibrium_lean_deg,direction,unscaled_m,output_at_0.05s_m,final_m,lean_reduction_deg,share0.10_m,share0.15_m,share0.25_m,share0.35_m\n"
	var helper = Test.new()
	for a in [0.0, 1.6, 3.0, 6.0, 9.0, 12.0, 15.0]:
		for direction in [1.0, -1.0]:
			var planner = Planner.new()
			var early := 0.0
			var out
			for i in 240:
				var s: Array = helper._state(i / 120.0, direction * a if i > 0 else 0.0)
				out = planner.plan(s[0], s[1])
				if i == 6:
					early = out.balance.desired_com_displacement.x
			var x: float = out.balance.desired_com_displacement.x
			# Static, small-shift estimate: the rider's offset moves the combined COM by m_r x / M at the combined height.
			var reduction: float = rad_to_deg(atan(rider_mass * absf(x) / ((rider_mass + bike_mass) * system_height)))
			var row := "%.1f,%.2f,%s,%.4f,%.4f,%.4f,%.3f" % [a, rad_to_deg(atan(a / 9.81)), "left" if direction > 0 else "right",
				-direction * 0.65 * 0.15 * a / 9.81, early, x, reduction]
			for share in [0.10, 0.15, 0.25, 0.35]:
				row += ",%.4f" % Planner.lateral_target(direction * a, share)
			lines += row + "\n"
	print(lines)
	DirAccess.make_dir_recursive_absolute("res://Tests/girc_planner")
	FileAccess.open("res://Tests/girc_planner/balance_characterization.csv", FileAccess.WRITE).store_string(lines)
	helper.free() if helper is Node else null
	quit(0)
