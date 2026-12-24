extends SceneTree
const P = preload("res://Simulation/Motorcycle/motorcycle_prototype.gd")
func _initialize() -> void:
	var c = P.config_with_tires()
	var out := {}
	for s in c.body_specs():
		out[s.body_name] = {"pos": [s.position.x, s.position.y, s.position.z], "q": [s.orientation.x, s.orientation.y, s.orientation.z, s.orientation.w]}
	var j := {}
	for n in ["steering_head","swingarm_pivot","front_axle","rear_axle","fork_travel"]:
		var js = c.get(n); j[n] = {"p": [js.point.x, js.point.y, js.point.z], "a": [js.axis.x, js.axis.y, js.axis.z]}
	var d := {"bodies": out, "joints": j, "fr": c.front_wheel_radius, "rr": c.rear_wheel_radius, "fw": c.front_wheel_width, "rw": c.rear_wheel_width}
	var f := FileAccess.open("/home/claude/cfg.json", FileAccess.WRITE); f.store_string(JSON.stringify(d)); f.close()
	quit()
