extends "res://Tests/encounter_rig.gd"
## Fixture (not a test): motorcycle + rider rolling at `speed` towards one stationary bump seen only through the existing
## SceneLayer adapter and encounter estimator, observed by the GIRC shadow pipeline.

const Observer = preload("res://Simulation/Rider/girc/girc_shadow_observer.gd")
const BUMP_HEIGHT: float = 0.05
const BUMP_HALF: float = 0.25

var observer = null
var toe: float = NAN
## Time each tyre first loaded the ramp: {front, rear}. Ground truth, read from the SceneLayer's contacts.
var first_load: Dictionary = {}


func _init(speed: float = 8.0, bump_after: float = 2.5, place_bump: bool = true, observe: bool = true,
		provide: bool = true) -> void:
	super(true)
	for body in world.bodies:
		if not body.is_static():
			body.linear_velocity = Vector3(0.0, 0.0, -speed)
	for pair in [[bike.front_wheel, bike.config.front_wheel_radius], [bike.rear_wheel, bike.config.rear_wheel_radius]]:
		pair[0].angular_velocity = (pair[0].orientation * Vector3.RIGHT) * (-speed / pair[1])
	if place_bump:
		toe = bike.front_wheel.position.z - speed * bump_after
		bump(toe, BUMP_HEIGHT)
	if observe:
		observer = Observer.new()
		if provide:
			observer.attach_environment(adapter)


func step(throttle: float = 0.12, brake: float = 0.0):
	bike.controls.set_inputs(throttle, brake, 0.0)
	world.step()
	for record in layer._pairs:
		if record.wheel and record.slots[0].enabled and record.slots[0].is_touching():
			var wheel: String = "front" if record.x.body == bike.front_wheel else "rear"
			if not first_load.has(wheel):
				first_load[wheel] = world.simulation_time
	return observer.observe(bike, rider) if observer != null else null
