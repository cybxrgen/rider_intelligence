extends "res://Simulation/Core/sim_force_provider.gd"
## Debug only: applies NO force. Registered in the SimWorld so the GIRC shadow observer runs exactly once per fixed step
## (seeing the state the previous step produced), independent of the display rate. Also feeds the recorder.

const Observer = preload("res://Simulation/Rider/girc/girc_shadow_observer.gd")
const Recorder = preload("res://Simulation/Debug/girc_recorder.gd")

var observer: Observer = Observer.new()
var recorder: Recorder = Recorder.new()
var bike = null
var rider = null
## Driver inputs, stored beside samples as CONTEXT only. The observer never sees them.
var record_us: int = 0


func _init(p_bike = null, p_rider = null) -> void:
	bike = p_bike
	rider = p_rider


func apply_forces(_dt: float, _config) -> void:
	if bike == null or bike.world.step_count == 0:
		return
	observer.observe(bike, rider)
	record_us = 0
	if recorder.recording and bike.world.step_count % recorder.SAMPLE_STRIDE == 0:
		var started: int = Time.get_ticks_usec()
		recorder.add(observer.snapshot(), context())
		record_us = Time.get_ticks_usec() - started


func context() -> Dictionary:
	var c = bike.controls
	return {} if c == null else {"throttle": c.throttle, "brake": c.brake, "steering_command": c.steering}
