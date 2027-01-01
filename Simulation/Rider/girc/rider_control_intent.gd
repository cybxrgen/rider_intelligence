extends RefCounted
## One timestamped snapshot of what the player ASKS and what the controls DELIVER. Kept apart from RiderDynamicState
## (measured motion): a request is never a physical measurement. NAN = unavailable, never zero.

var time: float = NAN
var valid: bool = false
## Requests (player intent), normalized.
var throttle_request: float = NAN
var throttle_rate_up: float = NAN
var throttle_rate_down: float = NAN
var brake_shared_request: float = NAN
var front_brake_request: float = NAN
var rear_brake_request: float = NAN
## Control targets per wheel: max(shared, own).
var front_target: float = NAN
var rear_target: float = NAN
## Delivered by the controls (the one progression mechanism of each control).
var throttle_delivered: float = NAN
var front_lever: float = NAN
var rear_lever: float = NAN
## Configuration.
var front_torque_max: float = NAN
var rear_torque_max: float = NAN
var front_ramp_time: float = NAN
var rear_ramp_time: float = NAN
## Delivered lever x configured maximum: a LIMIT, not an applied torque.
var front_torque_limit: float = NAN
var rear_torque_limit: float = NAN
## Measured from the brake motor impulse of the previous completed step.
var front_torque_actual: float = NAN
var rear_torque_actual: float = NAN


func read(bike, now: float):
	time = now
	var c = bike.controls
	valid = c != null
	if not valid:
		return self
	throttle_request = c.throttle_request
	throttle_rate_up = c.throttle_rate_up
	throttle_rate_down = c.throttle_rate_down
	brake_shared_request = c.brake
	front_brake_request = c.front_brake
	rear_brake_request = c.rear_brake
	front_target = maxf(c.brake, c.front_brake)
	rear_target = maxf(c.brake, c.rear_brake)
	throttle_delivered = c.throttle
	front_lever = c.front_lever
	rear_lever = c.rear_lever
	front_torque_max = c.spec.max_front_brake_torque
	rear_torque_max = c.spec.max_rear_brake_torque
	front_ramp_time = c.spec.front_brake_ramp_time
	rear_ramp_time = c.spec.rear_brake_ramp_time
	front_torque_limit = front_lever * front_torque_max
	rear_torque_limit = rear_lever * rear_torque_max
	front_torque_actual = c.last_front_brake_torque if bike.world.step_count > 0 else NAN
	rear_torque_actual = c.last_rear_brake_torque if bike.world.step_count > 0 else NAN
	return self
