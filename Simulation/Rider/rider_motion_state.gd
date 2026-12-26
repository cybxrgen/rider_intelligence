extends RefCounted
## Planar motion of the motorcycle at one instant: the only input of RiderTrajectoryPredictor. Physical measurements and
## filtered estimates of them; no player command appears here. World coordinates.

## False when something needed is not finite.
var valid: bool = false
## Lowest points of the tyre centrelines (wheel radius below each hub, in the wheel plane).
var rear_contact: Vector3 = Vector3.ZERO
var front_contact: Vector3 = Vector3.ZERO
## Unit horizontal forward axis of the chassis.
var heading: Vector3 = Vector3.FORWARD
## Horizontal velocity of the chassis frame at the rear contact point (m/s). Wheel spin is not part of it.
var velocity: Vector3 = Vector3.ZERO
## Rate of change of the heading angle (rad/s, + left), low-pass filtered, and as measured.
var yaw_rate: float = 0.0
var yaw_rate_raw: float = 0.0
## RMS of (raw - filtered) yaw rate (rad/s).
var yaw_noise: float = 0.0
## Filtered rate of change of yaw_rate (rad/s^2).
var yaw_accel: float = 0.0
## Filtered acceleration of the rear contact point along its velocity (m/s^2, + speeding up).
var long_accel: float = 0.0
## False until long_accel may be used; the predictor then assumes constant speed.
var long_accel_reliable: bool = false
## RMS of (raw - filtered) longitudinal acceleration (m/s^2).
var accel_noise: float = 0.0
## Uninterrupted measurement time behind the filtered values (s).
var history: float = 0.0
## rad and rad/s, + left.
var lean: float = 0.0
var lean_rate: float = 0.0
## Both tyres clear of the ground.
var airborne: bool = false
## At least one tyre clear of the ground (wheelie, stoppie, airborne).
var wheel_lifted: bool = false
