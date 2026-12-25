extends RefCounted
## State of the machine and rider for one step, filled in place by RiderStateObserver. Consumers only read it.
## Only what the current tasks consume is here; tyre, contact and suspension telemetry is added with the tasks that need it.
## "chassis frame": +X right, +Y up, -Z forward.

## False when a measurement is not finite: the generator then holds its previous references.
var valid: bool = false

# ---- Direct measurements ----
## World to chassis rotation.
var world_to_chassis: Quaternion
var chassis_position: Vector3
## World forward axis of the chassis.
var forward: Vector3
## rad, + left.
var lean: float = 0.0
var lean_rate: float = 0.0
## Unsigned longitudinal speed (m/s).
var speed: float = 0.0
## rad and rad/s, + left.
var steering_angle: float = 0.0
var steering_rate: float = 0.0
var airborne: bool = false
## Actual pelvis origin and torso orientation, chassis frame.
var pelvis_position: Vector3
var torso_orientation: Quaternion
var feet_attached: int = 0

# ---- Filtered estimates ----
## MINUS the chassis acceleration (m/s^2), chassis frame.
var inertial_accel: Vector3 = Vector3.ZERO
## Rate of change of inertial_accel.z.
var accel_rate: float = 0.0

# ---- Player commands (not measurements) ----
var throttle: float = 0.0
## Largest of the combined, front and rear brake commands.
var brake: float = 0.0
var steering: float = 0.0
