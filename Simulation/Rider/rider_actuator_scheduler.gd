extends RefCounted
## Decides the lumbar / hip / knee gain scales from the effective gravity and the lift. It never touches an actuator:
## RiderController.apply_gain_schedule() validates and applies each scale to the BUILT gains, so nothing accumulates.

const JOINTS: Array = ["lumbar", "hip_r", "hip_l", "knee_r", "knee_l"]

## Scale from the effective gravity |g - a|, of the last step.
var gain_scale: float = 1.0
## Per joint: requested kp scale and whether the controller accepted it.
var requested: Dictionary = {}
var accepted: Dictionary = {}


func setup(controller) -> void:
	for joint_name in JOINTS:
		controller.register_gain_schedule(joint_name)
		requested[joint_name] = 1.0
		accepted[joint_name] = true


func schedule(controller, tune, effective_accel: Vector3, lift: float) -> void:
	var load_excess: float = Vector3(effective_accel.x, -9.81, effective_accel.z).length() - 9.81
	gain_scale = lerpf(tune.gain_scale_min, tune.gain_scale_max, smoothstep(0.0, tune.gain_full_load, load_excess))
	for joint_name in JOINTS:
		# The legs stiffen further while they lift the pelvis; the lumbar does not.
		var scale: float = gain_scale * (1.0 if joint_name == "lumbar" else 1.0 + tune.lift_stiffness * lift)
		requested[joint_name] = scale
		accepted[joint_name] = controller.apply_gain_schedule(joint_name, scale, sqrt(maxf(scale, 0.0)))
