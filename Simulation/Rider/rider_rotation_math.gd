extends RefCounted
## Rotation helpers shared by the rider actuators and the pose controller (M3 Stage 2.1). Pure static functions, no state, scene-tree independent.
## They used to live in RiderJointActuator as statics, which made the pose controller depend on the concrete joint-PD class.


## Rotation vector (axis * angle, rad) of a unit quaternion along the SHORTEST path (w < 0 is negated); exact for any angle < 2 PI.
## No Euler angles, no singularity; for tiny rotations r ~ 2 v.
static func rotation_vector(q: Quaternion) -> Vector3:
	if q.w < 0.0:
		q = -q
	var v: Vector3 = Vector3(q.x, q.y, q.z)
	var s: float = v.length()
	if s < 1.0e-8:
		return v * 2.0
	return v * (2.0 * atan2(s, q.w) / s)


## `value` normalised and put in the w >= 0 hemisphere (q and -q are the same rotation).
static func unit_positive(value: Quaternion) -> Quaternion:
	var q: Quaternion = value.normalized()
	return -q if q.w < 0.0 else q
