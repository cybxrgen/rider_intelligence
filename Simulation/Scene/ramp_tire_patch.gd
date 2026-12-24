extends "res://Simulation/Motorcycle/tire_patch_normal_support.gd"
## The wheel's distributed tyre patch (TirePatchNormalSupport, UNCHANGED) against a static RAMP. The patch works on one plane; a ramp is a finite
## convex solid, so each step the plane is re-seated on the ramp's feature nearest to the hub (the tangent plane of the surface offset by the hub
## distance: the face plane over a face, a smoothly rotating normal over an edge). Everything else (compliance, damping, traction, rolling
## resistance, the solver) is the existing code. Not near, or the plane almost parallel to the axle (a side hit, where the tyre frame is
## degenerate): the patch takes no part (the collision boxes and the ground patch are unaffected).

const Shape = preload("res://Simulation/Scene/scene_shape.gd")
const MAX_AXIAL: float = 0.8
const MARGIN: float = 0.02

var ramp_size: Vector3 = Vector3.ONE


func prepare(dt: float, config) -> void:
	var r: Dictionary = Shape.closest_world(Shape.Kind.RAMP, ramp_size, body_a.position, body_a.orientation, body_b.position)
	var axle: Vector3 = body_b.orientation * Vector3.RIGHT
	if not (r.p.is_finite() and r.d <= wheel_radius + MARGIN and absf(r.n.dot(axle)) <= MAX_AXIAL):
		contact_active = false
		reset_warm_start()
		_clear_state()
		return
	plane_point = r.p
	plane_normal = r.n
	super.prepare(dt, config)
