extends "res://Simulation/Solver/contact_constraint.gd"
## One-point contact whose geometry is supplied each fixed step by the scene geometry layer (SceneLayer). It IS the generic ContactConstraint
## (unilateral normal + isotropic Coulomb friction, solved by the unchanged solver); this class only re-seats the anchors and the normal from
## `supplier` in prepare(), exactly like BoxGroundContact does for its corner, and takes no part while the feature is far (same speculative
## criterion: gap <= activation_distance + approach * dt). An inactive slot discards its warm start and adds no impulse.
## supplier: Callable() -> {valid: bool, pa: world point on body A's surface, pb: world point of body B, n: unit normal A -> B, mu: float}.

var supplier: Callable = Callable()
## Keeps the supplier's target object alive (a Callable does not hold a RefCounted target).
var owner_ref = null
var activation_distance: float = 0.02
var contact_active: bool = false


func _init(p_body_a: SimRigidBody, p_body_b: SimRigidBody, p_supplier: Callable) -> void:
	supplier = p_supplier
	super(p_body_a, p_body_b, Vector3.ZERO, Vector3.ZERO, Vector3.UP, 0.5)


func prepare(dt: float, config) -> void:
	var g: Dictionary = supplier.call() if supplier.is_valid() else {"valid": false}
	var active: bool = g.get("valid", false)
	if active:
		var pa: Vector3 = g.pa
		var pb: Vector3 = g.pb
		var n: Vector3 = g.n
		active = pa.is_finite() and pb.is_finite() and n.is_finite()
		if active:
			var approach: float = maxf(0.0, -n.dot(body_b.velocity_at_point(pb) - body_a.velocity_at_point(pa)))
			active = n.dot(pb - pa) <= activation_distance + approach * dt
		if active:
			var inv_a: Quaternion = body_a.orientation.inverse()
			local_anchor_a = inv_a * (pa - body_a.position)
			local_anchor_b = body_b.orientation.inverse() * (pb - body_b.position)
			local_normal_a = (inv_a * n).normalized()
			friction = g.mu
	if not active:
		contact_active = false
		reset_warm_start()
		for row in rows:
			row.effective_mass = 0.0
			row.split_enabled = false
		return
	contact_active = true
	super.prepare(dt, config)


func solve_iteration() -> void:
	if contact_active:
		super.solve_iteration()


func solve_split_iteration() -> void:
	if contact_active:
		super.solve_split_iteration()


func finish() -> void:
	if contact_active:
		super.finish()
