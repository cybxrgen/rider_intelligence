extends "res://Simulation/Solver/sim_constraint.gd"
## Implicit drive of one RiderJointActuator. The same PD law (kp, kd, max_torque) as a soft angular row (hinge) or three rows (ball),
## solved together with the joints, grips and contacts: equal and opposite angular impulses on parent and child only. Because the law is
## evaluated at the END-of-step velocity it is stable for any kp / kd, so no inertia clamp has to cut the damping.
##   gamma = 1 / (dt (kd + dt kp)),   Cdot = (w_child - w_parent).n - target_velocity.n - kp e.n / (kd + dt kp)
## |accumulated impulse| <= max_torque dt. Applies nothing in a step the actuator did not arm().

var actuator_ref: WeakRef
var _armed: bool = false
var _active: bool = false
var _axes: Array = []
var _error: Vector3 = Vector3.ZERO
var _velocity: Vector3 = Vector3.ZERO
var _kp: float = 0.0
var _kd: float = 0.0
var _max_impulse: float = 0.0
var _dt: float = 0.0


func _init(p_actuator, p_body_a, p_body_b, row_count: int) -> void:
	super(p_body_a, p_body_b)
	actuator_ref = weakref(p_actuator)
	_axes.resize(row_count)
	for i in row_count:
		add_row()


## Stores this step's request. `axes`: the world directions of the rows; `error` and `velocity` (target relative rate): world vectors.
func arm(axes: Array, error: Vector3, velocity: Vector3, kp: float, kd: float, max_torque: float, dt: float) -> void:
	for i in _axes.size():
		_axes[i] = axes[i]
	_error = error
	_velocity = velocity
	_kp = kp
	_kd = kd
	_max_impulse = max_torque * dt
	_dt = dt
	_armed = true


func _update_rows(_step_dt: float, _config) -> void:
	_active = _armed and _kd + _dt * _kp > 0.0
	_armed = false
	var gain: float = _kd + _dt * _kp
	for i in rows.size():
		var row = rows[i]
		var limit: float = _max_impulse if _active else 0.0
		row.min_impulse = -limit
		row.max_impulse = limit
		if not _active:
			continue
		var axis: Vector3 = _axes[i]
		row.angular_a = -axis
		row.angular_b = axis
		row.softness = 1.0 / (_dt * gain)
		row.bias = -_velocity.dot(axis) - _kp * _error.dot(axis) / gain


func solve_iteration() -> void:
	if not _active:
		return
	for row in rows:
		row.solve()
	if rows.size() < 3:
		return
	# The torque limit bounds the vector, not each component.
	var total := Vector3(rows[0].accumulated_impulse, rows[1].accumulated_impulse, rows[2].accumulated_impulse)
	var length: float = total.length()
	if length > _max_impulse:
		var scale: float = _max_impulse / length
		for row in rows:
			var excess: float = row.accumulated_impulse * (scale - 1.0)
			row.apply_impulse(excess)
			row.accumulated_impulse += excess


func finish() -> void:
	var actuator = actuator_ref.get_ref()
	if actuator == null or not _active:
		return
	var torque := Vector3.ZERO
	for row in rows:
		torque += row.angular_b * (row.accumulated_impulse / _dt)
	actuator.torque = torque
	actuator.torque_magnitude = rows[0].accumulated_impulse / _dt if rows.size() == 1 else torque.length()
	actuator.saturated = absf(actuator.torque_magnitude) >= 0.999 * _max_impulse / _dt
