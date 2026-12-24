extends "res://Simulation/Rider/rider_muscle_actuator.gd"
## M3 Stage 3A.3 DIAGNOSTIC ONLY. A muscle actuator with switchable isolation modes; never used by production code.
## With every mode off, apply() performs the FORMER endpoint-force calculation; set as_couple to match the current production torque pair.
var freeze_at := INF      # s: from this time the selected quantities are held at their mean of the preceding 0.25 s
var freeze: String = ""   # any of: request, activation, tension, force, nofv, nofl
var hold := 1             # recompute the selected quantity only every `hold` steps (lower update rate at a smaller dt)
var as_couple := false # DIAGNOSTIC: same activation and tensions, applied as a pure joint couple (no endpoint forces)
var hold_what: String = ""  # request | activation | force
var replay: Array = []    # per step [F_f, P_f_o, P_f_i, F_e, P_e_o, P_e_i] recorded from another run
var tape: Array = []
var time := 0.0
var steps := 0
var net_force_err := 0.0  # N: |sum of the forces this actuator added to the two bodies|
var _hist: Array = []
var _held: Dictionary = {}

func apply(dt: float) -> bool:
	_sync_activation()
	if not measure():
		return false
	_update_geometry()
	refresh_supported_range()
	var frozen := time >= freeze_at
	var keep := hold > 1 and steps % hold != 0
	var f0: Vector3 = body_parent.force_accumulator + body_child.force_accumulator
	for m in [flexor, extensor]:
		if frozen and m.geometry_ok and (freeze.contains("nofv") or freeze.contains("nofl")):
			if freeze.contains("nofv"): m.force_velocity = 1.0
			if freeze.contains("nofl"): m.force_length = 1.0
			m.capacity = m.max_force * m.force_length * m.force_velocity
			m.torque_capacity = m.moment_arm * m.capacity
	desired_torque = clampf(kp * error_angle + kd * (target_velocity - actual_rate), -max_torque, max_torque)
	if frozen and freeze.contains("request"):
		desired_torque = _mean(0)
	elif keep and hold_what == "request":
		desired_torque = _held.request
	_held.request = desired_torque
	var commands: Vector2 = recruit(desired_torque, flexor.torque_capacity, extensor.torque_capacity, recruitment_lambda)
	var k := 0
	for m in [flexor, extensor]:
		m.stage_activation(commands.x if k == 0 else commands.y, dt * (hold if hold_what == "activation" else 1))
		if frozen and freeze.contains("activation"):
			m.pending_activation = _mean(1 + k)
		elif keep and hold_what == "activation":
			m.pending_activation = m.activation
		m.tension = maxf(0.0, m.pending_activation * m.capacity) if m.geometry_ok else 0.0
		if frozen and freeze.contains("tension"):
			m.tension = _mean(3 + k)
		var force: Vector3 = m.direction * m.tension
		if frozen and freeze.split(",").has("force"):
			force = _mean(5 + k)
		elif keep and hold_what == "force":
			force = _held[k]
		_held[k] = force
		var po: Vector3 = m.origin_world
		var pi_: Vector3 = m.insertion_world
		if steps < replay.size():
			force = replay[steps][3 * k]
			po = replay[steps][3 * k + 1]
			pi_ = replay[steps][3 * k + 2]
		if force != Vector3.ZERO and not as_couple:
			m.origin_body.apply_force_at_point(force, po)
			m.insertion_body.apply_force_at_point(-force, pi_)
		_held["out%d" % k] = [force, po, pi_]
		k += 1
	if as_couple:
		var tq: Vector3 = joint.world_axis_a() * (flexor.moment_arm * flexor.tension + extensor.moment_arm * extensor.tension)
		body_child.apply_torque(tq)
		body_parent.apply_torque(-tq)
	net_force_err = (body_parent.force_accumulator + body_child.force_accumulator - f0).length()
	tape.append(_held.out0 + _held.out1)
	if not frozen:
		_hist.append([desired_torque, flexor.pending_activation, extensor.pending_activation, flexor.tension, extensor.tension,
			_held.out0[0], _held.out1[0]])
		if _hist.size() > int(round(0.25 / dt)):
			_hist.pop_front()
	generalized_torque = flexor.moment_arm * flexor.tension + extensor.moment_arm * extensor.tension
	time += dt
	steps += 1
	_pending_step = world_step
	_has_pending = true
	return true

func _mean(i: int):
	var s = _hist[0][i]
	for n in range(1, _hist.size()):
		s += _hist[n][i]
	return s / float(_hist.size())
