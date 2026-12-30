extends "res://Tests/sim_test_case.gd"
## GIRC Stage 3 planner units, synthetic states. THRESHOLDS written before the first run:
##  mirrored inputs give mirrored outputs within 1e-5; bracing is non-decreasing in deceleration; exactly 0 at or below
##  1 m/s^2; per-step change <= rate limit x dt + 1e-6; ineligible forecasts have no effect (identical output).

const Planner = preload("res://Simulation/Rider/girc/rider_task_planner.gd")
const Policy = preload("res://Simulation/Rider/girc/rider_prediction_policy.gd")
const Dynamic = preload("res://Simulation/Rider/girc/rider_dynamic_state.gd")
const Load = preload("res://Simulation/Rider/girc/gravito_inertial_load_estimator.gd")
const Prediction = preload("res://Simulation/Rider/girc/rider_prediction.gd")

const DT: float = 1.0 / 120.0


## 15 m/s heading -Z. a_left: centripetal (+ left), coordinated lean; decel: + braking.
func _state(time: float, a_left: float = 0.0, decel: float = 0.0, pitch: float = 0.0) -> Array:
	var roll: float = atan(a_left / 9.81)
	var q := Quaternion(Vector3.RIGHT, pitch) * Quaternion(Vector3.BACK, roll)
	var s = Dynamic.new()
	s.time = time
	s.put("orientation", q)
	s.put("roll", roll)
	s.put("pitch", pitch)
	s.put("forward_speed", 15.0)
	s.put("angular_velocity", q.inverse() * Vector3(0, a_left / 15.0, 0))
	s.put("angular_accel", Vector3.ZERO)
	s.put("gravity", q.inverse() * Vector3(0, -9.81, 0))
	s.put("linear_accel", q.inverse() * Vector3(-a_left, 0, decel))
	for field in ["front_contact", "rear_contact", "grip_held_right", "grip_held_left", "peg_held_right", "peg_held_left"]:
		s.put(field, true)
	s.put("seat_load", 500.0)
	for field in ["peg_load_left", "peg_load_right", "grip_load_left", "grip_load_right"]:
		s.put(field, 50.0)
	var l = Load.new()
	l.estimate(s)
	return [s, l]


## Runs a constant input until the rate limits have settled; returns the last task set.
func _settle(a_left: float, decel: float, pitch: float = 0.0, edit: Callable = Callable(), prediction = null):
	var planner := Planner.new()
	var out
	for i in 240:
		var s := _state(i * DT, a_left, decel, pitch)
		if edit.is_valid():
			edit.call(s[0])
		if prediction != null:
			prediction.time = s[0].time
		out = planner.plan(s[0], s[1], prediction)
	return out


func _forecast() -> Prediction:
	var p := Prediction.new()
	for name in p.SIGNALS:
		for k in p.HORIZONS.size():
			p.put(name, k, 1.0 if name in p.SCALARS else Vector3.ONE, 1.0)
	return p


func test_a_coordinated_turn_is_cornering_and_mirrors() -> void:
	var left = _settle(6.0, 0.0)
	var right = _settle(-6.0, 0.0)
	check(absf(left.diagnostics.apparent_gravity_chassis.x) < 1e-3, "no chassis-frame lateral load")
	check_near(left.balance.measurements.lateral_accel_left, 6.0, 1e-3, "world lateral acceleration seen")
	check_near(left.balance.desired_com_displacement.x, -0.65 * 0.15 * 6.0 / 9.81, 1e-4, "towards the inside (left)")
	check_near(right.balance.desired_com_displacement.x, -left.balance.desired_com_displacement.x, 1e-5, "mirrored")
	check_near(right.support.left_peg.role, left.support.right_peg.role, 1e-5, "mirrored outside peg")
	check(left.bracing.leg_support_demand > 0.0, "raised support demand in the leaned frame")


func test_b_bracing_follows_measured_load_only() -> void:
	var previous := 0.0
	for decel in [0.0, 0.5, 1.0, 2.0, 4.0, 6.0, 8.0, 10.0]:
		var demand: float = _settle(0.0, decel).bracing.total_demand
		check(demand >= previous - 1e-9, "monotone at %s" % decel)
		if decel <= 1.0:
			check(demand == 0.0, "none at %s" % decel)
		previous = demand
	check_near(previous, 1.0, 1e-6, "full")
	check(_settle(0.0, 0.0, 0.0864).bracing.total_demand == 0.0, "nose-up parked attitude is not braking")


func test_c_continuity_and_release() -> void:
	var planner := Planner.new()
	var last_brace := 0.0
	var last_x := 0.0
	for i in 480:
		var s := _state(i * DT, 8.0 if i >= 60 and i < 240 else 0.0, 9.0 if i >= 60 and i < 240 else 0.0)
		var out = planner.plan(s[0], s[1])
		check(absf(out.bracing.total_demand - last_brace) <= 6.0 * DT + 1e-6, "bounded demand step")
		check(absf(out.balance.desired_com_displacement.x - last_x) <= 0.5 * DT + 1e-6, "bounded COM step")
		last_brace = out.bracing.total_demand
		last_x = out.balance.desired_com_displacement.x
	check_near(last_brace, 0.0, 1e-6, "released")


func test_d_missing_contacts_and_measurements() -> void:
	var out = _settle(0.0, 6.0, 0.0, func(s): s.put("grip_held_left", false))
	check(not out.support.left_grip.available and out.support.left_grip.role == 0.0, "released grip has no role")
	var sum := 0.0
	for name in out.support:
		sum += out.support[name].role
	check_near(sum, 1.0, 1e-6, "weights over available contacts")
	check(out.bracing.trunk_demand > _settle(0.0, 6.0).bracing.trunk_demand, "trunk takes over")
	out = _settle(0.0, 6.0, 0.0, func(s): s.put("peg_held_left", false); s.put("peg_held_right", false))
	check(out.bracing.leg_support_demand == 0.0 and out.support.left_peg.role == 0.0, "no leg support requested")
	out = _settle(0.0, 6.0, 0.0, func(s): s.put_invalid("seat_load"))
	check(not out.support.seat.available and is_nan(out.support.seat.load_n), "unknown is not zero")
	var s := _state(0.0)
	s[0].put_invalid("linear_accel")
	out = Planner.new().plan(s[0], s[1])
	check(not out.state_validity and not out.balance.valid and is_nan(out.bracing.total_demand), "degrades, NAN")
	s = _state(1.0)
	var old := _state(0.5)
	check(not Planner.new().plan(s[0], old[1]).state_validity, "load from another sample is refused")


func test_e_only_approved_forecasts_exist_for_the_planner() -> void:
	var s := _state(1.0)
	var p := _forecast()
	p.time = 1.0
	var result: Dictionary = Policy.approve(p, s[0])
	var seen: Dictionary = {}
	for f in result.approved:
		seen["%s@%s" % [f.signal, f.horizon]] = true
		for key in ["signal", "time", "horizon", "value", "valid", "confidence", "rule"]:
			check(f.has(key), "record keeps " + key)
	check(seen.size() == 10, "3 position + 3 speed + 4 vertical (got %d)" % seen.size())
	check(not seen.has("speed@0.5") and not seen.has("position@1.0") and not seen.has("vertical_load@1.5"), "horizons")
	p.time = 0.5
	check(Policy.approve(p, s[0]).approved.is_empty(), "stale forecast refused")
	s[0].put("forward_speed", 40.0)
	p.time = 1.0
	check(Policy.approve(p, s[0]).approved.is_empty(), "outside envelope")
	var poisoned := _forecast()
	for name in poisoned.SIGNALS:
		for k in poisoned.HORIZONS.size():
			poisoned.put(name, k, 999.0 if name in poisoned.SCALARS else Vector3(999, 999, 999), 1.0)
	var plain = _settle(3.0, 3.0)
	var fed = _settle(3.0, 3.0, 0.0, Callable(), poisoned)
	for key in ["balance", "posture", "bracing", "support"]:
		check(str(plain.get(key)) == str(fed.get(key)), "no forecast value reaches " + key)


func test_f_event_readiness_and_ownership() -> void:
	var p := Prediction.new()
	var e := Prediction.Event.new()
	e.id = 7
	e.time_to_contact = 0.6
	e.height = 0.08
	e.confidence = 1.0
	e.observations = 3
	e.usable = true
	e.accepted = true
	e.known = true
	p.events.append(e)
	p.environment_status = "ENCOUNTERS"
	var out = _settle(0.0, 0.0, 0.0, Callable(), p)
	check(out.posture.stand > 0.5 and out.event_readiness.event_identity == 7, "ready for the event")
	check(_settle(0.0, 0.0, 0.0, func(s): s.put("peg_held_left", false), p).posture.stand == 0.0, "needs both pegs")
	e.usable = false
	check(_settle(0.0, 0.0, 0.0, Callable(), p).posture.stand == 0.0, "unusable event ignored")
	var none = _settle(0.0, 0.0)
	check(not none.event_readiness.validity and is_nan(none.event_readiness.standing_readiness), "no environment: unavailable")
	var planner := Planner.new()
	var a := _state(0.0)
	var first = planner.plan(a[0], a[1])
	var b := _state(DT, 5.0, 5.0)
	planner.plan(b[0], b[1])
	check(first.timestamp == 0.0 and first.bracing.total_demand == 0.0, "published sets are not mutated later")


func test_g_balance_follows_the_documented_mapping() -> void:
	var previous := 0.0
	for a in [0.0, 1.6, 3.0, 6.0, 9.0, 12.0, 15.0]:
		var left: float = _settle(a, 0.0).balance.desired_com_displacement.x
		var right: float = _settle(-a, 0.0).balance.desired_com_displacement.x
		var expected: float = -minf(0.65 * 0.15 * a / 9.81, 0.12)
		check_near(left, expected, 1e-4, "formula at %s" % a)
		check_near(right, -left, 1e-5, "mirrored at %s" % a)
		check(left <= previous + 1e-9, "monotone at %s" % a)
		previous = left
	check_near(previous, -0.12, 1e-6, "cap")
	check_near(Planner.lateral_target(1.6), -0.015902, 1e-5, "1.6 m/s^2 is 1.6 cm, not 2")
	check_near(Planner.lateral_target(2.0 * 9.81 / 9.75), -0.02, 1e-5, "2 cm needs a = 0.02 g / (h s)")


func test_h_unknown_environment_is_unavailable_not_zero() -> void:
	var p := Prediction.new()
	var out = _settle(0.0, 0.0, 0.0, Callable(), p)
	check(not out.event_readiness.validity and is_nan(out.event_readiness.standing_readiness) and is_nan(out.posture.stand), "UNKNOWN")
	check(is_finite(out.posture.neutral), "other posture objectives remain")
	p.environment_status = "CLEAR"
	out = _settle(0.0, 0.0, 0.0, Callable(), p)
	check(out.event_readiness.validity and out.event_readiness.standing_readiness == 0.0 and out.posture.stand == 0.0, "CLEAR is zero")


func test_i_lean_and_braking_suppress_readiness() -> void:
	var p := Prediction.new()
	var e := Prediction.Event.new()
	e.id = 1
	e.time_to_contact = 0.6
	e.height = 0.08
	e.confidence = 1.0
	e.observations = 3
	e.usable = true
	e.accepted = true
	p.events.append(e)
	p.environment_status = "ENCOUNTERS"
	var upright = _settle(0.0, 0.0, 0.0, Callable(), p)
	var leaned = _settle(9.0, 0.0, 0.0, Callable(), p)
	check(leaned.event_readiness.standing_readiness == 0.0 and upright.posture.stand > 0.5, "lean gate")
	var braked = _settle(0.0, 8.0, 0.0, Callable(), p)
	check(braked.posture.stand < 1e-6 and braked.event_readiness.standing_readiness > 0.5, "braking removes the stand objective")


func test_j_hazard_gate_and_balance_contributions() -> void:
	var p := Prediction.new()
	var e := Prediction.Event.new()
	e.accepted = true
	e.observations = 1
	e.intervals = [Vector2(0.6, 0.65)]
	p.events.append(e)
	check(Policy.vertical_hazard(p) != "", "one observation in the window blocks")
	e.intervals = [Vector2(1.3, 1.35)]
	check(Policy.vertical_hazard(p) == "", "beyond the window")
	e.intervals = [Vector2(-0.5, -0.4)]
	check(Policy.vertical_hazard(p) == "", "already cleared")
	e.intervals = [Vector2(-0.1, INF)]
	check(Policy.vertical_hazard(p) != "", "still on it")
	e.accepted = false
	check(Policy.vertical_hazard(p) == "", "not accepted (no source attached)")
	p.environment_attached = true
	check("UNKNOWN" in Policy.vertical_hazard(p), "attached and unknown")

	# A ramp of lateral acceleration: the 50 ms trend lead is visible and adds up.
	var planner := Planner.new()
	var out
	for i in 120:
		var s := _state(i * DT, 3.0 * i * DT)
		out = planner.plan(s[0], s[1])
	var c: Dictionary = out.balance.contributions
	check_near(c.lateral_trend, 3.0, 0.02, "trend")
	check_near(c.trend_contribution, 0.15, 0.002, "lead")
	check_near(c.effective_lateral, c.lateral_accel_left + c.trend_contribution, 1e-6, "adds up")
	check_near(c.target_x, Planner.lateral_target(c.effective_lateral), 1e-6, "target from effective input")
	check_near(c.target_x - c.target_from_measured_x, -0.0975 * c.trend_contribution / 9.81, 1e-6, "lead's share")
