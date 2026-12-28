extends RefCounted
## Manoeuvres for measuring the trajectory predictor (not a test file). TUNING is used to choose parameters; HELD_OUT
## (other speeds, amplitudes, timings and turn directions) only to report them. Steering is the rider's command.
## Each entry: {name, group, speed, gear, run (s), from, to (window of prediction starts, s), command(t)}.


static func _case(name: String, group: String, speed: float, from: float, to: float, command: Callable, gear: int = 0) -> Dictionary:
	return {"name": "%s %d m/s" % [name, roundi(speed)], "group": group, "speed": speed, "gear": gear, "run": to + 2.2,
		"from": from, "to": to, "command": command}


## Steering `amount` while a <= t < b, straight otherwise.
static func _pulse(amount: float, a: float, b: float) -> Callable:
	return func(t: float) -> Array: return [0.15, 0.0, amount if t >= a and t < b else 0.0]


static func _reversal(amount: float, a: float, b: float, c: float) -> Callable:
	return func(t: float) -> Array: return [0.15, 0.0, 0.0 if t < a or t >= c else (amount if t < b else -amount)]


static func _build(speeds: Array, steer: float, on: float, off: float, throttle: float, brake: float, period: float) -> Array:
	var list: Array = []
	for v in speeds:
		list.append(_case("straight", "straight", v, 1.0, 5.0, func(_t): return [0.15, 0.0, 0.0]))
		list.append(_case("steady turn", "steady turn", v, 4.0, 7.0, _pulse(steer, 0.5, 20.0)))
		list.append(_case("corner entry", "entry", v, on - 0.5, on + 1.5, _pulse(steer, on, 20.0)))
		list.append(_case("corner exit", "exit", v, off - 0.5, off + 1.5, _pulse(steer, 0.5, off)))
		list.append(_case("reversal", "reversal", v, 2.5, 6.0, _reversal(steer, 0.8, on + 1.5, off + 2.0)))
		list.append(_case("slalom", "slalom", v, 2.0, 7.0, func(t): return [0.15, 0.0, 0.8 * steer * sin(TAU * t / period)]))
		list.append(_case("brake", "braking", v, 1.0, 5.0, func(t): return [0.0, 0.0 if t < on else brake, 0.0]))
		list.append(_case("accelerate", "accelerating", v, 1.0, 5.0, func(t): return [0.0 if t < on else throttle, 0.0, 0.0], 2 if v < 14.0 else (4 if v < 22.0 else 5)))
		list.append(_case("brake in turn", "brake in turn", v, 3.0, 6.0, func(t): return [0.0, 0.0 if t < off else brake * 0.7, steer]))
	return list


static func tuning() -> Array:
	return _build([8.0, 15.0, 25.0], 0.6, 2.0, 4.5, 0.6, 0.3, 4.0)


static func held_out() -> Array:
	return _build([11.0, 20.0, 30.0], -0.45, 2.4, 4.9, 0.4, 0.45, 3.2)


## GIRC Stage 2.1 held-out set, written before any Stage 2.1 candidate was compared. Speeds, amplitudes and timings appear in
## neither set above; both turn directions; `ramp` (s) varies the steering/roll transient; braking starts before, with and
## after corner entry. Nothing may be chosen on these.
static func held_out_lateral() -> Array:
	var list: Array = []
	var variants: Array = [
		{"v": 9.5, "steer": 0.5, "on": 1.7, "off": 4.2, "ramp": 0.25, "brake": 0.25, "throttle": 0.5, "lead": -0.3, "period": 3.6},
		{"v": 17.5, "steer": -0.7, "on": 2.2, "off": 5.1, "ramp": 0.0, "brake": 0.35, "throttle": 0.7, "lead": 0.0, "period": 2.8},
		{"v": 27.0, "steer": 0.35, "on": 2.6, "off": 4.6, "ramp": 0.6, "brake": 0.2, "throttle": 0.3, "lead": 0.4, "period": 4.6},
	]
	for c in variants:
		var v: float = c.v
		var steer: float = c.steer
		var on: float = c.on
		var off: float = c.off
		var ramp: float = c.ramp
		var brake: float = c.brake
		var throttle: float = c.throttle
		var lead: float = c.lead
		var period: float = c.period
		var gear: int = 2 if v < 14.0 else (4 if v < 22.0 else 5)
		# 0 before a, 1 after it, over `ramp` seconds.
		var step := func(t: float, a: float) -> float:
			return clampf((t - a) / ramp, 0.0, 1.0) if ramp > 0.0 else (1.0 if t >= a else 0.0)
		list.append(_case("straight", "straight", v, 1.0, 5.0, func(_t): return [0.12, 0.0, 0.0]))
		list.append(_case("steady turn", "steady turn", v, 4.0, 7.0, func(t): return [0.15, 0.0, steer * step.call(t, 0.6)]))
		list.append(_case("corner entry", "entry", v, on - 0.5, on + 1.5, func(t): return [0.15, 0.0, steer * step.call(t, on)]))
		list.append(_case("corner exit", "exit", v, off - 0.5, off + 1.5,
			func(t): return [0.15, 0.0, steer * (step.call(t, 0.5) - step.call(t, off))]))
		list.append(_case("reversal", "reversal", v, 2.5, 6.0,
			func(t): return [0.15, 0.0, steer * (step.call(t, 1.0) - 2.0 * step.call(t, on + 1.1) + step.call(t, off + 1.6))]))
		list.append(_case("slalom", "slalom", v, 2.0, 7.0, func(t): return [0.15, 0.0, 0.7 * steer * sin(TAU * t / period)]))
		list.append(_case("brake", "braking", v, 1.0, 5.0, func(t): return [0.0, 0.0 if t < on else brake, 0.0]))
		list.append(_case("accelerate", "accelerating", v, 1.0, 5.0, func(t): return [0.0 if t < on else throttle, 0.0, 0.0], gear))
		list.append(_case("brake in turn", "brake in turn", v, on - 0.5, on + 2.5,
			func(t): return [0.0, brake * 0.7 if t >= on + lead else 0.0, steer * step.call(t, on)]))
	return list
