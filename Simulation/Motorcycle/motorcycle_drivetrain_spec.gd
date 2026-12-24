extends RefCounted
## Plain data and rules of the simplified powertrain (engine, clutch, gearbox, final drive) of the motorcycle: validated parameters plus the
## pure curve functions the drivetrain uses. NOT measured data: the prototype values live in MotorcyclePrototype and are labelled there.
##
## Units: rpm for engine speed in the tables, N m, kg m^2, rad/s inside the dynamics (RPM_TO_RAD converts).
##
##   rpm_points / torque_points  full-throttle (WOT) BRAKE torque of the crank (N m) at each rpm; linear interpolation, strictly
##                               increasing rpm, torque 0 at 0 rpm, constant above the last point. Power is torque x speed.
##   engine_inertia              kg m^2   crank + flywheel + clutch basket + primary gear + generator rotor, about the crank axis
##   friction_constant/viscous   N m, N m s/rad   engine friction + pumping at closed throttle: F(w) = a + b w (always opposes the rotation)
##   idle_rpm, idle_gain, idle_max_torque   idle controller: net torque max(0, gain (w_idle - w)) up to idle_max_torque (N m per rad/s, N m)
##   stall_rpm                   engine speed below which the engine stalls (no combustion; restarts with the clutch pulled in or in neutral)
##   rev_limit_start_rpm / end   combustion torque falls linearly from 1 to 0 between these speeds (soft rev limiter)
##   clutch_max_torque           N m at the crank side that the fully engaged clutch can transmit (static = dynamic, Coulomb)
##   clutch_overrun_fraction     fraction of that capacity available when the WHEEL drives the engine (slipper / back-torque limiter)
##   clutch_bite_start / end     lever travel (0 = released, 1 = fully pulled) below which the clutch is fully engaged / above which it is
##                               fully disengaged; between them the capacity falls smoothly (half cosine)
##   primary_ratio, final_ratio, gear_ratios   crank-to-clutch, sprocket-to-wheel and gearbox ratios (input turns per output turn)
##   efficiency                  fraction of the transmitted torque that reaches the wheel (the rest is a drag torque on the wheel)
##   shift_time                  s during which a gear change transmits nothing (gear momentarily neutral)
##   initial_gear                gear at construction (0 = neutral, 1..N)

const RPM_TO_RAD: float = TAU / 60.0

var rpm_points: PackedFloat64Array = PackedFloat64Array()
var torque_points: PackedFloat64Array = PackedFloat64Array()
var engine_inertia: float = 0.11
var friction_constant: float = 4.0
var friction_viscous: float = 0.01
var idle_rpm: float = 1300.0
var idle_gain: float = 1.5
var idle_max_torque: float = 35.0
var stall_rpm: float = 500.0
var rev_limit_start_rpm: float = 14300.0
var rev_limit_end_rpm: float = 14800.0
var clutch_max_torque: float = 180.0
var clutch_overrun_fraction: float = 0.35
var clutch_bite_start: float = 0.15
var clutch_bite_end: float = 0.85
var primary_ratio: float = 1.0
var final_ratio: float = 1.0
var gear_ratios: PackedFloat64Array = PackedFloat64Array()
var efficiency: float = 1.0
var shift_time: float = 0.12
var initial_gear: int = 0


func validate() -> PackedStringArray:
	var errors: PackedStringArray = PackedStringArray()
	if rpm_points.size() < 2 or rpm_points.size() != torque_points.size():
		errors.append("drivetrain: rpm_points and torque_points must have the same size, at least 2 (got %d and %d)" % [rpm_points.size(), torque_points.size()])
	else:
		for k in rpm_points.size():
			if not (is_finite(rpm_points[k]) and rpm_points[k] > 0.0):
				errors.append("drivetrain: rpm_points[%d] must be finite and > 0 (got %s)" % [k, rpm_points[k]])
			elif k > 0 and not (rpm_points[k] > rpm_points[k - 1]):
				errors.append("drivetrain: rpm_points must be strictly increasing (index %d)" % k)
			if not (is_finite(torque_points[k]) and torque_points[k] >= 0.0):
				errors.append("drivetrain: torque_points[%d] must be finite and >= 0 (got %s)" % [k, torque_points[k]])
	for pair in [["engine_inertia", engine_inertia, true], ["friction_constant", friction_constant, false], ["friction_viscous", friction_viscous, false],
			["idle_rpm", idle_rpm, true], ["idle_gain", idle_gain, false], ["idle_max_torque", idle_max_torque, false], ["stall_rpm", stall_rpm, false],
			["clutch_max_torque", clutch_max_torque, true], ["primary_ratio", primary_ratio, true], ["final_ratio", final_ratio, true], ["shift_time", shift_time, false]]:
		var strictly_positive: bool = pair[2]
		if not (is_finite(pair[1]) and (pair[1] > 0.0 if strictly_positive else pair[1] >= 0.0)):
			errors.append("drivetrain: %s must be finite and %s 0 (got %s)" % [pair[0], ">" if strictly_positive else ">=", pair[1]])
	if is_finite(stall_rpm) and is_finite(idle_rpm) and not (stall_rpm < idle_rpm):
		errors.append("drivetrain: stall_rpm must be below idle_rpm (got %s and %s)" % [stall_rpm, idle_rpm])
	if not (is_finite(rev_limit_start_rpm) and is_finite(rev_limit_end_rpm) and rev_limit_start_rpm > idle_rpm and rev_limit_end_rpm > rev_limit_start_rpm):
		errors.append("drivetrain: the rev limiter needs idle_rpm < rev_limit_start_rpm < rev_limit_end_rpm (got %s, %s, %s)" % [idle_rpm, rev_limit_start_rpm, rev_limit_end_rpm])
	if not (is_finite(clutch_overrun_fraction) and clutch_overrun_fraction >= 0.0 and clutch_overrun_fraction <= 1.0):
		errors.append("drivetrain: clutch_overrun_fraction must be in [0, 1] (got %s)" % clutch_overrun_fraction)
	if not (is_finite(clutch_bite_start) and is_finite(clutch_bite_end) and clutch_bite_start >= 0.0 and clutch_bite_end <= 1.0 and clutch_bite_start < clutch_bite_end):
		errors.append("drivetrain: the clutch needs 0 <= clutch_bite_start < clutch_bite_end <= 1 (got %s, %s)" % [clutch_bite_start, clutch_bite_end])
	if not (is_finite(efficiency) and efficiency > 0.0 and efficiency <= 1.0):
		errors.append("drivetrain: efficiency must be in (0, 1] (got %s)" % efficiency)
	if gear_ratios.is_empty():
		errors.append("drivetrain: gear_ratios must not be empty")
	for k in gear_ratios.size():
		if not (is_finite(gear_ratios[k]) and gear_ratios[k] > 0.0):
			errors.append("drivetrain: gear_ratios[%d] must be finite and > 0 (got %s)" % [k, gear_ratios[k]])
	if initial_gear < 0 or initial_gear > gear_ratios.size():
		errors.append("drivetrain: initial_gear must be in [0, %d] (got %d)" % [gear_ratios.size(), initial_gear])
	return errors


func gear_count() -> int:
	return gear_ratios.size()


## Overall ratio crank turns per wheel turn in `gear` (0 = neutral -> 0, i.e. nothing is connected).
func total_ratio(gear: int) -> float:
	if gear < 1 or gear > gear_ratios.size():
		return 0.0
	return primary_ratio * gear_ratios[gear - 1] * final_ratio


## Full-throttle brake torque (N m) at `rpm`; 0 at and below 0 rpm.
func wot_torque(rpm: float) -> float:
	var n: int = rpm_points.size()
	if n < 2 or rpm <= 0.0:
		return 0.0
	if rpm <= rpm_points[0]:
		return torque_points[0] * rpm / rpm_points[0]
	if rpm >= rpm_points[n - 1]:
		return torque_points[n - 1]
	var i: int = 1
	while rpm > rpm_points[i]:
		i += 1
	var t: float = (rpm - rpm_points[i - 1]) / (rpm_points[i] - rpm_points[i - 1])
	return lerpf(torque_points[i - 1], torque_points[i], t)


## Full-throttle brake power (kW) at `rpm`.
func power_kw(rpm: float) -> float:
	return wot_torque(rpm) * rpm * RPM_TO_RAD / 1000.0


## Engine friction + pumping torque magnitude (N m) at crank speed `omega` (rad/s, >= 0).
func friction_magnitude(omega: float) -> float:
	return friction_constant + friction_viscous * absf(omega)


## Rev-limiter factor on the combustion torque: 1 up to rev_limit_start_rpm, 0 from rev_limit_end_rpm, linear in between.
func rev_limit_factor(rpm: float) -> float:
	return clampf((rev_limit_end_rpm - rpm) / (rev_limit_end_rpm - rev_limit_start_rpm), 0.0, 1.0)


## Fraction of clutch_max_torque available at the lever position `lever` (0 released = fully engaged, 1 fully pulled).
func engagement(lever: float) -> float:
	if lever <= clutch_bite_start:
		return 1.0
	if lever >= clutch_bite_end:
		return 0.0
	var t: float = (lever - clutch_bite_start) / (clutch_bite_end - clutch_bite_start)
	return 0.5 * (1.0 + cos(PI * t))


func duplicate_spec():
	var copy = (load("res://Simulation/Motorcycle/motorcycle_drivetrain_spec.gd")).new()
	copy.rpm_points = rpm_points.duplicate()
	copy.torque_points = torque_points.duplicate()
	copy.engine_inertia = engine_inertia
	copy.friction_constant = friction_constant
	copy.friction_viscous = friction_viscous
	copy.idle_rpm = idle_rpm
	copy.idle_gain = idle_gain
	copy.idle_max_torque = idle_max_torque
	copy.stall_rpm = stall_rpm
	copy.rev_limit_start_rpm = rev_limit_start_rpm
	copy.rev_limit_end_rpm = rev_limit_end_rpm
	copy.clutch_max_torque = clutch_max_torque
	copy.clutch_overrun_fraction = clutch_overrun_fraction
	copy.clutch_bite_start = clutch_bite_start
	copy.clutch_bite_end = clutch_bite_end
	copy.primary_ratio = primary_ratio
	copy.final_ratio = final_ratio
	copy.gear_ratios = gear_ratios.duplicate()
	copy.efficiency = efficiency
	copy.shift_time = shift_time
	copy.initial_gear = initial_gear
	return copy
