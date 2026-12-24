extends "res://Tests/sim_test_case.gd"
## Generic PID controller (M2.6): expectations from the formula out = clamp(kp e + I + kd de/dt), I += ki e dt.

const Pid = preload("res://Simulation/Core/pid_controller.gd")
const DT: float = 1.0 / 120.0


func test_proportional_integral_and_derivative_terms() -> void:
	var p = Pid.new(2.0, 0.0, 0.0)
	check_near(p.update(0.5, DT), 1.0, 1.0e-12, "P: kp * e")
	var i = Pid.new(0.0, 3.0, 0.0)
	var out: float = 0.0
	for k in 120:
		out = i.update(1.0, DT)
	check_near(i.integral, 3.0 * 1.0 * 120 * DT, 1.0e-9, "I: ki * integral of e")
	check_near(out, 3.0 * 119 * DT, 1.0e-9, "I: the output uses the integral accumulated before this sample")
	var d = Pid.new(0.0, 0.0, 4.0)
	check_near(d.update(1.0, DT, -2.0), -8.0, 1.0e-12, "D: explicit error rate")
	var f = Pid.new(0.0, 0.0, 1.0)
	check_near(f.update(1.0, DT), 0.0, 1.0e-12, "D: finite difference is 0 on the first sample (no kick)")
	check_near(f.update(1.5, DT), 0.5 / DT, 1.0e-9, "D: finite difference of consecutive errors")


func test_output_limit_anti_windup_and_reset() -> void:
	var p = Pid.new(10.0, 5.0, 0.0, 1.0)
	for k in 600:
		p.update(1.0, DT)
	check_near(p.last_output, 1.0, 1.0e-12, "the output is bounded")
	check(p.integral < 1.0e-9 + 1.0 and p.integral >= 0.0, "anti-windup: the integral never exceeds the output bound (%s)" % p.integral)
	# Error reverses: with a wound-up integral the output would stay saturated for a long time; here it leaves the bound at once.
	check(p.update(-1.0, DT) < 1.0, "after the error reverses the output leaves the saturation immediately")
	p.reset()
	check(p.integral == 0.0 and p.last_output == 0.0, "reset clears the state")
	check(not Pid.new(-1.0, 0.0, 0.0).validate().is_empty() and Pid.new(1.0, 1.0, 1.0, 5.0).validate().is_empty(), "negative gains are invalid")
