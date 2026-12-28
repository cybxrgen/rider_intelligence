extends "res://Tests/sim_test_case.gd"
## Stage 3B-b.1: the diagnostic probe is read only, its control modes are exact no-ops where nothing differs, and the
## alignment of the historical ay50 is what the report states. Measured sensitivity figures are NOT tested here.

const Probe = preload("res://Tools/rider_sensitivity_probe.gd")
const Baseline = preload("res://Tools/rider_bump_baseline.gd")
const Renderer = preload("res://Simulation/Presentation/simulation_renderer.gd")

const SECONDS: float = 0.6


func _go(script, mode: String, hz: int, tape: Array = []) -> Dictionary:
	var tool_instance = script.new()
	tool_instance._renderer = Renderer.new()
	tool_instance.duration = SECONDS
	tool_instance.audit_predictions = false
	if script == Probe:
		tool_instance.mode = mode
		tool_instance.tape = tape
		tool_instance.tape_dt = 1.0 / hz
	# Toe reached at 0.3 s, so the short run includes bump contact.
	var run: Dictionary = tool_instance._run(5.0, 0.05, 1.0 / hz, 10, 0.3)
	var out: Dictionary = {"rows": run.rows, "recording": tool_instance.recording if script == Probe else []}
	tool_instance._renderer.free()
	tool_instance.free()
	return out


## Largest difference over the columns both tools write (0.0 means identical values).
func _difference(a: Array, b: Array) -> float:
	if a.size() != b.size():
		return INF
	var worst: float = 0.0
	for i in a.size():
		for key in a[i]:
			if not str(key).begins_with("d_"):
				worst = maxf(worst, absf(float(a[i][key]) - float(b[i][key])))
	return worst


func test_a_instrumentation_is_read_only() -> void:
	for hz in [120, 240]:
		check(_difference(_go(Baseline, "", hz).rows, _go(Probe, "normal", hz).rows) == 0.0, "%d Hz: probe equals baseline" % hz)


func test_b_control_modes_are_no_ops_at_the_reference() -> void:
	var normal: Dictionary = _go(Probe, "normal", 120)
	for mode in ["hold_ref", "hold_all"]:
		check(_difference(normal.rows, _go(Probe, mode, 120).rows) == 0.0, "%s at 120 Hz" % mode)
	for mode in ["replay", "replay_body"]:
		check(_difference(normal.rows, _go(Probe, mode, 120, normal.recording).rows) == 0.0, "%s of its own tape" % mode)


func test_c_historical_ay50_is_the_centred_50_ms_value_one_step_earlier() -> void:
	for hz in [120, 240]:
		var rows: Array = _go(Probe, "normal", hz).rows
		var half: int = roundi(0.025 * hz)
		var worst: float = 0.0
		for i in range(half + 1, rows.size() - half):
			var centred_earlier: float = (rows[i - 1 + half].d_torso_vel_y - rows[i - 1 - half].d_torso_vel_y) / (2.0 * half / hz)
			worst = maxf(worst, absf(rows[i].torso_ay50 - centred_earlier))
		check(worst < 1.0e-3, "%d Hz: offset is exactly one step (worst %f m/s^2)" % [hz, worst])
