extends "res://Tests/sim_test_case.gd"
## M3 Stage 3A.1 acceptance: what the muscle elbow costs the OTHER 13 joints (wrists included) against the PD elbow, on the held-motorcycle
## fixture (Tests/muscle_rig.gd). Thresholds: p95 error <= PD + 0.05 rad, peak <= PD + 0.10 rad. The 0.35 rad absolute
## guard applies to the non-wrist joints; the PD rider's own wrists reach about 0.8 rad, so wrists are judged by the paired limits only.
## The simulation is deterministic, so repeat-to-repeat variability is zero.
## KNOWN FAILING at delivery for shoulder_r (ARCHITECTURE.md, "M3 Stage 3A.1"): do not loosen; it blocks another muscle joint.

const MuscleRig = preload("res://Tests/muscle_rig.gd")
const Hardening = preload("res://Tests/test_rider_muscle_hardening.gd")


func test_no_other_joint_degrades_against_the_matched_pd() -> void:
	for target in [0.0, 0.3, -0.3]:
		var runs: Dictionary = {}
		for muscle in [false, true]:
			var builder = Hardening.new()
			var rig: Dictionary = builder._rig(muscle)
			MuscleRig.hold_motorcycle(rig.world, rig.bike, rig.controller)
			runs[muscle] = MuscleRig.run(rig, target)
			check(runs[muscle].ok and runs[muscle].fault == "" and runs[muscle].grips == 2, "target %s muscle %s: no fault, both grips" % [target, muscle])
		var compared: int = 0
		for name in runs[true].errors:
			if name == "elbow_r":
				continue
			compared += 1
			if not name.begins_with("wrist"):
				check(runs[true].errors[name].max() < 0.35, "target %+.1f %s: absolute guard 0.35 rad (%.3f)" % [target, name, runs[true].errors[name].max()])
			var m: Array = runs[true].errors[name]
			var p: Array = runs[false].errors[name]
			var d95: float = MuscleRig.percentile95(m) - MuscleRig.percentile95(p)
			var peak: float = m.max() - p.max()
			check(d95 <= 0.05, "target %+.1f %s: p95 %+.3f rad above PD (limit 0.05)" % [target, name, d95])
			check(peak <= 0.10, "target %+.1f %s: peak %+.3f rad above PD (limit 0.10)" % [target, name, peak])
		check(compared == 13, "all 13 other joints compared (%d)" % compared)
