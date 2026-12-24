extends "res://Simulation/Core/sim_force_provider.gd"
## Once-per-step hook (the existing SimForceProvider contract) that lets the scene layer enable / disable the contact slots of a pair of
## solids according to a bounding-sphere test. It applies NO force and touches no body: it only calls `update(dt)` of the layer, which sets
## `enabled` on its own constraints. Disabled constraints are skipped by the solver (ConstraintSolver.solve), which is the whole point: a
## far-away object then costs one distance test per pair instead of a prepare + every solver iteration per slot.

var update: Callable = Callable()


func apply_forces(dt: float, _config) -> void:
	if update.is_valid():
		update.call(dt)
