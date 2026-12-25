extends RefCounted
## One step's joint references plus feasibility diagnostics. Keys are created once; a step only overwrites values.

## Joint name -> Quaternion (ball joint) or float (hinge). Meaningless while the joint's limb is released.
var joints: Dictionary = {}
## Limb index (see RiderPoseManifold) -> true when its grip is open and its joints must go back to neutral.
var released: Dictionary = {}
## Limb index -> metres the IK target lay outside the limb's reach (0 = reachable). The IK solves for the nearest reachable point.
var reach_error: Dictionary = {}
var max_reach_error: float = 0.0
## Intended pelvis (chassis frame), without the lift's sideways overshoot.
var pelvis: Transform3D
