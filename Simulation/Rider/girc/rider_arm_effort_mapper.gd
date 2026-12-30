extends RefCounted
## Desired steering-axis effort (N m) -> bounded arm-IK bar offset (rad). The arms are solved for grips rotated by the
## offset about the steering axis; the joint actuators then pull there and the grips carry the moment.
##   offset = effort / J
## J is measured on a held motorcycle in the built riding posture (Tests/girc_steering/gate_a.gd), not derived: it
## includes actuator gains, arm geometry and the wrist lock. It is NOT validated for other postures.

## N m per rad of offset: both hands / one hand.
var gain_two_hands: float = 395.0
var gain_one_hand: float = 172.0
var max_offset: float = 0.15
## Fastest offset change (rad/s): keeps targets continuous and lets a disabled controller withdraw smoothly.
var max_offset_rate: float = 3.0

var offset: float = 0.0
var requested_offset: float = 0.0
var hands: int = 0
## True when the request cannot be delivered as asked (offset limit, released hand or a saturated arm).
var limited: bool = false


func reset() -> void:
	offset = 0.0
	requested_offset = 0.0
	limited = false


func compute(effort: float, held_right: bool, held_left: bool, arm_saturated: bool, dt: float) -> float:
	hands = int(held_right) + int(held_left)
	var gain: float = gain_two_hands if hands == 2 else gain_one_hand
	requested_offset = 0.0 if hands == 0 else effort / gain
	var bounded: float = clampf(requested_offset, -max_offset, max_offset)
	limited = arm_saturated or hands < 2 or bounded != requested_offset
	offset = move_toward(offset, bounded, max_offset_rate * dt)
	return offset
