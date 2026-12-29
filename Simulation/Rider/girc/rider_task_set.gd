extends RefCounted
## One planner update: independently owned rider OBJECTIVES. None is a force, torque, actuator target or joint angle.
## Chassis frame (+X right, +Y up, -Z forward); metres, m/s, m/s^2; demands, intensities and weights are 0..1.
## "measured" = current sample, "derived" = computed from measurements, "predicted" = approved forecast (diagnostic only).
## An invalid block has valid = false and NAN numbers: unavailable, never zero.

var timestamp: float = NAN
var state_validity: bool = false
var overall_confidence: float = 0.0

## derived. com: desired rider COM displacement from the seated neutral; velocity: its rate. torso/pelvis: lateral_shift
## and rearward_shift in metres, forward_intensity 0..1. measurements: the values it came from.
var balance: Dictionary = {}
## derived. neutral, tuck, crouch, stand, brace, transition: simultaneous intensities, not exclusive modes.
var posture: Dictionary = {}
## derived. total, trunk, hip, leg_support, arm_support demand.
var bracing: Dictionary = {}
## derived. seat, left_peg, right_peg, left_grip, right_grip -> {available, loaded, load_n (measured), role (weight)}.
var support: Dictionary = {}
## derived from the encounter estimator (shadow diagnostic). standing_readiness, event_identity, time_to_event, validity.
var event_readiness: Dictionary = {}
## active_measurements, unavailable_signals, prediction_eligibility, task_limitations, apparent gravity in both frames.
var diagnostics: Dictionary = {}
