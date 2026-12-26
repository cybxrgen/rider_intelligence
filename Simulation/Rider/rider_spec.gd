extends RefCounted
## Specification of the simplified ragdoll rider (M3 Stage 1): plain data + validate(); scene-tree independent.
## The rider is built ON TOP of a MotorcycleAssembly by RiderBuilder; nothing in Core, Solver or Motorcycle knows about it.
##
## ---- Mass distribution (ESTIMATE, not measured) ----
## Segment masses are the male mean fractions of de Leva (1996), J. Biomech. 29(9), adjusted from Zatsiorsky-Seluyanov, applied to
## `total_mass` (default 70 kg). The three trunk segments (lower / middle / upper trunk, 11.17 / 16.33 / 15.96 %) are merged into
## the pelvis (lower trunk) and the torso (middle + upper trunk); head and neck are one body. Fractions are per single limb segment:
##     head 6.94 %, pelvis 11.17 %, torso 32.29 %, upper arm 2.71 %, forearm 1.62 %, hand 0.61 %, thigh 14.16 %, shank 4.33 %, foot 1.37 %
## and sum to exactly 100 % (tested by RiderSpec.mass_fraction_sum()). At 70 kg: head 4.86, pelvis 7.82, torso 22.60, upper arm 1.90,
## forearm 1.13, hand 0.43, thigh 9.91, shank 3.03, foot 0.96 kg.
## Segment inertia: solid box of the segment's `size` about its COM (uniform density approximation). Dimensions are those of a ~1.75 m
## adult; they are ESTIMATES and are used for inertia, joint spacing and visuals.
##
## ---- Segment frame (every segment body) ----
## local +Y runs from the segment's LOW end to its HIGH end (limbs: distal -> proximal, trunk / head: bottom -> top), local -Z is the
## person's front and local +X the person's right-hand side (the person faces the motorcycle's forward -Z, so +X = right as for the bike).
## Collision shapes are spheres in that frame: [local offset from the COM, radius]. The rider has NO self-collision (joint limits keep the
## pose sane) and no wheel collision; it collides with the ground plane, the chassis box, the steering box, and one footpeg box per foot.

## Segment table: mass fraction of the total mass, box size (x width, y length, z depth), COM position as a fraction of the length
## measured from the LOW end, collision spheres, and the visual primitive (presentation only).
const SEGMENTS: Dictionary = {
	"pelvis": {"mass": 0.1117, "size": Vector3(0.32, 0.18, 0.22), "com_t": 0.5, "visual": "box",
		"spheres": [[Vector3(0.08, -0.05, 0.0), 0.08], [Vector3(-0.08, -0.05, 0.0), 0.08]]},
	"torso": {"mass": 0.3229, "size": Vector3(0.32, 0.50, 0.22), "com_t": 0.5, "visual": "box",
		"spheres": [[Vector3(0.0, 0.12, 0.0), 0.13], [Vector3(0.0, -0.10, 0.0), 0.125]]},
	"head": {"mass": 0.0694, "size": Vector3(0.18, 0.26, 0.20), "com_t": 0.5, "visual": "sphere",
		"spheres": [[Vector3.ZERO, 0.10]]},
	"upper_arm": {"mass": 0.0271, "size": Vector3(0.09, 0.30, 0.09), "com_t": 0.423, "visual": "capsule",
		"spheres": [[Vector3(0.0, 0.10, 0.0), 0.05], [Vector3(0.0, -0.08, 0.0), 0.045]]},
	"forearm": {"mass": 0.0162, "size": Vector3(0.08, 0.26, 0.08), "com_t": 0.543, "visual": "capsule",
		"spheres": [[Vector3(0.0, 0.06, 0.0), 0.045], [Vector3(0.0, -0.08, 0.0), 0.04]]},
	"hand": {"mass": 0.0061, "size": Vector3(0.09, 0.10, 0.04), "com_t": 0.5, "visual": "box",
		"spheres": [[Vector3.ZERO, 0.045]]},
	"thigh": {"mass": 0.1416, "size": Vector3(0.16, 0.42, 0.16), "com_t": 0.59, "visual": "capsule",
		"spheres": [[Vector3(0.0, 0.14, 0.0), 0.06], [Vector3(0.0, -0.12, 0.0), 0.07]]},
	"shank": {"mass": 0.0433, "size": Vector3(0.10, 0.43, 0.11), "com_t": 0.56, "visual": "capsule",
		"spheres": [[Vector3(0.0, 0.12, 0.0), 0.055], [Vector3(0.0, -0.14, 0.0), 0.05]]},
	"foot": {"mass": 0.0137, "size": Vector3(0.09, 0.08, 0.26), "com_t": 0.5, "visual": "box",
		"spheres": [[Vector3(0.0, 0.0, -0.06), 0.04], [Vector3(0.0, -0.005, 0.09), 0.035]]},
}

## Body names in registration order. Limb segments exist once per side: "_r" = the person's right (+X), "_l" = left (-X).
const BODY_NAMES: Array = ["pelvis", "torso", "head",
	"upper_arm_r", "forearm_r", "hand_r", "upper_arm_l", "forearm_l", "hand_l",
	"thigh_r", "shank_r", "foot_r", "thigh_l", "shank_l", "foot_l"]

## Joint centres relative to the segment frames (m).
const HIP_OFFSET: Vector3 = Vector3(0.10, -0.05, 0.0)     # from the pelvis COM, lateral sign by side
const LUMBAR_ABOVE_PELVIS_COM: float = 0.09
const SHOULDER_OFFSET: float = 0.19                          # lateral, from the torso axis
const SHOULDER_BELOW_NECK: float = 0.04                      # along the torso axis
const HAND_LENGTH: float = 0.10                              # wrist -> hand COM is half of it
const FOOT_ANKLE_OFFSET: Vector3 = Vector3(0.0, 0.03, 0.07)  # ankle joint, from the foot COM (flat foot)
const FOOT_BALL_OFFSET: Vector3 = Vector3(0.0, 0.0, -0.06)   # ball-of-foot sphere centre, from the foot COM

## Pose parameters of the seated riding position (degrees; everything else is derived by RiderBuilder, with two-bone IK for arms and
## legs so that the hands start exactly on the grips and the feet on the pegs, and every joint starts with zero error).
var trunk_lean_deg: float = 78.0       # torso axis, forward from vertical: a racing tuck (was 55 with the pelvis on the tank at hip_z 0.12); the validator allows < 80
var pelvis_pitch_deg: float = 20.0     # pelvis axis, forward from vertical
var head_pitch_deg: float = 25.0       # head axis, forward from vertical
## Pelvis COM longitudinal position in the CHASSIS frame (m, +Z backwards) (chassis COM frame; world z = hip_z + 0.06): 0.46 is on the R1 saddle behind the
## tank (was 0.12: on the tank). The seat height is found by RiderBuilder (lowest rider sphere resting 1 mm above the chassis box top = saddle height).
var hip_z: float = 0.46
var total_mass: float = 70.0

## Handlebar grips in the STEERING body's frame (m); the left grip mirrors x. The hand COM starts exactly there.
var grip_local: Vector3 = Vector3(0.33, 0.12, 0.10)
## Footpegs: one small box per side on the chassis (centre, full size, in the chassis frame; the left peg mirrors x). The ball of the
## foot rests on the peg's top face.
var peg_center: Vector3 = Vector3(0.20, -0.26, 0.265)
var peg_size: Vector3 = Vector3(0.20, 0.08, 0.24)
## Longitudinal position (chassis frame) of the ball of the foot on the peg; the peg box is long enough to carry the heel sphere as well.
var peg_ball_z: float = 0.19

## Grip: a hand holds the bar with a LIMITED force (N, illustrative: the order of a sustained one-handed grip). The constraint can never
## apply more than `grip_max_force`; when it has been saturated for `grip_release_time` s, or the hand is `grip_release_distance` m away
## from the grip point, the hand lets go (permanently until regrip()). While gripped, the hand-handlebar collision is switched off.
var grip_max_force: float = 900.0
## Torque (N m, illustrative) with which a hand holds its orientation on the grip.
var grip_max_torque: float = 120.0
var grip_release_time: float = 0.04
var grip_release_distance: float = 0.10

## Feet: each foot is held on its peg like a hand on the bar: a force-limited ball joint at the ball of the foot (the point on the peg top
## under the ball sphere), force cap `foot_grip_max_force`, same release rules; while attached the ball-of-foot / peg contact is suppressed (the heel
## sphere keeps resting on the peg). Illustrative: boot on a knurled peg, several times the rider's weight.
var foot_grip_max_force: float = 2500.0
var foot_grip_release_time: float = 0.04
var foot_grip_release_distance: float = 0.10

## Joint limits (rad). Ball joints: a SWING cone of this half-angle about the INITIAL (seated) direction of the child's axis plus a TWIST
## limit of +-twist about the child's own axis (`twist_*`); elbow and knee are hinges whose flexion runs from 0 (straight) to the maximum below.
## Illustrative ranges, tighter than the first version so the limbs cannot fold or spin through unnatural poses.
var cone_lumbar: float = 0.5
var cone_neck: float = 0.6
var cone_shoulder: float = 1.5
var cone_wrist: float = 0.8
var cone_hip: float = 0.9
var cone_ankle: float = 0.5
var twist_lumbar: float = 0.4
var twist_neck: float = 0.9
var twist_shoulder: float = 1.2
var twist_wrist: float = 0.4
var twist_hip: float = 0.5
var twist_ankle: float = 0.3
var max_elbow_flexion: float = 2.5
var max_knee_flexion: float = 2.4

## Surface friction (Coulomb) of rider-ground and rider-motorcycle contacts, and the speculative activation distance of the contacts.
var ground_friction: float = 0.7
var bike_friction: float = 0.5
## Boot on a knurled footpeg.
var peg_friction: float = 1.2
var activation_distance: float = 0.006
## Penetration (m) at build time beyond which the pose is refused (smaller ones are removed by the contacts' split impulse).
var max_initial_penetration: float = 0.03


## M3 Stage 2: active joint-space control. true = RiderBuilder.build() also creates a RiderController (one actuator per joint, neutral posture
## target = the generated pose) and registers it once as a force provider; false = the passive ragdoll of Stage 1 (no provider, no torque).
## `actuator_config` is a RiderActuatorConfig (null = its defaults).
var active_control: bool = true
var actuator_config = null
## true = the targets adapt every step and the rider steers the motorcycle (RiderSteeringPose); false = the fixed neutral posture.
var steering_pose: bool = true


## Body mass of one segment (kg) for this spec; `segment` is a key of SEGMENTS.
func segment_mass(segment: String) -> float:
	return total_mass * float(SEGMENTS[segment].mass)


## Sum of the mass fractions of all 15 bodies (exactly 1 up to rounding).
static func mass_fraction_sum() -> float:
	var total: float = 0.0
	for body_name in BODY_NAMES:
		total += float(SEGMENTS[segment_of(body_name)].mass)
	return total


## "thigh_r" -> "thigh", "pelvis" -> "pelvis".
static func segment_of(body_name: String) -> String:
	if body_name.ends_with("_r") or body_name.ends_with("_l"):
		return body_name.substr(0, body_name.length() - 2)
	return body_name


## +1 for the right (+X) side, -1 for the left side, 0 for the centre line.
static func side_of(body_name: String) -> float:
	if body_name.ends_with("_r"):
		return 1.0
	if body_name.ends_with("_l"):
		return -1.0
	return 0.0


## One message per violated rule; empty means valid. Nothing is clamped or repaired.
func validate() -> PackedStringArray:
	var errors: PackedStringArray = PackedStringArray()
	if not (is_finite(total_mass) and total_mass > 0.0):
		errors.append("rider total_mass must be finite and > 0 (got %s)" % total_mass)
	for pair in [["trunk_lean_deg", trunk_lean_deg], ["pelvis_pitch_deg", pelvis_pitch_deg], ["head_pitch_deg", head_pitch_deg]]:
		if not (is_finite(pair[1]) and pair[1] > -80.0 and pair[1] < 80.0):
			errors.append("rider %s must be finite and within (-80, 80) degrees (got %s)" % [pair[0], pair[1]])
	for pair in [["hip_z", hip_z], ["grip_max_force", grip_max_force], ["grip_max_torque", grip_max_torque], ["grip_release_time", grip_release_time],
			["grip_release_distance", grip_release_distance], ["foot_grip_max_force", foot_grip_max_force], ["foot_grip_release_time", foot_grip_release_time],
			["foot_grip_release_distance", foot_grip_release_distance], ["ground_friction", ground_friction], ["bike_friction", bike_friction],
			["activation_distance", activation_distance]]:
		if not is_finite(pair[1]):
			errors.append("rider %s must be finite (got %s)" % [pair[0], pair[1]])
	if is_finite(grip_max_force) and grip_max_force <= 0.0:
		errors.append("rider grip_max_force must be > 0 (got %s)" % grip_max_force)
	if is_finite(foot_grip_max_force) and foot_grip_max_force <= 0.0 or is_finite(foot_grip_release_distance) and foot_grip_release_distance <= 0.0 or is_finite(foot_grip_release_time) and foot_grip_release_time < 0.0:
		errors.append("rider foot grip force and release distance must be > 0 and release time >= 0")
	if is_finite(grip_max_torque) and grip_max_torque <= 0.0:
		errors.append("rider grip_max_torque must be > 0 (got %s)" % grip_max_torque)
	if is_finite(grip_release_time) and grip_release_time < 0.0:
		errors.append("rider grip_release_time must be >= 0 (got %s)" % grip_release_time)
	if is_finite(grip_release_distance) and grip_release_distance <= 0.0:
		errors.append("rider grip_release_distance must be > 0 (got %s)" % grip_release_distance)
	for pair in [["ground_friction", ground_friction], ["bike_friction", bike_friction], ["peg_friction", peg_friction], ["activation_distance", activation_distance]]:
		if is_finite(pair[1]) and pair[1] < 0.0:
			errors.append("rider %s must be >= 0 (got %s)" % [pair[0], pair[1]])
	for pair in [["cone_lumbar", cone_lumbar], ["cone_neck", cone_neck], ["cone_shoulder", cone_shoulder], ["cone_wrist", cone_wrist],
			["cone_hip", cone_hip], ["cone_ankle", cone_ankle], ["twist_lumbar", twist_lumbar], ["twist_neck", twist_neck],
			["twist_shoulder", twist_shoulder], ["twist_wrist", twist_wrist], ["twist_hip", twist_hip], ["twist_ankle", twist_ankle]]:
		if not (is_finite(pair[1]) and pair[1] > 0.0 and pair[1] < 3.0):
			errors.append("rider %s must be finite and within (0, 3) rad (got %s)" % [pair[0], pair[1]])
	for pair in [["max_elbow_flexion", max_elbow_flexion], ["max_knee_flexion", max_knee_flexion]]:
		if not (is_finite(pair[1]) and pair[1] > 0.0 and pair[1] < 3.0):
			errors.append("rider %s must be finite and within (0, 3) rad (got %s)" % [pair[0], pair[1]])
	if actuator_config != null:
		if not actuator_config.has_method("validate"):
			errors.append("rider actuator_config must be a RiderActuatorConfig")
		else:
			errors.append_array(actuator_config.validate())
	if not (grip_local.is_finite() and peg_center.is_finite() and peg_size.is_finite()):
		errors.append("rider grip_local, peg_center and peg_size must be finite")
	elif not (peg_size.x > 0.0 and peg_size.y > 0.0 and peg_size.z > 0.0):
		errors.append("rider peg_size must be > 0 on every axis (got %s)" % peg_size)
	return errors


func is_valid() -> bool:
	return validate().is_empty()
