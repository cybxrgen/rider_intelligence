extends RefCounted
## Result of RiderBuilder.build(): the rider's 15 bodies, 14 joints, 2 grips and its sphere contacts, registered in the motorcycle's SimWorld.
## NAMED references only (never array indices). Owns nothing physical: SimWorld owns the bodies, constraints and contacts.

const SimWorld = preload("res://Simulation/Core/sim_world.gd")
const SimRigidBody = preload("res://Simulation/Core/sim_rigid_body.gd")

var world: SimWorld
## The MotorcycleAssembly this rider sits on (untyped: the rider package only reads it).
var motorcycle
var spec
## name -> SimRigidBody, for the names in RiderSpec.BODY_NAMES.
var bodies: Dictionary = {}
## name -> joint ("lumbar", "neck", "shoulder_r", "elbow_r", "wrist_r", "hip_r", "knee_r", "ankle_r" and the same with _l): RiderBallJoint
## or HingeJointConstraint (elbows, knees), in registration order.
var joints: Dictionary = {}
## "right" / "left" -> RiderGripConstraint (hand <-> handlebar).
var grips: Dictionary = {}
## "right" / "left" -> RiderGripConstraint (foot <-> footpeg, same class and release rules as the hands).
var foot_grips: Dictionary = {}
## Every RiderSphereContact (ground, chassis box, steering box, footpegs) in registration order.
var contacts: Array = []
## Footpegs as collision boxes on the chassis: [{name, center, size}] in the chassis frame (the geometry the "peg_*" contacts read).
var peg_boxes: Array = []
## Deepest penetration (m, >= 0) of any non-suppressed pair at construction.
var initial_penetration: float = 0.0
## M3 Stage 2: the active controller (a RiderController, the ONE force provider of this rider, registered in `world`); null for a passive rider
## (RiderSpec.active_control = false). Untyped like `motorcycle`: the controller references this assembly back.
var controller = null
## The adaptive steering pose (RiderSteeringPose) driving the controller's targets; null without motorcycle controls or with RiderSpec.steering_pose off.
var steering_pose = null


func body_list() -> Array:
	var result: Array = []
	for body_name in spec.BODY_NAMES:
		result.append(bodies[body_name])
	return result


func total_mass() -> float:
	var total: float = 0.0
	for body in bodies.values():
		total += body.mass
	return total


## Whole-rider centre of mass (world, m).
func center_of_mass() -> Vector3:
	var weighted: Vector3 = Vector3.ZERO
	var total: float = 0.0
	for body in bodies.values():
		weighted += body.position * body.mass
		total += body.mass
	return weighted / total if total > 0.0 else Vector3.ZERO


## Largest anchor error (m) of any joint (ball and hinge both expose linear_error()).
func max_anchor_error() -> float:
	var worst: float = 0.0
	for joint in joints.values():
		worst = maxf(worst, joint.linear_error().length())
	return worst


func hands_gripped() -> int:
	var count: int = 0
	for grip in grips.values():
		if grip.gripped:
			count += 1
	return count


func feet_attached() -> int:
	var count: int = 0
	for grip in foot_grips.values():
		if grip.gripped:
			count += 1
	return count


## Both hands let go now (the hand-handlebar contacts resume).
func release_grips() -> void:
	for grip in grips.values():
		grip.release("released by request")


## Both feet leave the pegs now (the ball-of-foot contacts resume).
func release_feet() -> void:
	for grip in foot_grips.values():
		grip.release("released by request")


func active_contact_count() -> int:
	var count: int = 0
	for contact in contacts:
		if contact.contact_active:
			count += 1
	return count


## Removes every rider body, joint, grip and contact from the world (the motorcycle stays).
func remove() -> void:
	if controller != null:
		controller.release()  # unregisters the force provider first, then drops the actuators and the references
		controller = null
	for grip in grips.values():
		world.remove_constraint(grip)
	for grip in foot_grips.values():
		world.remove_constraint(grip)
	for contact in contacts:
		world.remove_constraint(contact)
	for joint in joints.values():
		world.remove_constraint(joint)
	for body in bodies.values():
		world.remove_body(body)
	grips.clear()
	foot_grips.clear()
	contacts.clear()
	joints.clear()
	bodies.clear()
