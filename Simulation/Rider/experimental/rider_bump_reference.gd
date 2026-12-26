extends RefCounted
## EXPERIMENTAL (rider intelligence Stage 3B-b). Reference-only bump preparation driven by ORACLE wheel encounter times.
## Never installed by the builder; no perception is involved. It changes ONLY joint references: after the steering pose has
## run, the whole-body manifold is solved again for an offset pelvis and trunk (legs to the pegs, arms to the grips, head level
## by the same inverse kinematics) and the result is re-submitted through RiderPoseController. No body, force, gain or limit is
## touched. While every offset is zero it does nothing at all, so a run without an encounter is bit-identical to the baseline.

## Offsets from the normal intended posture, chassis frame. Times in s, lengths in m, angles in rad.
var params: Dictionary = {
	"lift": 0.02,          # pelvis elevation reached at the end of UNWEIGHT
	"flex": 0.04,          # pelvis lowering from that elevation at each wheel's absorption (legs flex)
	"rear_scale": 1.0,     # rear absorption depth relative to the front
	"extend": 0.5,         # share of the flex recovered between the two wheels
	"preload": 0.2,        # PRELOAD duration: elevation begins here
	"unweight": 0.15,      # UNWEIGHT duration
	"lead": 0.0,           # the whole schedule advanced by this much
	"absorb": 0.10,        # time from a wheel's (led) arrival to its deepest point
	"recover": 0.4,
	"preload_dip": 0.0,    # optional lowering during PRELOAD before rising
	"share": 0.35,         # part of the lift reached by the end of PRELOAD
	"pitch": 0.0,          # trunk pitch offset over the event (+ back)
	"pelvis_back": 0.0,    # pelvis shift over the event (+ back)
	"shape": "hermite",    # "hermite": velocity-continuous through the keys; "stop": minimum-jerk between keys (rests at each)
}

var front_time: float = -1.0
var rear_time: float = -1.0

var _pose
var _world
## [time, height offset, event weight]
var _keys: Array = []


func install(controller, steering_pose, world, front_arrival: float, rear_arrival: float) -> void:
	_pose = steering_pose
	_world = world
	front_time = front_arrival
	rear_time = rear_arrival
	_build()
	controller.target_generator = update
	# A Callable does not keep a RefCounted alive: the controller has to hold this object itself.
	controller.set_meta(&"bump_reference", self)


func _build() -> void:
	var p: Dictionary = params
	var tf: float = front_time - p.lead
	var tr: float = rear_time - p.lead
	var start: float = tf - p.unweight - p.preload
	var low: float = p.lift - p.flex
	_keys = [[start, 0.0, 0.0],
		[start + p.preload, p.lift * p.share - p.preload_dip, 0.5],
		[tf, p.lift, 1.0],
		[tf + p.absorb, low, 1.0]]
	# Partial re-extension before the rear wheel, only if there is room for it.
	if tr > tf + p.absorb + 0.02:
		_keys.append([tr, low + p.flex * p.extend, 1.0])
	_keys.append([maxf(tr, tf + p.absorb) + p.absorb, p.lift - p.flex * p.rear_scale, 1.0])
	_keys.append([_keys.back()[0] + p.recover, 0.0, 0.0])


## Value of column `c` of the key table at time t; zero outside it.
func sample(t: float, c: int) -> float:
	if _keys.is_empty() or t <= _keys[0][0] or t >= _keys.back()[0]:
		return 0.0
	var i: int = 1
	while _keys[i][0] < t:
		i += 1
	var a: Array = _keys[i - 1]
	var b: Array = _keys[i]
	var h: float = b[0] - a[0]
	var u: float = (t - a[0]) / h
	if params.shape == "stop":
		return lerpf(a[c], b[c], u * u * u * (10.0 + u * (-15.0 + 6.0 * u)))
	var u2: float = u * u
	var u3: float = u2 * u
	return (2.0 * u3 - 3.0 * u2 + 1.0) * a[c] + (u3 - 2.0 * u2 + u) * h * _slope(i - 1, c) \
			+ (-2.0 * u3 + 3.0 * u2) * b[c] + (u3 - u2) * h * _slope(i, c)


## Monotone (Fritsch-Carlson) slope at a key: no overshoot beyond the keyed values.
func _slope(i: int, c: int) -> float:
	if i <= 0 or i >= _keys.size() - 1:
		return 0.0
	var h0: float = _keys[i][0] - _keys[i - 1][0]
	var h1: float = _keys[i + 1][0] - _keys[i][0]
	var d0: float = (_keys[i][c] - _keys[i - 1][c]) / h0
	var d1: float = (_keys[i + 1][c] - _keys[i][c]) / h1
	if d0 * d1 <= 0.0:
		return 0.0
	var w0: float = 2.0 * h1 + h0
	var w1: float = h1 + 2.0 * h0
	return (w0 + w1) / (w0 / d0 + w1 / d1)


func update(controller, dt: float) -> void:
	_pose.update(controller, dt)
	var t: float = _world.simulation_time + dt
	var height: float = sample(t, 1)
	var weight: float = sample(t, 2)
	var pitch: float = params.pitch * weight
	var back: float = params.pelvis_back * weight
	if (height == 0.0 and pitch == 0.0 and back == 0.0) or not _pose.observer.snapshot.valid:
		return
	var planner = _pose.planner
	var manifold = _pose.manifold
	var pelvis: Transform3D = manifold.pelvis_reference(planner, _pose)
	var miss: float = pelvis.origin.x - _pose.observer.snapshot.pelvis_position.x
	pelvis.origin += Vector3(0.0, height, back)
	var trunk: float = planner.trunk_pitch
	planner.trunk_pitch = trunk + pitch
	manifold.solve(controller, _pose.observer.snapshot, planner, _pose, pelvis, miss)
	planner.trunk_pitch = trunk
	manifold.publish(controller.pose)
