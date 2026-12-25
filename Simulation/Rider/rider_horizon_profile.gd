extends RefCounted
## The environment along one supplied trajectory. World coordinates; every record is preallocated and refilled by the sampler.
## Entries 0..count-1 are in increasing distance and time. Read a surface only when point.sample.has_surface().

const SurfaceSample = preload("res://Simulation/Rider/rider_surface_sample.gd")
const Trajectory = preload("res://Simulation/Rider/rider_trajectory.gd")
const MAX_HORIZONS: int = 4


class Point:
	var sample: SurfaceSample = SurfaceSample.new()
	var query_position: Vector3
	var distance: float = 0.0
	var time: float = 0.0
	## Rise per horizontal metre of the SURFACE along / to the right of the travel direction. Only if has_slope.
	var has_slope: bool = false
	var longitudinal_slope: float = 0.0
	var lateral_slope: float = 0.0
	## Curvature of the supplied TRAJECTORY in plan view (1/m, + left). It is not the road's curvature. Only if has_curvature.
	var has_curvature: bool = false
	var trajectory_curvature: float = 0.0


## A change of surface source between two consecutive KNOWN points. Unknown stretches are never bridged.
class Feature:
	## Point index where the new source is first seen. The edge lies between distance_after and distance.
	var index: int = 0
	var distance_after: float = 0.0
	var distance: float = 0.0
	var time: float = 0.0
	## New minus previous surface height (m).
	var height_change: float = 0.0
	var surface: int = 0
	var source_id: int = -1


## Coverage of one preview horizon: the leading points within its limit.
class Horizon:
	var limit: float = 0.0
	var by_time: bool = false
	var count: int = 0
	## Points of those with status VALID.
	var valid_count: int = 0
	## True when the trajectory extends to the limit and every point within it is VALID.
	var complete: bool = false


var points: Array = []
var count: int = 0
var features: Array = []
var feature_count: int = 0
var horizons: Array = []
var horizon_count: int = 0
## Largest distance between consecutive points: narrower objects can be missed.
var max_spacing: float = 0.0
## Trajectory entries not copied because they lie behind (negative distance or time).
var skipped_behind: int = 0
## The provider reports moving geometry: clear columns may not stay clear.
var moving_geometry: bool = false


func _init() -> void:
	for i in Trajectory.CAPACITY:
		points.append(Point.new())
		features.append(Feature.new())
	for i in MAX_HORIZONS * 2:
		horizons.append(Horizon.new())


func clear() -> void:
	count = 0
	feature_count = 0
	horizon_count = 0
	max_spacing = 0.0
	skipped_behind = 0
	moving_geometry = false


## Surface position and normal of point i in `frame` (for the chassis: its world transform). Position in frame coordinates.
func position_in(i: int, frame: Transform3D) -> Vector3:
	return frame.affine_inverse() * points[i].sample.position


func normal_in(i: int, frame: Transform3D) -> Vector3:
	return frame.basis.inverse() * points[i].sample.normal
