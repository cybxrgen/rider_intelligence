extends Node3D
## Debug drawing of a RiderHorizonProfile: one query column per point coloured by status, the surface point and normal where one
## exists, surface changes, preview horizons and (optionally) the rider's gaze direction. Presentation only: reads, never writes.

const SurfaceSample = preload("res://Simulation/Rider/rider_surface_sample.gd")

const STATUS_NAMES: Array = ["VALID", "NO_SURFACE", "UNSUPPORTED", "INVALID_QUERY", "INVALID_GEOMETRY", "UNCERTAIN"]
const SURFACE_NAMES: Array = ["none", "ground", "incline", "ramp", "box"]
const STATUS_COLORS: Array = [Color(0.2, 0.95, 0.35), Color(0.6, 0.6, 0.6), Color(1.0, 0.25, 0.9), Color(1.0, 0.15, 0.15),
	Color(1.0, 0.15, 0.15), Color(1.0, 0.6, 0.1)]
const FEATURE_COLOR: Color = Color(1.0, 0.95, 0.2)
const HORIZON_COLOR: Color = Color(0.35, 0.8, 1.0)
const GAZE_COLOR: Color = Color(1.0, 1.0, 1.0)
const MAX_LABELS: int = 12
## Height of the drawn column above the surface; for unknown columns it is taller so that gaps stand out.
const TICK: float = 0.18
const UNKNOWN_TICK: float = 0.6

var _mesh: ImmediateMesh = ImmediateMesh.new()
var _labels: Array = []
var _used: int = 0


func _ready() -> void:
	var instance: MeshInstance3D = MeshInstance3D.new()
	instance.mesh = _mesh
	var material: StandardMaterial3D = StandardMaterial3D.new()
	material.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	material.vertex_color_use_as_albedo = true
	material.no_depth_test = true
	instance.material_override = material
	add_child(instance)
	for i in MAX_LABELS:
		var label: Label3D = Label3D.new()
		label.billboard = BaseMaterial3D.BILLBOARD_ENABLED
		label.no_depth_test = true
		label.fixed_size = true
		label.pixel_size = 0.0008
		label.font_size = 24
		label.visible = false
		add_child(label)
		_labels.append(label)


## `gaze` is [origin, unit direction] or empty.
func draw(profile, gaze: Array = []) -> void:
	_mesh.clear_surfaces()
	_used = 0
	if profile.count > 0 or not gaze.is_empty():
		_mesh.surface_begin(Mesh.PRIMITIVE_LINES)
		_draw_points(profile)
		_draw_features(profile)
		_draw_horizons(profile)
		if not gaze.is_empty():
			_line(gaze[0], gaze[0] + gaze[1] * 6.0, GAZE_COLOR)
		_mesh.surface_end()
	for i in range(_used, _labels.size()):
		_labels[i].visible = false


func _draw_points(profile) -> void:
	var previous: Vector3 = Vector3.ZERO
	var has_previous: bool = false
	for i in profile.count:
		var point = profile.points[i]
		if not point.query_position.is_finite():
			has_previous = false
			continue
		var sample = point.sample
		var color: Color = STATUS_COLORS[sample.status]
		var at: Vector3 = point.query_position
		# The supplied path, on the ground.
		if has_previous:
			_line(previous, at, color.darkened(0.45))
		previous = at
		has_previous = true
		if sample.has_surface():
			var top: Vector3 = sample.position
			_cross(top, 0.07, color)
			_line(at, top, color.darkened(0.3))
			_line(top, top + sample.normal * TICK, color)
		else:
			_cross(at, 0.1, color)
			_line(at, at + Vector3.UP * UNKNOWN_TICK, color)


func _draw_features(profile) -> void:
	for i in profile.feature_count:
		var feature = profile.features[i]
		var at: Vector3 = profile.points[feature.index].sample.position
		var top: Vector3 = at + Vector3.UP * (0.6 + 0.45 * (i % 3))  # staggered so near labels do not overlap
		_line(at, top, FEATURE_COLOR)
		_cross(top, 0.12, FEATURE_COLOR)
		_label(top + Vector3.UP * 0.12, "%s %+.2f m @ %.1f m" % [SURFACE_NAMES[feature.surface], feature.height_change, feature.distance], FEATURE_COLOR)


func _draw_horizons(profile) -> void:
	for h in profile.horizon_count:
		var horizon = profile.horizons[h]
		if horizon.by_time:
			continue
		for i in range(1, profile.count):
			if profile.points[i].distance < horizon.limit - 1.0e-9:
				continue
			var at: Vector3 = profile.points[i].query_position
			var travel: Vector3 = at - profile.points[i - 1].query_position
			travel.y = 0.0
			var side: Vector3 = travel.normalized().cross(Vector3.UP) * 0.8
			_line(at - side, at + side, HORIZON_COLOR)
			_label(at + side + Vector3.UP * 0.15, "%.0f m%s" % [horizon.limit, "" if horizon.complete else " (incomplete)"], HORIZON_COLOR)
			break


func _label(at: Vector3, text: String, color: Color) -> void:
	if _used >= _labels.size():
		return
	var label: Label3D = _labels[_used]
	label.position = at
	label.text = text
	label.modulate = color
	label.visible = true
	_used += 1


func _cross(at: Vector3, r: float, color: Color) -> void:
	_line(at - Vector3.RIGHT * r, at + Vector3.RIGHT * r, color)
	_line(at - Vector3.BACK * r, at + Vector3.BACK * r, color)


func _line(a: Vector3, b: Vector3, color: Color) -> void:
	_mesh.surface_set_color(color)
	_mesh.surface_add_vertex(a)
	_mesh.surface_set_color(color)
	_mesh.surface_add_vertex(b)


## The profile as text, for the on-screen panel.
static func report(profile) -> String:
	var counts: PackedInt32Array = PackedInt32Array()
	counts.resize(STATUS_NAMES.size())
	var steepest = null
	for i in profile.count:
		var point = profile.points[i]
		counts[point.sample.status] += 1
		if point.has_slope and absf(point.longitudinal_slope) > 0.005 and (steepest == null or absf(point.longitudinal_slope) > absf(steepest.longitudinal_slope)):
			steepest = point
	var text: String = "points %d, max spacing %.2f m, moving geometry: %s\n" % [profile.count, profile.max_spacing, "YES" if profile.moving_geometry else "no"]
	var parts: PackedStringArray = []
	for s in counts.size():
		if counts[s] > 0:
			parts.append("%s %d" % [STATUS_NAMES[s], counts[s]])
	text += "status: %s\n" % ", ".join(parts)
	for h in profile.horizon_count:
		var horizon = profile.horizons[h]
		text += "  horizon %4.1f %s: %2d/%2d valid  %s\n" % [horizon.limit, "s" if horizon.by_time else "m", horizon.valid_count, horizon.count,
			"complete" if horizon.complete else "INCOMPLETE"]
	text += "slope: flat\n" if steepest == null else "steepest slope: %+.2f along, %+.2f across at %.1f m\n" % [steepest.longitudinal_slope, steepest.lateral_slope, steepest.distance]
	text += "surface changes: %d\n" % profile.feature_count
	for i in mini(profile.feature_count, 6):
		var f = profile.features[i]
		text += "  %.1f-%.1f m (%.2f s): %s, %+.2f m\n" % [f.distance_after, f.distance, f.time, SURFACE_NAMES[f.surface], f.height_change]
	return text
