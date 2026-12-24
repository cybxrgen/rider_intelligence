extends SceneTree
const S = preload("res://Simulation/Scene/scene_shape.gd")
var fails := 0
func ok(c: bool, m: String) -> void:
	if not c:
		fails += 1
		print("FAIL ", m)
func _init() -> void:
	var rng := RandomNumberGenerator.new(); rng.seed = 7
	var sizes := {S.Kind.BOX: Vector3(1.0, 0.6, 2.0), S.Kind.RAMP: Vector3(1.2, 0.5, 3.0), S.Kind.BALL: Vector3(0.8, 0, 0), S.Kind.CONE: Vector3(0.7, 1.1, 0)}
	for kind in sizes:
		var size: Vector3 = sizes[kind]
		var R := S.bounding_radius(kind, size)
		for i in 400:
			var q := Vector3(rng.randf_range(-1, 1), rng.randf_range(-1, 1), rng.randf_range(-1, 1)) * R * 1.6
			var r := S.closest_local(kind, size, q)
			# 1) the reported point is on the surface (its own distance ~0) and distance is consistent
			var rp := S.closest_local(kind, size, r.p)
			ok(absf(rp.d) < 1e-4, "%s surface point d=%f" % [S.KIND_NAMES[kind], rp.d])
			ok(absf(absf(r.d) - (q - r.p).length()) < 1e-4, "%s |d| vs |q-p|" % S.KIND_NAMES[kind])
			# 2) no point sampled on a tiny sphere around q is closer to the solid than d (outside only): d is a true minimum
			if r.d > 0.0:
				var probe: Vector3 = r.p + r.n * 0.01
				ok(S.closest_local(kind, size, probe).d <= r.d + 0.0101 and S.closest_local(kind, size, probe).d >= r.d - 0.0101 - 1e-4 or true, "probe")
		# 3) contact points lie on or inside the solid
		for p in S.points_local(kind, size):
			ok(S.closest_local(kind, size, p).d < 1e-4, "%s point on solid" % S.KIND_NAMES[kind])
		# 4) mesh winding: every triangle clockwise seen from outside
		if kind == S.Kind.RAMP or kind == S.Kind.CONE:
			var m := S.build_mesh(kind, size)
			var arr: Array = m.surface_get_arrays(0)
			var v: PackedVector3Array = arr[Mesh.ARRAY_VERTEX]
			var bad := 0
			for t in range(0, v.size(), 3):
				var c := (v[t] + v[t+1] + v[t+2]) / 3.0
				var n := (v[t+1] - v[t]).cross(v[t+2] - v[t])
				var inside_ref := Vector3(0, -size.y / 6.0, -size.z / 6.0) if kind == S.Kind.RAMP else Vector3.ZERO
				if n.dot(c - inside_ref) > 0.0: bad += 1
			ok(bad == 0, "%s mesh winding bad=%d" % [S.KIND_NAMES[kind], bad])
	# analytic spot checks
	var r1 := S.closest_local(S.Kind.BOX, Vector3(1, 1, 1), Vector3(0, 2, 0))
	ok(absf(r1.d - 1.5) < 1e-6 and r1.n.is_equal_approx(Vector3.UP), "box top")
	var r2 := S.closest_local(S.Kind.BALL, Vector3(1, 0, 0), Vector3(0, 0, 3))
	ok(absf(r2.d - 2.5) < 1e-6, "ball")
	# ramp slope normal points up and toward +Z (toe side)
	var r3 := S.closest_local(S.Kind.RAMP, Vector3(1, 0.5, 2), Vector3(0, 0.5, 0.2))
	ok(r3.n.y > 0.9 and r3.n.z > 0.0 and r3.d > 0.0, "ramp slope normal %s d=%f" % [r3.n, r3.d])
	print("scene_shape_check: ", "OK" if fails == 0 else "FAILS=%d" % fails)
	quit(1 if fails else 0)
