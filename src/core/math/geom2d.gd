class_name Geom2D
extends RefCounted

# Converts Godot 3D (X, Y, Z) to horizontal 2D (X, Z).
static func xz(v: Vector3) -> Vector2:
	return Vector2(v.x, v.z)

# Lifts horizontal 2D (X, Z) back to 3D (X, y, Z).
static func to_v3(p: Vector2, y: float = 0.05) -> Vector3:
	return Vector3(p.x, y, p.y)

static func cross2(a: Vector2, b: Vector2) -> float:
	return a.x * b.y - a.y * b.x

# Right-hand horizontal normal matching forward_xz.cross(Vector3.UP) in Godot.
static func right_normal(dir: Vector2) -> Vector2:
	if dir.length_squared() < 0.000001:
		return Vector2.ZERO
	var n: Vector2 = dir.normalized()
	return Vector2(-n.y, n.x)

# Solves p + u * d = q + v * e.
# Returns {"hit": bool, "u": float, "v": float, "point": Vector2}.
static func ray_ray_intersect(p: Vector2, d: Vector2, q: Vector2, e: Vector2) -> Dictionary:
	var denom: float = cross2(d, e)
	if absf(denom) < 0.00001:
		return {"hit": false}
	var r: Vector2 = q - p
	var u: float = cross2(r, e) / denom
	var v: float = cross2(r, d) / denom
	return {
		"hit": true,
		"u": u,
		"v": v,
		"point": p + d * u
	}

static func segments_intersect(a: Vector2, b: Vector2, c: Vector2, d: Vector2) -> Dictionary:
	var res: Dictionary = ray_ray_intersect(a, b - a, c, d - c)
	if not bool(res.get("hit", false)):
		return {"hit": false}
	var u: float = float(res.get("u", -1.0))
	var v: float = float(res.get("v", -1.0))
	if u < 0.0 or u > 1.0 or v < 0.0 or v > 1.0:
		return {"hit": false}
	return res

static func point_to_segment_distance(p: Vector2, a: Vector2, b: Vector2) -> float:
	var ab: Vector2 = b - a
	var len_sq: float = ab.length_squared()
	if len_sq < 0.000001:
		return p.distance_to(a)
	var t: float = clampf((p - a).dot(ab) / len_sq, 0.0, 1.0)
	var proj: Vector2 = a + ab * t
	return p.distance_to(proj)

# Shoelace signed area; in top-down Godot XZ (+X right, +Z down), positive = clockwise.
static func signed_area(poly: PackedVector2Array) -> float:
	var n: int = poly.size()
	if n < 3:
		return 0.0
	var accum: float = 0.0
	for i in range(n):
		var j: int = (i + 1) % n
		accum += poly[i].x * poly[j].y - poly[j].x * poly[i].y
	return accum * 0.5

static func clean_polygon(poly: PackedVector2Array, min_dist: float = 0.02) -> PackedVector2Array:
	var out: PackedVector2Array = PackedVector2Array()
	for i in range(poly.size()):
		var pt: Vector2 = poly[i]
		if out.is_empty() or out[out.size() - 1].distance_to(pt) >= min_dist:
			out.append(pt)
	while out.size() >= 2 and out[0].distance_to(out[out.size() - 1]) < min_dist:
		out.remove_at(out.size() - 1)
	return out

static func point_to_polygon_edge_distance(pt: Vector2, poly: PackedVector2Array) -> float:
	var n: int = poly.size()
	if n < 2:
		return INF
	var best: float = INF
	for i in range(n):
		var d: float = point_to_segment_distance(pt, poly[i], poly[(i + 1) % n])
		if d < best:
			best = d
	return best

static func has_self_intersection(poly: PackedVector2Array) -> bool:
	var n: int = poly.size()
	if n < 4:
		return false
	for i in range(n):
		var a1: Vector2 = poly[i]
		var a2: Vector2 = poly[(i + 1) % n]
		for j in range(i + 2, n):
			if i == 0 and j == n - 1:
				continue
			var b1: Vector2 = poly[j]
			var b2: Vector2 = poly[(j + 1) % n]
			var ix: Dictionary = segments_intersect(a1, a2, b1, b2)
			if bool(ix.get("hit", false)):
				var u: float = float(ix.get("u", 0.0))
				var v: float = float(ix.get("v", 0.0))
				if u > 0.001 and u < 0.999 and v > 0.001 and v < 0.999:
					return true
	return false

static func line_line_intersect(p1: Vector2, d1: Vector2, p2: Vector2, d2: Vector2) -> Dictionary:
	var denom: float = d1.cross(d2)
	if absf(denom) < 0.00001:
		return {"hit": false, "u": 0.0, "v": 0.0, "point": Vector2.ZERO}
	var diff: Vector2 = p2 - p1
	var u: float = diff.cross(d2) / denom
	var v: float = diff.cross(d1) / denom
	return {
		"hit": true,
		"u": u,
		"v": v,
		"point": p1 + d1 * u
	}
