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
