class_name Bezier4
extends RefCounted

# Evaluates a cubic (4-point) Bezier at t in [0.0, 1.0].
# p0, p3 are anchor endpoints; p1, p2 are control handles.
static func eval_point(p0: Vector3, p1: Vector3, p2: Vector3, p3: Vector3, t: float) -> Vector3:
	var u: float = 1.0 - t
	var uu: float = u * u
	var uuu: float = uu * u
	var tt: float = t * t
	var ttt: float = tt * t
	return (uuu * p0) + (3.0 * uu * t * p1) + (3.0 * u * tt * p2) + (ttt * p3)

# Evaluates first derivative B'(t) (unnormalized tangent vector).
static func eval_tangent(p0: Vector3, p1: Vector3, p2: Vector3, p3: Vector3, t: float) -> Vector3:
	var u: float = 1.0 - t
	var d1: Vector3 = 3.0 * u * u * (p1 - p0)
	var d2: Vector3 = 6.0 * u * t * (p2 - p1)
	var d3: Vector3 = 3.0 * t * t * (p3 - p2)
	return d1 + d2 + d3

static func eval_unit_tangent(p0: Vector3, p1: Vector3, p2: Vector3, p3: Vector3, t: float) -> Vector3:
	var tan_vec: Vector3 = eval_tangent(p0, p1, p2, p3, t)
	if tan_vec.length_squared() < 0.000001:
		return (p3 - p0).normalized()
	return tan_vec.normalized()

# Exact De Casteljau subdivision of a cubic Bezier at t in [0.0, 1.0].
# Left curve parameter u maps to original t = u * ct.
# Right curve parameter v maps to original t = ct + v * (1.0 - ct).
static func split_at(p0: Vector3, p1: Vector3, p2: Vector3, p3: Vector3, t: float) -> Dictionary:
	var ct: float = clampf(t, 0.0, 1.0)
	var q0: Vector3 = p0.lerp(p1, ct)
	var q1: Vector3 = p1.lerp(p2, ct)
	var q2: Vector3 = p2.lerp(p3, ct)
	var r0: Vector3 = q0.lerp(q1, ct)
	var r1: Vector3 = q1.lerp(q2, ct)
	var mid: Vector3 = r0.lerp(r1, ct)
	return {
		"point": mid,
		"left": {"p0": p0, "p1": q0, "p2": r0, "p3": mid},
		"right": {"p0": mid, "p1": r1, "p2": q2, "p3": p3}
	}

static func sample_points(p0: Vector3, p1: Vector3, p2: Vector3, p3: Vector3, segments: int = 32) -> PackedVector3Array:
	var count: int = maxi(segments, 1)
	var pts := PackedVector3Array()
	pts.resize(count + 1)
	for i in range(count + 1):
		var t: float = float(i) / float(count)
		pts[i] = eval_point(p0, p1, p2, p3, t)
	return pts

static func sample_points_range(
	p0: Vector3,
	p1: Vector3,
	p2: Vector3,
	p3: Vector3,
	t_start: float,
	t_end: float,
	segments: int = 24
) -> PackedVector3Array:
	var count: int = maxi(segments, 1)
	var a: float = clampf(t_start, 0.0, 1.0)
	var b: float = clampf(t_end, a, 1.0)
	var pts := PackedVector3Array()
	pts.resize(count + 1)
	for i in range(count + 1):
		var frac: float = float(i) / float(count)
		var t: float = lerpf(a, b, frac)
		pts[i] = eval_point(p0, p1, p2, p3, t)
	return pts
