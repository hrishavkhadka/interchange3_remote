class_name BezierPlacement
extends RefCounted

enum PlacementMode {
	STRAIGHT,
	CURVE,
	S_CURVE
}

# Returns Dictionary with keys: p0, p1, p2, p3
static func build_control_points(
	start_pos: Vector3,
	end_pos: Vector3,
	mode: PlacementMode,
	bend_offset: float = 6.0
) -> Dictionary:
	var p0 := Vector3(start_pos.x, start_pos.y, start_pos.z)
	var p3 := Vector3(end_pos.x, end_pos.y, end_pos.z)
	var delta := p3 - p0
	var flat_delta := Vector3(delta.x, 0.0, delta.z)
	var flat_len := flat_delta.length()

	if flat_len < 0.0001:
		return {
			"p0": p0,
			"p1": p0,
			"p2": p3,
			"p3": p3
		}

	var forward_xz := flat_delta / flat_len
	# Right-hand horizontal normal in Godot's Y-up right-handed space: cross(forward, UP)
	var right_xz := forward_xz.cross(Vector3.UP).normalized()

	var p1 := p0.lerp(p3, 1.0 / 3.0)
	var p2 := p0.lerp(p3, 2.0 / 3.0)

	match mode:
		PlacementMode.STRAIGHT:
			pass
		PlacementMode.CURVE:
			p1 += right_xz * bend_offset
			p2 += right_xz * bend_offset
		PlacementMode.S_CURVE:
			p1 += right_xz * bend_offset
			p2 -= right_xz * bend_offset

	return {
		"p0": p0,
		"p1": p1,
		"p2": p2,
		"p3": p3
	}

# Builds cubic control points from multi-click points:
# - STRAIGHT: [start, end] (2 clicks)
# - CURVE: [start, mid1, end] (3 clicks)
# - S_CURVE: [start, mid1, mid2, end] (4 clicks)
static func build_from_click_points(
	points: Array[Vector3],
	mode: PlacementMode,
	bend_offset: float = 6.0
) -> Dictionary:
	if points.size() < 2:
		var single: Vector3 = points[0] if points.size() == 1 else Vector3.ZERO
		return {"p0": single, "p1": single, "p2": single, "p3": single}

	var p0: Vector3 = Vector3(points[0].x, points[0].y, points[0].z)
	var p3: Vector3 = Vector3(points[points.size() - 1].x, points[points.size() - 1].y, points[points.size() - 1].z)

	# Before any intermediate click is locked in, preview is always a straight line
	if points.size() == 2:
		return build_control_points(p0, p3, PlacementMode.STRAIGHT, 0.0)

	match mode:
		PlacementMode.STRAIGHT:
			return build_control_points(p0, p3, PlacementMode.STRAIGHT, 0.0)

		PlacementMode.CURVE:
			var m1: Vector3 = Vector3(points[1].x, points[1].y, points[1].z)
			# Place handles so the curve passes smoothly near m1 between p0 and p3
			var p1: Vector3 = p0.lerp(m1, 0.85)
			var p2: Vector3 = p3.lerp(m1, 0.85)
			return {"p0": p0, "p1": p1, "p2": p2, "p3": p3}

		PlacementMode.S_CURVE:
			# After 1st intermediate click (points = [p0, s1, cursor]): simple curve via s1
			if points.size() == 3:
				var s1_only: Vector3 = Vector3(points[1].x, points[1].y, points[1].z)
				var mid_tail: Vector3 = s1_only.lerp(p3, 0.5)
				var ch1: Vector3 = p0.lerp(s1_only, 0.85)
				var ch2: Vector3 = p3.lerp(mid_tail, 0.65)
				return {"p0": p0, "p1": ch1, "p2": ch2, "p3": p3}

			# After 2nd intermediate click (points = [p0, s1, s2, cursor]): full S-curve
			var s1: Vector3 = Vector3(points[1].x, points[1].y, points[1].z)
			var s2: Vector3 = Vector3(points[2].x, points[2].y, points[2].z)
			var sp1: Vector3 = p0.lerp(s1, 0.85)
			var sp2: Vector3 = p3.lerp(s2, 0.85)
			return {"p0": p0, "p1": sp1, "p2": sp2, "p3": p3}

	return build_control_points(p0, p3, PlacementMode.STRAIGHT, 0.0)
	
# Offsets a sampled curve horizontally by `lateral_offset` meters along the 2D right normal.
static func offset_curve_points(
	p0: Vector3,
	p1: Vector3,
	p2: Vector3,
	p3: Vector3,
	lateral_offset: float,
	segments: int = 32
) -> PackedVector3Array:
	var center_pts := Bezier4.sample_points(p0, p1, p2, p3, segments)
	var out := PackedVector3Array()
	out.resize(center_pts.size())

	var count: int = max(segments, 1)
	for i in range(center_pts.size()):
		var t: float = float(i) / float(count)
		var tan := Bezier4.eval_tangent(p0, p1, p2, p3, t)
		var flat_tan := Vector3(tan.x, 0.0, tan.z)
		if flat_tan.length_squared() < 0.000001:
			flat_tan = Vector3(p3.x - p0.x, 0.0, p3.z - p0.z)
		if flat_tan.length_squared() < 0.000001:
			flat_tan = Vector3.FORWARD
		var right_xz := flat_tan.normalized().cross(Vector3.UP).normalized()
		out[i] = center_pts[i] + right_xz * lateral_offset

	return out

static func offset_curve_points_range(
	p0: Vector3,
	p1: Vector3,
	p2: Vector3,
	p3: Vector3,
	lateral_offset: float,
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
		var base_pt: Vector3 = Bezier4.eval_point(p0, p1, p2, p3, t)
		var tan: Vector3 = Bezier4.eval_unit_tangent(p0, p1, p2, p3, t)
		var flat_tan: Vector3 = Vector3(tan.x, 0.0, tan.z)
		if flat_tan.length_squared() < 0.000001:
			flat_tan = Vector3(1.0, 0.0, 0.0)
		else:
			flat_tan = flat_tan.normalized()
		var right_vec: Vector3 = flat_tan.cross(Vector3.UP).normalized()
		pts[i] = base_pt + right_vec * lateral_offset
	return pts
