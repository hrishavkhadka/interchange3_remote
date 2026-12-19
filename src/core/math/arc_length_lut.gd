class_name ArcLengthLUT
extends RefCounted

var lengths: PackedFloat32Array = PackedFloat32Array()
var total_length: float = 0.0
var sample_count: int = 64

func build(p0: Vector3, p1: Vector3, p2: Vector3, p3: Vector3, steps: int = 64) -> void:
	sample_count = maxi(steps, 4)
	lengths.resize(sample_count + 1)
	lengths[0] = 0.0

	var accum: float = 0.0
	var prev: Vector3 = p0
	for i in range(1, sample_count + 1):
		var t: float = float(i) / float(sample_count)
		var pt: Vector3 = Bezier4.eval_point(p0, p1, p2, p3, t)
		accum += prev.distance_to(pt)
		lengths[i] = accum
		prev = pt

	total_length = accum

# Converts Bezier parameter t in [0, 1] -> distance in meters from p0.
func t_to_distance(t: float) -> float:
	if lengths.size() < 2 or total_length <= 0.000001:
		return 0.0
	var ct: float = clampf(t, 0.0, 1.0)
	var fidx: float = ct * float(lengths.size() - 1)
	var lo: int = int(floor(fidx))
	var hi: int = mini(lo + 1, lengths.size() - 1)
	var frac: float = fidx - float(lo)
	return lerpf(lengths[lo], lengths[hi], frac)

# Converts distance in meters from p0 -> Bezier parameter t in [0, 1] via binary search.
func distance_to_t(dist_meters: float) -> float:
	if lengths.size() < 2 or total_length <= 0.000001:
		return 0.0
	var target: float = clampf(dist_meters, 0.0, total_length)
	if target <= 0.0:
		return 0.0
	if target >= total_length:
		return 1.0

	var lo: int = 0
	var hi: int = lengths.size() - 1
	while lo + 1 < hi:
		var mid: int = (lo + hi) >> 1
		if lengths[mid] < target:
			lo = mid
		else:
			hi = mid

	var seg_len: float = lengths[hi] - lengths[lo]
	var frac: float = 0.0
	if seg_len > 0.000001:
		frac = (target - lengths[lo]) / seg_len
	return (float(lo) + frac) / float(lengths.size() - 1)

# Exact De Casteljau subdivision of a cubic Bezier at t in [0, 1].
# Returns {"split_point": Vector3, "left": {p0..p3}, "right": {p0..p3}}.
static func split_cubic(p0: Vector3, p1: Vector3, p2: Vector3, p3: Vector3, t: float) -> Dictionary:
	var ct: float = clampf(t, 0.0, 1.0)
	var q0: Vector3 = p0.lerp(p1, ct)
	var q1: Vector3 = p1.lerp(p2, ct)
	var q2: Vector3 = p2.lerp(p3, ct)
	var r0: Vector3 = q0.lerp(q1, ct)
	var r1: Vector3 = q1.lerp(q2, ct)
	var split_pt: Vector3 = r0.lerp(r1, ct)
	return {
		"split_point": split_pt,
		"left": {"p0": p0, "p1": q0, "p2": r0, "p3": split_pt},
		"right": {"p0": split_pt, "p1": r1, "p2": q2, "p3": p3}
	}
