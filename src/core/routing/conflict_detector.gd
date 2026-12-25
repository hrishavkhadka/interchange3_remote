class_name ConflictDetector
extends RefCounted

enum ConflictType {
	CROSSING,
	MERGE,
	DIVERGE
}

const CURVE_SAMPLES: int = 16
const DEDUP_T_EPS: float = 0.035
const DEDUP_DIST_SQ: float = 0.09 # 0.30m squared

static func type_label(ctype: ConflictType) -> String:
	match ctype:
		ConflictType.CROSSING:
			return "CROSSING"
		ConflictType.MERGE:
			return "MERGE"
		ConflictType.DIVERGE:
			return "DIVERGE"
	return "UNKNOWN"

# Analyzes all active lane connections on a junction and returns conflict records:
# {
#   "type": ConflictType,
#   "conn_a_key": String,
#   "conn_b_key": String,
#   "conn_a_idx": int,
#   "conn_b_idx": int,
#   "point": Vector2,
#   "t_a": float,
#   "t_b": float,
#   "s_a": float,
#   "s_b": float,
#   "s_a_enter": float,
#   "s_a_exit": float,
#   "s_b_enter": float,
#   "s_b_exit": float,
#   "angle_deg": float
# }
static func detect_junction_conflicts(node: JunctionNode) -> Array[Dictionary]:
	var conflicts: Array[Dictionary] = []
	if node == null or node.active_lane_connections.size() < 2:
		return conflicts

	var conns: Array[Dictionary] = node.active_lane_connections
	var n: int = conns.size()
	var baked: Array[Dictionary] = []
	baked.resize(n)
	for i in range(n):
		baked[i] = _bake_connection(conns[i], i)

	for i in range(n):
		var ba: Dictionary = baked[i]
		for j in range(i + 1, n):
			var bb: Dictionary = baked[j]

			var same_origin: bool = (
				str(ba["from_port_id"]) == str(bb["from_port_id"])
				and int(ba["from_lane"]) == int(bb["from_lane"])
			)
			var same_dest: bool = (
				str(ba["to_port_id"]) == str(bb["to_port_id"])
				and int(ba["to_lane"]) == int(bb["to_lane"])
			)

			# Identical connection (should not occur, guard anyway)
			if same_origin and same_dest:
				continue

			if same_origin:
				conflicts.append(_build_diverge_record(ba, bb))
				continue

			if same_dest:
				conflicts.append(_build_merge_record(ba, bb))
				continue

			# Fast AABB reject before polyline segment checks
			var box_a: Rect2 = ba["aabb"]
			var box_b: Rect2 = bb["aabb"]
			if not box_a.intersects(box_b, true):
				continue

			var hits: Array[Dictionary] = _find_crossing_records(ba, bb)
			for h in hits:
				conflicts.append(h)

	return conflicts

static func _bake_connection(conn: Dictionary, idx: int) -> Dictionary:
	var p0: Vector2 = conn["p0"]
	var p1: Vector2 = conn["p1"]
	var p2: Vector2 = conn["p2"]
	var p3: Vector2 = conn["p3"]
	var width: float = float(conn.get("width", 3.5))

	var pts := PackedVector2Array()
	var ts := PackedFloat32Array()
	var ss := PackedFloat32Array()
	pts.resize(CURVE_SAMPLES + 1)
	ts.resize(CURVE_SAMPLES + 1)
	ss.resize(CURVE_SAMPLES + 1)

	var min_x: float = INF
	var max_x: float = -INF
	var min_y: float = INF
	var max_y: float = -INF
	var accum_s: float = 0.0

	for k in range(CURVE_SAMPLES + 1):
		var t: float = float(k) / float(CURVE_SAMPLES)
		var pt: Vector2 = _eval_cubic_2d(p0, p1, p2, p3, t)
		pts[k] = pt
		ts[k] = t
		if k > 0:
			accum_s += pts[k - 1].distance_to(pt)
		ss[k] = accum_s
		if pt.x < min_x:
			min_x = pt.x
		if pt.x > max_x:
			max_x = pt.x
		if pt.y < min_y:
			min_y = pt.y
		if pt.y > max_y:
			max_y = pt.y

	var pad: float = 0.15
	var f_pid: String = str(conn.get("from_port_id", ""))
	var f_lane: int = int(conn.get("from_lane", 0))
	var t_pid: String = str(conn.get("to_port_id", ""))
	var t_lane: int = int(conn.get("to_lane", 0))

	return {
		"idx": idx,
		"key": LaneConnectorAlgo.make_connection_key(f_pid, f_lane, t_pid, t_lane),
		"from_port_id": f_pid,
		"from_lane": f_lane,
		"to_port_id": t_pid,
		"to_lane": t_lane,
		"width": width,
		"p0": p0,
		"p1": p1,
		"p2": p2,
		"p3": p3,
		"pts": pts,
		"ts": ts,
		"ss": ss,
		"total_len": accum_s,
		"aabb": Rect2(min_x - pad, min_y - pad, (max_x - min_x) + pad * 2.0, (max_y - min_y) + pad * 2.0)
	}

static func _build_diverge_record(ba: Dictionary, bb: Dictionary) -> Dictionary:
	var tan_a: Vector2 = _eval_cubic_dir_2d(ba["p0"], ba["p1"], ba["p2"], ba["p3"], 0.15)
	var tan_b: Vector2 = _eval_cubic_dir_2d(bb["p0"], bb["p1"], bb["p2"], bb["p3"], 0.15)
	var ang: float = rad_to_deg(acos(clampf(tan_a.dot(tan_b), -1.0, 1.0)))
	var clearance: float = maxf(float(ba["width"]), float(bb["width"])) * 0.55
	var len_a: float = float(ba["total_len"])
	var len_b: float = float(bb["total_len"])

	return {
		"type": ConflictType.DIVERGE,
		"conn_a_key": str(ba["key"]),
		"conn_b_key": str(bb["key"]),
		"conn_a_idx": int(ba["idx"]),
		"conn_b_idx": int(bb["idx"]),
		"point": ba["p0"],
		"t_a": 0.0,
		"t_b": 0.0,
		"s_a": 0.0,
		"s_b": 0.0,
		"s_a_enter": 0.0,
		"s_a_exit": minf(len_a, clearance),
		"s_b_enter": 0.0,
		"s_b_exit": minf(len_b, clearance),
		"angle_deg": ang
	}

static func _build_merge_record(ba: Dictionary, bb: Dictionary) -> Dictionary:
	var pts_a: PackedVector2Array = ba["pts"]
	var pts_b: PackedVector2Array = bb["pts"]
	var ss_a: PackedFloat32Array = ba["ss"]
	var ss_b: PackedFloat32Array = bb["ss"]
	var len_a: float = float(ba["total_len"])
	var len_b: float = float(bb["total_len"])
	var merge_clear_sq: float = pow((float(ba["width"]) + float(bb["width"])) * 0.42, 2.0)

	# Find earliest arc-length along A and B where the two curves enter lateral merge clearance
	var s_a_enter: float = maxf(0.0, len_a - float(ba["width"]))
	for ka in range(pts_a.size()):
		if _min_dist_sq_to_polyline(pts_a[ka], pts_b) <= merge_clear_sq:
			s_a_enter = ss_a[ka]
			break

	var s_b_enter: float = maxf(0.0, len_b - float(bb["width"]))
	for kb in range(pts_b.size()):
		if _min_dist_sq_to_polyline(pts_b[kb], pts_a) <= merge_clear_sq:
			s_b_enter = ss_b[kb]
			break

	var tan_a: Vector2 = _eval_cubic_dir_2d(ba["p0"], ba["p1"], ba["p2"], ba["p3"], 0.85)
	var tan_b: Vector2 = _eval_cubic_dir_2d(bb["p0"], bb["p1"], bb["p2"], bb["p3"], 0.85)
	var ang: float = rad_to_deg(acos(clampf(tan_a.dot(tan_b), -1.0, 1.0)))

	return {
		"type": ConflictType.MERGE,
		"conn_a_key": str(ba["key"]),
		"conn_b_key": str(bb["key"]),
		"conn_a_idx": int(ba["idx"]),
		"conn_b_idx": int(bb["idx"]),
		"point": ba["p3"],
		"t_a": 1.0,
		"t_b": 1.0,
		"s_a": len_a,
		"s_b": len_b,
		"s_a_enter": s_a_enter,
		"s_a_exit": len_a,
		"s_b_enter": s_b_enter,
		"s_b_exit": len_b,
		"angle_deg": ang
	}

static func _find_crossing_records(ba: Dictionary, bb: Dictionary) -> Array[Dictionary]:
	var results: Array[Dictionary] = []
	var pts_a: PackedVector2Array = ba["pts"]
	var pts_b: PackedVector2Array = bb["pts"]
	var ts_a: PackedFloat32Array = ba["ts"]
	var ts_b: PackedFloat32Array = bb["ts"]
	var ss_a: PackedFloat32Array = ba["ss"]
	var ss_b: PackedFloat32Array = bb["ss"]
	var len_a: float = float(ba["total_len"])
	var len_b: float = float(bb["total_len"])
	var clear_half: float = maxf(float(ba["width"]), float(bb["width"])) * 0.60

	var seg_count_a: int = pts_a.size() - 1
	var seg_count_b: int = pts_b.size() - 1

	for ka in range(seg_count_a):
		var a0: Vector2 = pts_a[ka]
		var a1: Vector2 = pts_a[ka + 1]
		for kb in range(seg_count_b):
			var b0: Vector2 = pts_b[kb]
			var b1: Vector2 = pts_b[kb + 1]
			var hit: Dictionary = _segment_intersect_2d(a0, a1, b0, b1)
			if hit.is_empty():
				continue

			var u: float = float(hit["u"])
			var v: float = float(hit["v"])
			var pt: Vector2 = hit["point"]
			var t_a: float = lerpf(ts_a[ka], ts_a[ka + 1], u)
			var t_b: float = lerpf(ts_b[kb], ts_b[kb + 1], v)

			var is_dup: bool = false
			for ex in results:
				var ex_pt: Vector2 = ex["point"]
				if pt.distance_squared_to(ex_pt) <= DEDUP_DIST_SQ \
						or (absf(t_a - float(ex["t_a"])) <= DEDUP_T_EPS and absf(t_b - float(ex["t_b"])) <= DEDUP_T_EPS):
					is_dup = true
					break
			if is_dup:
				continue

			var s_a: float = lerpf(ss_a[ka], ss_a[ka + 1], u)
			var s_b: float = lerpf(ss_b[kb], ss_b[kb + 1], v)
			var tan_a: Vector2 = _eval_cubic_dir_2d(ba["p0"], ba["p1"], ba["p2"], ba["p3"], t_a)
			var tan_b: Vector2 = _eval_cubic_dir_2d(bb["p0"], bb["p1"], bb["p2"], bb["p3"], t_b)
			var ang: float = rad_to_deg(acos(clampf(tan_a.dot(tan_b), -1.0, 1.0)))

			# Shallow crossings stay inside each other's lane width longer than 90-deg crossings
			var sin_ang: float = maxf(sin(deg_to_rad(ang)), 0.35)
			var zone_half: float = clampf(clear_half / sin_ang, clear_half, 10.0)

			results.append({
				"type": ConflictType.CROSSING,
				"conn_a_key": str(ba["key"]),
				"conn_b_key": str(bb["key"]),
				"conn_a_idx": int(ba["idx"]),
				"conn_b_idx": int(bb["idx"]),
				"point": pt,
				"t_a": t_a,
				"t_b": t_b,
				"s_a": s_a,
				"s_b": s_b,
				"s_a_enter": maxf(0.0, s_a - zone_half),
				"s_a_exit": minf(len_a, s_a + zone_half),
				"s_b_enter": maxf(0.0, s_b - zone_half),
				"s_b_exit": minf(len_b, s_b + zone_half),
				"angle_deg": ang
			})

	return results

static func _eval_cubic_2d(p0: Vector2, p1: Vector2, p2: Vector2, p3: Vector2, t: float) -> Vector2:
	var u: float = 1.0 - t
	return (u * u * u) * p0 + (3.0 * u * u * t) * p1 + (3.0 * u * t * t) * p2 + (t * t * t) * p3

static func _eval_cubic_dir_2d(p0: Vector2, p1: Vector2, p2: Vector2, p3: Vector2, t: float) -> Vector2:
	var u: float = 1.0 - t
	var d: Vector2 = 3.0 * u * u * (p1 - p0) + 6.0 * u * t * (p2 - p1) + 3.0 * t * t * (p3 - p2)
	if d.length_squared() > 0.000001:
		return d.normalized()
	var chord: Vector2 = p3 - p0
	return chord.normalized() if chord.length_squared() > 0.000001 else Vector2.RIGHT

static func _segment_intersect_2d(a0: Vector2, a1: Vector2, b0: Vector2, b1: Vector2) -> Dictionary:
	var r: Vector2 = a1 - a0
	var s: Vector2 = b1 - b0
	var denom: float = r.cross(s)
	if absf(denom) < 0.000001:
		return {}
	var qp: Vector2 = b0 - a0
	var u: float = qp.cross(s) / denom
	var v: float = qp.cross(r) / denom
	if u >= -0.0001 and u <= 1.0001 and v >= -0.0001 and v <= 1.0001:
		var cu: float = clampf(u, 0.0, 1.0)
		var cv: float = clampf(v, 0.0, 1.0)
		return {"u": cu, "v": cv, "point": a0 + r * cu}
	return {}

static func _min_dist_sq_to_polyline(pt: Vector2, poly: PackedVector2Array) -> float:
	var best: float = INF
	for i in range(poly.size() - 1):
		var a: Vector2 = poly[i]
		var b: Vector2 = poly[i + 1]
		var ab: Vector2 = b - a
		var ab_len_sq: float = ab.length_squared()
		var proj: Vector2 = a
		if ab_len_sq > 0.000001:
			var t: float = clampf((pt - a).dot(ab) / ab_len_sq, 0.0, 1.0)
			proj = a + ab * t
		var d_sq: float = pt.distance_squared_to(proj)
		if d_sq < best:
			best = d_sq
	return best
