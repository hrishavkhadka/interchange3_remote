class_name ConflictDetector
extends RefCounted

enum ConflictType {
	CROSSING,
	MERGE,
	DIVERGE
}

enum PriorityRole {
	YIELD = -1,
	EQUAL = 0,
	PRIORITY = 1
}

const CURVE_SAMPLES: int = 16
const DEDUP_T_EPS: float = 0.035
const DEDUP_DIST_SQ: float = 0.09 # 0.30m squared
const PRIORITY_TURN_DIFF_DEG: float = 25.0

static func type_label(ctype: ConflictType) -> String:
	match ctype:
		ConflictType.CROSSING:
			return "CROSSING"
		ConflictType.MERGE:
			return "MERGE"
		ConflictType.DIVERGE:
			return "DIVERGE"
	return "UNKNOWN"

static func priority_label(role: PriorityRole) -> String:
	match role:
		PriorityRole.PRIORITY:
			return "PRIORITY"
		PriorityRole.YIELD:
			return "YIELD"
		PriorityRole.EQUAL:
			return "EQUAL"
	return "EQUAL"

# Precomputes all geometric conflicts and reservation-ready per-connector lookup tables.
# Returns:
# {
#   "conflicts": Array[Dictionary],          # canonical unique conflict records with stable id
#   "by_connector": Dictionary,              # conn_key -> Array[Dictionary] sorted by my_s_enter
#   "connector_lengths": Dictionary          # conn_key -> float (arc length in meters)
# }
static func analyze_junction(node: JunctionNode) -> Dictionary:
	var conflicts: Array[Dictionary] = []
	var by_connector: Dictionary = {}
	var connector_lengths: Dictionary = {}

	if node == null or node.active_lane_connections.is_empty():
		return {
			"conflicts": conflicts,
			"by_connector": by_connector,
			"connector_lengths": connector_lengths
		}

	var conns: Array[Dictionary] = node.active_lane_connections
	var n: int = conns.size()
	var baked: Array[Dictionary] = []
	baked.resize(n)

	for i in range(n):
		var b: Dictionary = _bake_connection(conns[i], i)
		baked[i] = b
		var ckey: String = str(b["key"])
		by_connector[ckey] = []
		connector_lengths[ckey] = float(b["total_len"])

	if n < 2:
		return {
			"conflicts": conflicts,
			"by_connector": by_connector,
			"connector_lengths": connector_lengths
		}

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

			if same_origin and same_dest:
				continue

			if same_origin:
				var div_rec: Dictionary = _build_diverge_record(ba, bb, conflicts.size())
				conflicts.append(div_rec)
				_register_directed_entries(div_rec, by_connector)
				continue

			if same_dest:
				var mrg_rec: Dictionary = _build_merge_record(ba, bb, conflicts.size())
				conflicts.append(mrg_rec)
				_register_directed_entries(mrg_rec, by_connector)
				continue

			var box_a: Rect2 = ba["aabb"]
			var box_b: Rect2 = bb["aabb"]
			if not box_a.intersects(box_b, true):
				continue

			var hits: Array[Dictionary] = _find_crossing_records(ba, bb, conflicts.size())
			for h in hits:
				conflicts.append(h)
				_register_directed_entries(h, by_connector)

	# Sort every connector's conflict list in exact order of encounter along the curve
	for ckey_item in by_connector.keys():
		var list: Array = by_connector[ckey_item]
		list.sort_custom(Callable(ConflictDetector, "_cmp_directed_by_s_enter"))

	return {
		"conflicts": conflicts,
		"by_connector": by_connector,
		"connector_lengths": connector_lengths
	}

static func detect_junction_conflicts(node: JunctionNode) -> Array[Dictionary]:
	var res: Dictionary = analyze_junction(node)
	var out: Array[Dictionary] = []
	var raw: Array = res.get("conflicts", [])
	for item in raw:
		out.append(item)
	return out

static func _register_directed_entries(rec: Dictionary, by_connector: Dictionary) -> void:
	var key_a: String = str(rec["conn_a_key"])
	var key_b: String = str(rec["conn_b_key"])
	var role_a: int = int(rec["priority_a_vs_b"])
	var role_b: int = -role_a

	var list_a: Array = by_connector[key_a]
	list_a.append({
		"conflict_id": int(rec["id"]),
		"type": rec["type"],
		"blocks_reservation": bool(rec["blocks_reservation"]),
		"other_conn_key": key_b,
		"other_conn_idx": int(rec["conn_b_idx"]),
		"point": rec["point"],
		"my_t": float(rec["t_a"]),
		"other_t": float(rec["t_b"]),
		"my_s": float(rec["s_a"]),
		"my_s_enter": float(rec["s_a_enter"]),
		"my_s_exit": float(rec["s_a_exit"]),
		"other_s": float(rec["s_b"]),
		"other_s_enter": float(rec["s_b_enter"]),
		"other_s_exit": float(rec["s_b_exit"]),
		"angle_deg": float(rec["angle_deg"]),
		"priority_role": role_a
	})

	var list_b: Array = by_connector[key_b]
	list_b.append({
		"conflict_id": int(rec["id"]),
		"type": rec["type"],
		"blocks_reservation": bool(rec["blocks_reservation"]),
		"other_conn_key": key_a,
		"other_conn_idx": int(rec["conn_a_idx"]),
		"point": rec["point"],
		"my_t": float(rec["t_b"]),
		"other_t": float(rec["t_a"]),
		"my_s": float(rec["s_b"]),
		"my_s_enter": float(rec["s_b_enter"]),
		"my_s_exit": float(rec["s_b_exit"]),
		"other_s": float(rec["s_a"]),
		"other_s_enter": float(rec["s_a_enter"]),
		"other_s_exit": float(rec["s_a_exit"]),
		"angle_deg": float(rec["angle_deg"]),
		"priority_role": role_b
	})

static func _cmp_directed_by_s_enter(a: Dictionary, b: Dictionary) -> bool:
	var sa: float = float(a.get("my_s_enter", 0.0))
	var sb: float = float(b.get("my_s_enter", 0.0))
	if absf(sa - sb) > 0.001:
		return sa < sb
	return int(a.get("conflict_id", 0)) < int(b.get("conflict_id", 0))



static func _build_diverge_record(ba: Dictionary, bb: Dictionary, next_id: int) -> Dictionary:
	var tan_a: Vector2 = _eval_cubic_dir_2d(ba["p0"], ba["p1"], ba["p2"], ba["p3"], 0.15)
	var tan_b: Vector2 = _eval_cubic_dir_2d(bb["p0"], bb["p1"], bb["p2"], bb["p3"], 0.15)
	var ang: float = rad_to_deg(acos(clampf(tan_a.dot(tan_b), -1.0, 1.0)))
	var clearance: float = maxf(float(ba["width"]), float(bb["width"])) * 0.55
	var len_a: float = float(ba["total_len"])
	var len_b: float = float(bb["total_len"])

	return {
		"id": next_id,
		"type": ConflictType.DIVERGE,
		"blocks_reservation": false,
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
		"angle_deg": ang,
		"priority_a_vs_b": PriorityRole.EQUAL
	}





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

static func _compute_priority_a_vs_b(
	turn_deg_a: float,
	turn_deg_b: float,
	is_uturn_a: bool = false,
	is_uturn_b: bool = false
) -> int:
	if is_uturn_a != is_uturn_b:
		return PriorityRole.YIELD if is_uturn_a else PriorityRole.PRIORITY
	if turn_deg_a + PRIORITY_TURN_DIFF_DEG < turn_deg_b:
		return PriorityRole.PRIORITY
	if turn_deg_b + PRIORITY_TURN_DIFF_DEG < turn_deg_a:
		return PriorityRole.YIELD
	return PriorityRole.EQUAL

static func _bake_connection(conn: Dictionary, idx: int) -> Dictionary:
	var p0: Vector2 = conn["p0"]
	var p1: Vector2 = conn["p1"]
	var p2: Vector2 = conn["p2"]
	var p3: Vector2 = conn["p3"]
	var width: float = float(conn.get("width", 3.5))
	var is_u_turn: bool = bool(conn.get("is_u_turn", false))
	var sample_count: int = 24 if is_u_turn else CURVE_SAMPLES

	var pts := PackedVector2Array()
	var ts := PackedFloat32Array()
	var ss := PackedFloat32Array()
	pts.resize(sample_count + 1)
	ts.resize(sample_count + 1)
	ss.resize(sample_count + 1)

	var min_x: float = INF
	var max_x: float = -INF
	var min_y: float = INF
	var max_y: float = -INF
	var accum_s: float = 0.0

	for k in range(sample_count + 1):
		var t: float = float(k) / float(sample_count)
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

	var d_start: Vector2 = _eval_cubic_dir_2d(p0, p1, p2, p3, 0.0)
	var d_end: Vector2 = _eval_cubic_dir_2d(p0, p1, p2, p3, 1.0)
	var turn_deg: float = rad_to_deg(acos(clampf(d_start.dot(d_end), -1.0, 1.0)))
	if is_u_turn:
		turn_deg = maxf(turn_deg, 180.0)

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
		"turn_deg": turn_deg,
		"is_u_turn": is_u_turn,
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

static func _build_merge_record(ba: Dictionary, bb: Dictionary, next_id: int) -> Dictionary:
	var pts_a: PackedVector2Array = ba["pts"]
	var pts_b: PackedVector2Array = bb["pts"]
	var ss_a: PackedFloat32Array = ba["ss"]
	var ss_b: PackedFloat32Array = bb["ss"]
	var len_a: float = float(ba["total_len"])
	var len_b: float = float(bb["total_len"])
	var merge_clear_sq: float = pow((float(ba["width"]) + float(bb["width"])) * 0.42, 2.0)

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
		"id": next_id,
		"type": ConflictType.MERGE,
		"blocks_reservation": true,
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
		"angle_deg": ang,
		"priority_a_vs_b": _compute_priority_a_vs_b(
			float(ba["turn_deg"]),
			float(bb["turn_deg"]),
			bool(ba.get("is_u_turn", false)),
			bool(bb.get("is_u_turn", false))
		)
	}

static func _find_crossing_records(ba: Dictionary, bb: Dictionary, start_id: int) -> Array[Dictionary]:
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
	var prio_ab: int = _compute_priority_a_vs_b(
		float(ba["turn_deg"]),
		float(bb["turn_deg"]),
		bool(ba.get("is_u_turn", false)),
		bool(bb.get("is_u_turn", false))
	)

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

			var sin_ang: float = maxf(sin(deg_to_rad(ang)), 0.35)
			var zone_half: float = clampf(clear_half / sin_ang, clear_half, 10.0)

			results.append({
				"id": start_id + results.size(),
				"type": ConflictType.CROSSING,
				"blocks_reservation": true,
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
				"angle_deg": ang,
				"priority_a_vs_b": prio_ab
			})

	return results
