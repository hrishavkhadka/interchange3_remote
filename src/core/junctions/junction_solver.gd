class_name JunctionSolver
extends RefCounted

const MAX_CUTBACK_METERS: float = 44.0
const MAX_SHARED_SEGMENT_CUT_RATIO: float = 0.48
const MIN_REMAINING_SEGMENT_BODY: float = 3.0
const SPILLOVER_MARGIN_M: float = 4.0
const SPILLOVER_CLEAR_PAST_NODE_M: float = 0.5
const COMPOUND_MAX_NODES: int = 3
const COMPOUND_TRIGGER_MARGIN_M: float = 3.5
const MAX_COMPOUND_LINK_LENGTH_M: float = 36.0
const PARALLEL_GORE_DEG: float = 4.0
const ACUTE_GORE_DEG: float = 24.0
const COLLINEAR_MIN_DEG: float = 162.0
const COLLINEAR_MAX_DEG: float = 198.0
const CONTINUATION_MIN_DEG: float = 170.0
const MAX_COMPATIBLE_TURN_DEG: float = 150.0

# --- Lane Connection & Envelope Builders ---

#static func _get_sorted_port_lanes(port: ConnectionPort, mouth: Dictionary, want_incoming: bool) -> Array[Dictionary]:
#	var out_cut: Vector2 = mouth["out_cut"]
#	var c_cut: Vector2 = mouth["c_cut"]
#	var travel_ref: Vector2 = -out_cut if want_incoming else out_cut
#	var driver_right: Vector2 = Geom2D.right_normal(travel_ref)
#
#	var items: Array[Dictionary] = []
#	for a_item in port.lane_anchors:
#		var a_dict: Dictionary = a_item
#		if bool(a_dict.get("is_incoming", false)) != want_incoming:
#			continue
#		var pos_2d: Vector2 = a_dict.get("pos", Vector2.ZERO)
#		var lat_key: float = (pos_2d - c_cut).dot(driver_right)
#		items.append({
#			"lane_index": int(a_dict.get("lane_index", 0)),
#			"pos": pos_2d,
#			"dir": a_dict.get("dir", travel_ref),
#			"width": float(a_dict.get("width", 3.5)),
#			"lat_key": lat_key
#		})
#
#	items.sort_custom(Callable(JunctionSolver, "_cmp_lat_key"))
#	return items

#static func _cmp_lat_key(a: Dictionary, b: Dictionary) -> bool:
#	return float(a.get("lat_key", 0.0)) < float(b.get("lat_key", 0.0))

#static func _cmp_target_order(a: Dictionary, b: Dictionary) -> bool:
#	var ta: float = float(a.get("turn_rad", 0.0))
#	var tb: float = float(b.get("turn_rad", 0.0))
#	if absf(ta - tb) > deg_to_rad(10.0):
#		return ta < tb
#	return float(a.get("lat_bias", 0.0)) < float(b.get("lat_bias", 0.0))

#static func _map_lane_slice_monotonic(n_src: int, n_dst: int, src_offset: int) -> Array[Vector2i]:
#	var pairs: Array[Vector2i] = []
#	if n_src <= 0 or n_dst <= 0:
#		return pairs
#	if n_src == n_dst:
#		for k in range(n_src):
#			pairs.append(Vector2i(src_offset + k, k))
#	elif n_src > n_dst:
#		for s in range(n_src):
#			var d: int = int(floor(float(s) * float(n_dst) / float(n_src)))
#			d = clampi(d, 0, n_dst - 1)
#			pairs.append(Vector2i(src_offset + s, d))
#	else:
#		for d in range(n_dst):
#			var s: int = int(floor(float(d) * float(n_src) / float(n_dst)))
#			s = clampi(s, 0, n_src - 1)
#			pairs.append(Vector2i(src_offset + s, d))
#	return pairs
	
#static func _build_lane_bezier_2d(p0: Vector2, d0: Vector2, p3: Vector2, d3: Vector2) -> Dictionary:
#	var chord: Vector2 = p3 - p0
#	var dist: float = chord.length()
#	if dist < 0.05:
#		return {"p0": p0, "p1": p0, "p2": p3, "p3": p3}
#
#	var dot_dir: float = clampf(d0.dot(d3), -1.0, 1.0)
#	if dot_dir > 0.88:
#		var h: float = clampf(dist * 0.40, 0.4, maxf(dist * 0.48, 14.0))
#		return {
#			"p0": p0,
#			"p1": p0 + d0 * h,
#			"p2": p3 - d3 * h,
#			"p3": p3
#		}
#
#	# Sharp turns / hairpins / U-turns (> ~104 deg deflection, e.g. A -> B):
#	# use compact teardrop handles so curves stay neatly inside the junction without overshooting.
#	if dot_dir < -0.25:
#		var h0_u: float = clampf(dist * 0.45 + maxf(0.0, chord.dot(d0)) * 0.35, 1.2, 24.0)
#		var h1_u: float = clampf(dist * 0.45 + maxf(0.0, chord.dot(d3)) * 0.35, 1.2, 24.0)
#		return {
#			"p0": p0,
#			"p1": p0 + d0 * h0_u,
#			"p2": p3 - d3 * h1_u,
#			"p3": p3
#		}
#
#	var ix: Dictionary = Geom2D.line_line_intersect(p0, d0, p3, -d3)
#	if bool(ix.get("hit", false)):
#		var u: float = float(ix.get("u", -1.0))
#		var v: float = float(ix.get("v", -1.0))
#		if u > 0.1 and v > 0.1 and u < dist * 2.5 and v < dist * 2.5:
#			var h0: float = clampf(u * 0.58, 0.35, dist * 1.05)
#			var h1: float = clampf(v * 0.58, 0.35, dist * 1.05)
#			return {
#				"p0": p0,
#				"p1": p0 + d0 * h0,
#				"p2": p3 - d3 * h1,
#				"p3": p3
#			}
#
#	var h_fb: float = clampf(dist * 0.38, 0.4, 16.0)
#	return {
#		"p0": p0,
#		"p1": p0 + d0 * h_fb,
#		"p2": p3 - d3 * h_fb,
#		"p3": p3
#	}

static func _cmp_poly_area_desc(a: Dictionary, b: Dictionary) -> bool:
	return float(a.get("area", 0.0)) > float(b.get("area", 0.0))

# --- Cutback & Fallback Curb Helpers ---

static func _desired_fillet_arm(gap_rad: float, compatible: bool) -> float:
	var half_g: float = clampf(gap_rad * 0.5, deg_to_rad(14.0), deg_to_rad(78.0))
	if compatible:
		return clampf(4.5 / tan(half_g), 3.0, 8.0)
	return clampf(2.6 / tan(half_g), 2.5, 4.8)

static func _sort_leg_entries_cw(leg_entries: Array[Dictionary]) -> void:
	var n: int = leg_entries.size()
	if n <= 1:
		return

	var centroid: Vector2 = Vector2.ZERO
	for entry in leg_entries:
		centroid += entry["pos_2d"]
	centroid /= float(n)

	var r_ports: float = 0.0
	for entry in leg_entries:
		var d: float = entry["pos_2d"].distance_to(centroid)
		if d > r_ports:
			r_ports = d

	var probe_dist: float = r_ports + 4.0
	for entry in leg_entries:
		var probe: Vector2 = entry["pos_2d"] + entry["out_dir"] * probe_dist
		var rel: Vector2 = probe - centroid
		entry["sort_key"] = fposmod(atan2(rel.y, rel.x), TAU)

	leg_entries.sort_custom(Callable(JunctionSolver, "_cmp_sort_key"))

static func _cmp_sort_key(a: Dictionary, b: Dictionary) -> bool:
	return float(a.get("sort_key", 0.0)) < float(b.get("sort_key", 0.0))

static func _compute_corner_gaps(leg_entries: Array[Dictionary]) -> PackedFloat32Array:
	var n: int = leg_entries.size()
	var gaps := PackedFloat32Array()
	gaps.resize(n)
	if n == 2:
		var out_0: Vector2 = leg_entries[0]["out_dir"]
		var out_1: Vector2 = leg_entries[1]["out_dir"]
		var g0: float = fposmod(atan2(out_0.cross(out_1), clampf(out_0.dot(out_1), -1.0, 1.0)), TAU)
		if g0 < 0.001:
			g0 = PI
		gaps[0] = g0
		gaps[1] = TAU - g0
		return gaps

	var neg_converge_limit: float = -deg_to_rad(35.0)
	for i in range(n):
		var j: int = (i + 1) % n
		var out_a: Vector2 = leg_entries[i]["out_dir"]
		var out_b: Vector2 = leg_entries[j]["out_dir"]
		var s_ang: float = atan2(out_a.cross(out_b), clampf(out_a.dot(out_b), -1.0, 1.0))
		if s_ang >= neg_converge_limit:
			gaps[i] = s_ang
		else:
			gaps[i] = s_ang + TAU
	return gaps

static func _compute_leg_max_cutback(seg: RoadSegment, port: ConnectionPort, graph: RoadGraph) -> float:
	var seg_len: float = seg.get_length()
	if seg_len <= MIN_REMAINING_SEGMENT_BODY:
		return 0.0

	var other_pid: String = seg.end_port_id if port.is_start else seg.start_port_id
	var other_port: ConnectionPort = graph.ports.get(other_pid)
	var other_node: JunctionNode = graph.nodes.get(other_port.node_id) if other_port != null else null

	if other_node == null or other_node.port_ids.size() <= 1 or other_node.kind == JunctionNode.NodeKind.CONTINUATION:
		return minf(MAX_CUTBACK_METERS, maxf(0.0, seg_len - MIN_REMAINING_SEGMENT_BODY))

	var other_cut: float = other_port.cutback_dist if other_port != null else 0.0
	if other_cut > 0.05:
		return minf(MAX_CUTBACK_METERS, maxf(0.0, seg_len - other_cut - MIN_REMAINING_SEGMENT_BODY))
	return minf(MAX_CUTBACK_METERS, seg_len * MAX_SHARED_SEGMENT_CUT_RATIO)

static func _enforce_forward_facing_corners(
	mouth_data: Array[Dictionary],
	pair_meta: Array[Dictionary],
	cutbacks: PackedFloat32Array,
	max_cutbacks: PackedFloat32Array
) -> bool:
	var changed: bool = false
	var n_legs: int = mouth_data.size()
	var min_check_rad: float = deg_to_rad(ACUTE_GORE_DEG)
	var max_check_rad: float = deg_to_rad(154.0)

	for i in range(n_legs):
		var j: int = (i + 1) % n_legs
		var pm: Dictionary = pair_meta[i]
		var gap_rad: float = float(pm.get("gap_rad", PI * 0.5))
		if gap_rad < min_check_rad or gap_rad > max_check_rad:
			continue

		var ma: Dictionary = mouth_data[i]
		var mb: Dictionary = mouth_data[j]
		var r_a: Vector2 = ma["r_cut"]
		var in_a: Vector2 = -ma["out_cut"]
		var l_b: Vector2 = mb["l_cut"]
		var in_b: Vector2 = -mb["out_cut"]

		var ix: Dictionary = Geom2D.line_line_intersect(r_a, in_a, l_b, in_b)
		if not bool(ix.get("hit", false)):
			continue

		var u_in: float = float(ix.get("u", 0.0))
		var v_in: float = float(ix.get("v", 0.0))
		var compatible: bool = bool(pm.get("compatible", true))
		var min_arm: float = _desired_fillet_arm(gap_rad, compatible)

		if v_in < min_arm - 0.05 and cutbacks[j] + 0.02 < max_cutbacks[j]:
			var step_b: float = minf(min_arm - v_in, 6.0)
			cutbacks[j] = minf(cutbacks[j] + step_b, max_cutbacks[j])
			changed = true

		if u_in < min_arm - 0.05 and cutbacks[i] + 0.02 < max_cutbacks[i]:
			var step_a: float = minf(min_arm - u_in, 6.0)
			cutbacks[i] = minf(cutbacks[i] + step_a, max_cutbacks[i])
			changed = true

	return changed

static func _align_parallel_sibling_mouths(
	leg_entries: Array[Dictionary],
	anchor_2d: Vector2,
	cutbacks: PackedFloat32Array,
	max_cutbacks: PackedFloat32Array
) -> bool:
	var changed: bool = false
	var n_legs: int = leg_entries.size()
	var sync_rad: float = deg_to_rad(14.0)

	for i in range(n_legs):
		for j in range(i + 1, n_legs):
			var a: Dictionary = leg_entries[i]
			var b: Dictionary = leg_entries[j]
			var out_a: Vector2 = a["out_dir"]
			var out_b: Vector2 = b["out_dir"]
			var ang_ij: float = acos(clampf(out_a.dot(out_b), -1.0, 1.0))
			if ang_ij > sync_rad:
				continue

			var avg_out: Vector2 = out_a + out_b
			if avg_out.length_squared() < 0.00001:
				continue
			avg_out = avg_out.normalized()
			var avg_right: Vector2 = Geom2D.right_normal(avg_out)

			var pos_a: Vector2 = a["pos_2d"]
			var pos_b: Vector2 = b["pos_2d"]
			var delta_pos: Vector2 = pos_b - pos_a
			var long_sep: float = absf(delta_pos.dot(avg_out))
			var lat_sep: float = absf(delta_pos.dot(avg_right))
			if long_sep > 4.0 and lat_sep > (float(a["half_w"]) + float(b["half_w"]) + 3.0):
				continue

			var proj_a: float = (pos_a - anchor_2d).dot(avg_out) + cutbacks[i] * out_a.dot(avg_out)
			var proj_b: float = (pos_b - anchor_2d).dot(avg_out) + cutbacks[j] * out_b.dot(avg_out)
			var target_proj: float = maxf(proj_a, proj_b)

			if target_proj - proj_a > 0.08 and cutbacks[i] + 0.01 < max_cutbacks[i]:
				var denom_a: float = maxf(0.5, out_a.dot(avg_out))
				cutbacks[i] = minf(cutbacks[i] + (target_proj - proj_a) / denom_a, max_cutbacks[i])
				changed = true

			if target_proj - proj_b > 0.08 and cutbacks[j] + 0.01 < max_cutbacks[j]:
				var denom_b: float = maxf(0.5, out_b.dot(avg_out))
				cutbacks[j] = minf(cutbacks[j] + (target_proj - proj_b) / denom_b, max_cutbacks[j])
				changed = true

	return changed

static func _legs_have_compatible_flow(a: Dictionary, b: Dictionary, n_legs: int = 3) -> bool:
	var a_in: Array = a["in_lane_pts"]
	var a_out: Array = a["out_lane_pts"]
	var b_in: Array = b["in_lane_pts"]
	var b_out: Array = b["out_lane_pts"]
	var has_flow: bool = (not a_in.is_empty() and not b_out.is_empty()) or (not b_in.is_empty() and not a_out.is_empty())
	if not has_flow:
		return false
	var out_a: Vector2 = a["out_dir"]
	var out_b: Vector2 = b["out_dir"]
	return _is_turn_allowed_default(-out_a, out_b, n_legs)

static func _max_compatible_lateral_shift(a: Dictionary, b: Dictionary) -> float:
	var ref_right: Vector2 = a["right_dir"]
	var max_shift: float = 0.0

	var a_in: Array = a["in_lane_pts"]
	var b_out: Array = b["out_lane_pts"]
	for pa_item in a_in:
		var pa: Vector2 = pa_item
		for pb_item in b_out:
			var pb: Vector2 = pb_item
			var d: float = absf((pb - pa).dot(ref_right))
			if d > max_shift:
				max_shift = d

	var b_in: Array = b["in_lane_pts"]
	var a_out: Array = a["out_lane_pts"]
	for pb_item in b_in:
		var pb: Vector2 = pb_item
		for pa_item in a_out:
			var pa: Vector2 = pa_item
			var d: float = absf((pb - pa).dot(ref_right))
			if d > max_shift:
				max_shift = d

	return max_shift

static func _compatible_lane_intersection_cutbacks(
	a: Dictionary,
	b: Dictionary,
	max_reach: float,
	setback: float
) -> Vector2:
	var out_a: Vector2 = a["out_dir"]
	var out_b: Vector2 = b["out_dir"]
	var req_a: float = 0.0
	var req_b: float = 0.0

	var pairs: Array = [
		[a["in_lane_pts"], b["out_lane_pts"]],
		[a["out_lane_pts"], b["in_lane_pts"]]
	]
	for pair_set in pairs:
		var pts_a: Array = pair_set[0]
		var pts_b: Array = pair_set[1]
		for pa_item in pts_a:
			var pa: Vector2 = pa_item
			for pb_item in pts_b:
				var pb: Vector2 = pb_item
				var ix: Dictionary = Geom2D.line_line_intersect(pa, out_a, pb, out_b)
				if bool(ix.get("hit", false)):
					var u: float = float(ix.get("u", -999.0))
					var v: float = float(ix.get("v", -999.0))
					if u > 0.0 and u <= MAX_CUTBACK_METERS and v > -max_reach and v <= MAX_CUTBACK_METERS:
						req_a = maxf(req_a, u + setback)
					if v > 0.0 and v <= MAX_CUTBACK_METERS and u > -max_reach and u <= MAX_CUTBACK_METERS:
						req_b = maxf(req_b, v + setback)

	return Vector2(req_a, req_b)

static func _evaluate_all_mouths(leg_entries: Array[Dictionary], cutbacks: PackedFloat32Array) -> Array[Dictionary]:
	var mouths: Array[Dictionary] = []
	for i in range(leg_entries.size()):
		var entry: Dictionary = leg_entries[i]
		var chain: Dictionary = entry.get("chain", {})
		var m_info: Dictionary = _sample_chain_mouth(entry["port"], entry["seg"], chain, cutbacks[i])
		mouths.append(m_info)
	return mouths

static func _do_mouths_or_ribbons_collide(
	leg_entries: Array[Dictionary],
	mouth_data: Array[Dictionary],
	cutbacks: PackedFloat32Array,
	idx_a: int,
	idx_b: int
) -> bool:
	var ma: Dictionary = mouth_data[idx_a]
	var mb: Dictionary = mouth_data[idx_b]
	var la: Vector2 = ma["l_cut"]
	var ra: Vector2 = ma["r_cut"]
	var lb: Vector2 = mb["l_cut"]
	var rb: Vector2 = mb["r_cut"]

	var ix_m: Dictionary = Geom2D.segments_intersect(la, ra, lb, rb)
	if bool(ix_m.get("hit", false)):
		return true

	var chain_a: Dictionary = leg_entries[idx_a].get("chain", {})
	var chain_b: Dictionary = leg_entries[idx_b].get("chain", {})

	var stub_a: Dictionary = _sample_curb_pair_on_chain(
		chain_a, leg_entries[idx_a]["seg"], leg_entries[idx_a]["port"], cutbacks[idx_a] + 2.5
	)
	var stub_b: Dictionary = _sample_curb_pair_on_chain(
		chain_b, leg_entries[idx_b]["seg"], leg_entries[idx_b]["port"], cutbacks[idx_b] + 2.5
	)
	var la2: Vector2 = stub_a["l_pt"]
	var ra2: Vector2 = stub_a["r_pt"]
	var lb2: Vector2 = stub_b["l_pt"]
	var rb2: Vector2 = stub_b["r_pt"]

	var a_edges: Array = [[la, la2], [ra, ra2]]
	var b_edges: Array = [[lb, lb2], [rb, rb2], [lb, rb]]
	for ae in a_edges:
		for be in b_edges:
			var ix_e: Dictionary = Geom2D.segments_intersect(ae[0], ae[1], be[0], be[1])
			if bool(ix_e.get("hit", false)):
				return true

	for be in [[lb, lb2], [rb, rb2]]:
		var ix_am: Dictionary = Geom2D.segments_intersect(la, ra, be[0], be[1])
		if bool(ix_am.get("hit", false)):
			return true

	return false

static func _sample_curb_pair(seg: RoadSegment, port: ConnectionPort, dist_from_port: float) -> Dictionary:
	var seg_len: float = seg.get_length()
	var s: float = clampf(dist_from_port, 0.0, seg_len)
	var t: float = seg.lut.distance_to_t(s) if port.is_start else seg.lut.distance_to_t(maxf(0.0, seg_len - s))
	var c2: Vector2 = Geom2D.xz(Bezier4.eval_point(seg.p0, seg.p1, seg.p2, seg.p3, t))
	var tan2: Vector2 = Geom2D.xz(Bezier4.eval_unit_tangent(seg.p0, seg.p1, seg.p2, seg.p3, t))
	if not port.is_start:
		tan2 = -tan2
	var out2: Vector2 = tan2.normalized() if tan2.length_squared() > 0.000001 else port.out_dir
	var r2: Vector2 = Geom2D.right_normal(out2)
	var hw: float = seg.road_type.total_width * 0.5
	return {
		"c_pt": c2,
		"l_pt": c2 - r2 * hw,
		"r_pt": c2 + r2 * hw
	}
	
static func _compute_safe_inward_depth(
	mouth_data: Array[Dictionary],
	r_a: Vector2,
	l_b: Vector2,
	depth_ratio: float = 0.58
) -> float:
	var chord: Vector2 = l_b - r_a
	if chord.length_squared() < 0.0001:
		return 2.0
	var chord_in: Vector2 = Geom2D.right_normal(chord.normalized())
	var max_other_depth: float = 0.0
	for m in mouth_data:
		for pt_key in ["l_cut", "r_cut"]:
			var pt: Vector2 = m[pt_key]
			var d: float = (pt - r_a).dot(chord_in)
			if d > max_other_depth:
				max_other_depth = d
	return clampf(max_other_depth * depth_ratio, 1.5, 22.0)

static func _assemble_boundary_polygon(
	mouth_data: Array[Dictionary],
	pair_meta: Array[Dictionary],
	out_records: Array[Dictionary],
	use_fillets: bool
) -> PackedVector2Array:
	out_records.clear()
	var raw_poly := PackedVector2Array()
	var n_legs: int = mouth_data.size()
	var col_min_rad: float = deg_to_rad(COLLINEAR_MIN_DEG)
	var col_max_rad: float = deg_to_rad(COLLINEAR_MAX_DEG)
	var parallel_rad: float = deg_to_rad(PARALLEL_GORE_DEG)

	for i in range(n_legs):
		var j: int = (i + 1) % n_legs
		var ma: Dictionary = mouth_data[i]
		var mb: Dictionary = mouth_data[j]
		var pm: Dictionary = pair_meta[i]

		var l_a: Vector2 = ma["l_cut"]
		var r_a: Vector2 = ma["r_cut"]
		var out_a: Vector2 = ma["out_cut"]
		var in_a: Vector2 = -out_a
		var l_b: Vector2 = mb["l_cut"]
		var out_b: Vector2 = mb["out_cut"]
		var in_b: Vector2 = -out_b
		var span_dist: float = r_a.distance_to(l_b)

		# Use actual cutback-mouth tangent angle if curved ramps have diverged past PARALLEL_GORE_DEG
		var gap_rad: float = float(pm.get("gap_rad", PI * 0.5))
		var cut_ang: float = atan2(out_a.cross(out_b), clampf(out_a.dot(out_b), -1.0, 1.0))
		if gap_rad <= parallel_rad and cut_ang > parallel_rad:
			gap_rad = cut_ang

		var compatible: bool = bool(pm.get("compatible", true))

		var rec: Dictionary = {
			"leg_a": i,
			"leg_b": j,
			"corner_type": str(pm.get("corner_type", "DIRECT_SPAN")),
			"has_apex": false,
			"apex": Vector2.ZERO,
			"r0_a": r_a,
			"l0_b": l_b,
			"l_cut_a": l_a,
			"r_cut_a": r_a,
			"l_cut_b": l_b
		}

		raw_poly.append(l_a)
		raw_poly.append(r_a)

		if use_fillets and span_dist > 0.2:
			if gap_rad >= col_min_rad and gap_rad <= col_max_rad:
				var chord_dir: Vector2 = (l_b - r_a) / span_dist
				var proj_a: float = in_a.dot(chord_dir)
				var proj_b: float = in_b.dot(-chord_dir)
				if proj_a > 0.2 and proj_b > 0.2:
					var h_taper: float = clampf(span_dist * 0.40, 0.6, 12.0)
					_append_cubic_bridge_2d(raw_poly, r_a, r_a + in_a * h_taper, l_b + in_b * h_taper, l_b, 6)
				rec["corner_type"] = "OUTER_SPAN"
			elif gap_rad > col_max_rad:
				var ix_out: Dictionary = Geom2D.line_line_intersect(r_a, in_a, l_b, in_b)
				var built_outer: bool = false
				if bool(ix_out.get("hit", false)):
					var u_o: float = float(ix_out.get("u", -1.0))
					var v_o: float = float(ix_out.get("v", -1.0))
					if u_o > 0.05 and v_o > 0.05:
						var h_a: float = minf(u_o * 0.65, span_dist * 1.35)
						var h_b: float = minf(v_o * 0.65, span_dist * 1.35)
						_append_cubic_bridge_2d(raw_poly, r_a, r_a + in_a * h_a, l_b + in_b * h_b, l_b, 8)
						built_outer = true
				if not built_outer:
					var h_fallback: float = span_dist * 0.45
					_append_cubic_bridge_2d(raw_poly, r_a, r_a + in_a * h_fallback, l_b + in_b * h_fallback, l_b, 6)
				rec["corner_type"] = "OUTER_BEND"
			elif gap_rad <= parallel_rad:
				rec["corner_type"] = "GORE_SEAM"
			else:
				var ix: Dictionary = Geom2D.line_line_intersect(r_a, in_a, l_b, in_b)
				var built_corner: bool = false
				if bool(ix.get("hit", false)):
					var u_in: float = float(ix.get("u", -1.0))
					var v_in: float = float(ix.get("v", -1.0))
					if u_in > 0.08 and v_in > 0.08:
						var apex: Vector2 = ix.get("point", Vector2.ZERO)
						var chord_in: Vector2 = Geom2D.right_normal((l_b - r_a) / span_dist)
						var apex_depth: float = (apex - r_a).dot(chord_in)
						var depth_ratio: float = 0.58 if compatible else 0.34
						var safe_depth: float = _compute_safe_inward_depth(mouth_data, r_a, l_b, depth_ratio)
						var depth_scale: float = 1.0
						if apex_depth > safe_depth and apex_depth > 0.01:
							depth_scale = safe_depth / apex_depth

						var angle_fade: float = clampf((rad_to_deg(gap_rad) - PARALLEL_GORE_DEG) / 14.0, 0.0, 1.0)
						var d_a: float = u_in * depth_scale * angle_fade
						var d_b: float = v_in * depth_scale * angle_fade
						var max_r: float = 9.0 if compatible else 3.8
						var fillet_r: float = minf(minf(d_a, d_b), max_r)

						var t_a: Vector2 = r_a + in_a * maxf(0.0, d_a - fillet_r)
						var t_b: Vector2 = l_b + in_b * maxf(0.0, d_b - fillet_r)
						var c_p1: Vector2 = r_a + in_a * (d_a - fillet_r * 0.42)
						var c_p2: Vector2 = l_b + in_b * (d_b - fillet_r * 0.42)

						if r_a.distance_to(t_a) > 0.12:
							raw_poly.append(t_a)
						if t_a.distance_to(t_b) > 0.12:
							_append_cubic_bridge_2d(raw_poly, t_a, c_p1, c_p2, t_b, 7)
						if t_b.distance_to(l_b) > 0.12:
							raw_poly.append(t_b)

						if depth_scale >= 0.99:
							rec["has_apex"] = true
							rec["apex"] = apex
						rec["corner_type"] = "FILLET_CORNER" if compatible else "GORE_CORNER"
						built_corner = true

				if not built_corner:
					var chord_dir: Vector2 = (l_b - r_a) / span_dist
					var proj_a: float = in_a.dot(chord_dir)
					var proj_b: float = in_b.dot(-chord_dir)
					if proj_a > 0.15 and proj_b > 0.15:
						var h_len: float = minf(span_dist * 0.34, 6.0)
						_append_cubic_bridge_2d(raw_poly, r_a, r_a + in_a * h_len, l_b + in_b * h_len, l_b, 5)

		out_records.append(rec)

	return raw_poly

static func _apply_port_cutback(port: ConnectionPort, seg: RoadSegment, cutback_m: float) -> Dictionary:
	var seg_len: float = seg.get_length()
	var t_cut: float = 0.0
	if port.is_start:
		t_cut = seg.lut.distance_to_t(cutback_m)
		seg.t_cut_start = t_cut
	else:
		t_cut = seg.lut.distance_to_t(maxf(0.0, seg_len - cutback_m))
		seg.t_cut_end = t_cut

	if seg.t_cut_start > seg.t_cut_end:
		var mid_t: float = 0.5 * (seg.t_cut_start + seg.t_cut_end)
		seg.t_cut_start = mid_t
		seg.t_cut_end = mid_t
		t_cut = mid_t

	port.cutback_dist = cutback_m
	port.t_cut = t_cut
	port.effective_segment_id = seg.id
	port.effective_route_port_id = port.id
	port.effective_is_start = port.is_start
	port.effective_lane_map.clear()
	port.swallowed_segment_ids.clear()
	port.swallowed_node_ids.clear()

	var c_cut_3: Vector3 = Bezier4.eval_point(seg.p0, seg.p1, seg.p2, seg.p3, t_cut)
	var tan_3: Vector3 = Bezier4.eval_unit_tangent(seg.p0, seg.p1, seg.p2, seg.p3, t_cut)
	var tan_2: Vector2 = Geom2D.xz(tan_3)
	tan_2 = tan_2.normalized() if tan_2.length_squared() > 0.000001 else (port.out_dir if port.is_start else -port.out_dir)
	var out_cut: Vector2 = tan_2 if port.is_start else -tan_2
	var right_cut: Vector2 = Geom2D.right_normal(out_cut)
	var right_seg: Vector2 = Geom2D.right_normal(tan_2)
	var c_cut_2: Vector2 = Geom2D.xz(c_cut_3)
	var half_w: float = seg.road_type.total_width * 0.5

	port.lane_anchors.clear()
	for lane in seg.road_type.lanes:
		port.effective_lane_map[lane.index] = lane.index
		if not lane.is_drivable():
			continue
		var lane_pos_2d: Vector2 = c_cut_2 + right_seg * lane.lateral_offset
		var is_fwd: bool = (lane.direction == LaneDef.Direction.FORWARD)
		var travel_dir: Vector2 = tan_2 if is_fwd else -tan_2
		var is_incoming: bool = (travel_dir.dot(out_cut) < 0.0)
		port.lane_anchors.append({
			"lane_index": lane.index,
			"pos": lane_pos_2d,
			"dir": travel_dir,
			"is_incoming": is_incoming,
			"width": lane.width
		})

	return {
		"c_cut": c_cut_2,
		"out_cut": out_cut,
		"right_cut": right_cut,
		"l_cut": c_cut_2 - right_cut * half_w,
		"r_cut": c_cut_2 + right_cut * half_w
	}

static func _compute_acute_gore_cutback(
	entry_a: Dictionary,
	entry_b: Dictionary,
	max_dist: float
) -> float:
	var seg_a: RoadSegment = entry_a["seg"]
	var port_a: ConnectionPort = entry_a["port"]
	var chain_a: Dictionary = entry_a.get("chain", {})
	var seg_b: RoadSegment = entry_b["seg"]
	var port_b: ConnectionPort = entry_b["port"]
	var chain_b: Dictionary = entry_b.get("chain", {})

	var avg_out: Vector2 = port_a.out_dir + port_b.out_dir
	if avg_out.length_squared() < 0.000001:
		avg_out = port_a.out_dir
	else:
		avg_out = avg_out.normalized()
	var ref_right: Vector2 = Geom2D.right_normal(avg_out)

	var left_seg: RoadSegment = seg_a
	var left_port: ConnectionPort = port_a
	var left_chain: Dictionary = chain_a
	var right_seg: RoadSegment = seg_b
	var right_port: ConnectionPort = port_b
	var right_chain: Dictionary = chain_b

	var pos_a: Vector2 = Geom2D.xz(port_a.world_pos)
	var pos_b: Vector2 = Geom2D.xz(port_b.world_pos)
	var lat_diff: float = (pos_b - pos_a).dot(ref_right)
	if absf(lat_diff) < 0.05:
		var probe_s: float = minf(2.0, max_dist)
		var pa_probe: Dictionary = _sample_curb_pair_on_chain(chain_a, seg_a, port_a, probe_s)
		var pb_probe: Dictionary = _sample_curb_pair_on_chain(chain_b, seg_b, port_b, probe_s)
		var ca: Vector2 = pa_probe["c_pt"]
		var cb: Vector2 = pb_probe["c_pt"]
		lat_diff = (cb - ca).dot(ref_right)

	if lat_diff < 0.0:
		left_seg = seg_b
		left_port = port_b
		left_chain = chain_b
		right_seg = seg_a
		right_port = port_a
		right_chain = chain_a

	var limit: float = max_dist
	var s: float = 0.5
	while s <= limit:
		var c_left: Dictionary = _sample_curb_pair_on_chain(left_chain, left_seg, left_port, s)
		var c_right: Dictionary = _sample_curb_pair_on_chain(right_chain, right_seg, right_port, s)
		var r_pt_left: Vector2 = c_left["r_pt"]
		var l_pt_right: Vector2 = c_right["l_pt"]
		if (l_pt_right - r_pt_left).dot(ref_right) >= 0.25:
			return s
		s += 0.5

	return limit

static func _append_cubic_bridge_2d(
	poly: PackedVector2Array,
	p0: Vector2,
	p1: Vector2,
	p2: Vector2,
	p3: Vector2,
	steps: int
) -> void:
	for k in range(1, steps):
		var t: float = float(k) / float(steps)
		var u: float = 1.0 - t
		var pt: Vector2 = (u * u * u) * p0 + (3.0 * u * u * t) * p1 + (3.0 * u * t * t) * p2 + (t * t * t) * p3
		poly.append(pt)

static func _ports_match_seamlessly_in_world(e0: Dictionary, e1: Dictionary) -> bool:
	var s0: RoadSegment = e0["seg"]
	var s1: RoadSegment = e1["seg"]
	var p0: ConnectionPort = e0["port"]
	var p1: ConnectionPort = e1["port"]
	if s0 == null or s1 == null or s0.road_type == null or s1.road_type == null:
		return false

	var lanes0: Array = s0.road_type.lanes
	var lanes1: Array = s1.road_type.lanes
	if lanes0.size() != lanes1.size():
		return false
	if absf(s0.road_type.total_width - s1.road_type.total_width) > 0.05:
		return false

	# Express both ports in leg 0's local cross-section (along e0["right_dir"]).
	# Since leg 1 points opposite to leg 0 (d1 ~= -d0, r1 ~= -r0), leg 1's lat1 maps to -lat1.
	var prof0: Array[Dictionary] = []
	for lane_item in lanes0:
		var lane: LaneDef = lane_item
		var lat0: float = lane.lateral_offset if p0.is_start else -lane.lateral_offset
		var is_fwd0: bool = (lane.direction == LaneDef.Direction.FORWARD)
		var is_in0: bool = (not is_fwd0) if p0.is_start else is_fwd0
		prof0.append({
			"lat": lat0,
			"width": lane.width,
			"is_in": is_in0,
			"is_drivable": lane.is_drivable(),
			"kind": int(lane.kind)
		})

	var prof1: Array[Dictionary] = []
	for lane_item in lanes1:
		var lane: LaneDef = lane_item
		var lat1: float = lane.lateral_offset if p1.is_start else -lane.lateral_offset
		var is_fwd1: bool = (lane.direction == LaneDef.Direction.FORWARD)
		var is_in1: bool = (not is_fwd1) if p1.is_start else is_fwd1
		prof1.append({
			"lat": -lat1,
			"width": lane.width,
			"is_in": is_in1,
			"is_drivable": lane.is_drivable(),
			"kind": int(lane.kind)
		})

	prof0.sort_custom(Callable(JunctionSolver, "_cmp_profile_lat"))
	prof1.sort_custom(Callable(JunctionSolver, "_cmp_profile_lat"))

	for k in range(prof0.size()):
		var a: Dictionary = prof0[k]
		var b: Dictionary = prof1[k]
		if absf(float(a["lat"]) - float(b["lat"])) > 0.05:
			return false
		if absf(float(a["width"]) - float(b["width"])) > 0.05:
			return false
		if bool(a["is_drivable"]) != bool(b["is_drivable"]):
			return false
		if not bool(a["is_drivable"]):
			if int(a["kind"]) != int(b["kind"]):
				return false
		elif bool(a["is_in"]) == bool(b["is_in"]):
			return false

	return true

static func _cmp_profile_lat(a: Dictionary, b: Dictionary) -> bool:
	return float(a.get("lat", 0.0)) < float(b.get("lat", 0.0))

static func _sample_lane_curve_2d(
	p0: Vector2,
	p1: Vector2,
	p2: Vector2,
	p3: Vector2,
	steps: int = 12,
	end_tail_m: float = 0.0
) -> PackedVector2Array:
	var pts := PackedVector2Array()
	var d0: Vector2 = p1 - p0
	if d0.length_squared() < 0.000001:
		d0 = p3 - p0
	var d3: Vector2 = p3 - p2
	if d3.length_squared() < 0.000001:
		d3 = p3 - p0

	if end_tail_m > 0.0 and d0.length_squared() > 0.000001:
		pts.append(p0 - d0.normalized() * end_tail_m)

	pts.append(p0)
	for k in range(1, steps):
		var t: float = float(k) / float(steps)
		var u: float = 1.0 - t
		var pt: Vector2 = (u * u * u) * p0 + (3.0 * u * u * t) * p1 + (3.0 * u * t * t) * p2 + (t * t * t) * p3
		if pt.distance_squared_to(pts[pts.size() - 1]) > 0.0016:
			pts.append(pt)
	if p3.distance_squared_to(pts[pts.size() - 1]) > 0.0001:
		pts.append(p3)

	if end_tail_m > 0.0 and d3.length_squared() > 0.000001:
		pts.append(p3 + d3.normalized() * end_tail_m)

	return pts

static func _build_between_curves_poly(pts_a: PackedVector2Array, pts_b: PackedVector2Array) -> PackedVector2Array:
	var poly := PackedVector2Array()
	var na: int = pts_a.size()
	var nb: int = pts_b.size()
	poly.resize(na + nb)
	for i in range(na):
		poly[i] = pts_a[i]
	for i in range(nb):
		poly[na + i] = pts_b[nb - 1 - i]
	return poly

static func _is_strip_non_crossing_fast(pts_a: PackedVector2Array, pts_b: PackedVector2Array) -> bool:
	var n: int = pts_a.size()
	if n < 2 or pts_b.size() != n:
		return false
	var ref_sign: float = 0.0
	for k in range(n - 1):
		var a0: Vector2 = pts_a[k]
		var a1: Vector2 = pts_a[k + 1]
		var b0: Vector2 = pts_b[k]
		var b1: Vector2 = pts_b[k + 1]
		var seg_a: Vector2 = a1 - a0
		var c0: float = seg_a.cross(b0 - a0)
		var c1: float = seg_a.cross(b1 - a0)
		if c0 * c1 < -0.01:
			return false
		var dominant: float = c0 if absf(c0) >= absf(c1) else c1
		if absf(dominant) > 0.05:
			if ref_sign == 0.0:
				ref_sign = 1.0 if dominant > 0.0 else -1.0
			elif dominant * ref_sign < -0.05:
				return false
	return true

static func _poly_aabb(poly: PackedVector2Array) -> Rect2:
	if poly.is_empty():
		return Rect2()
	var p0: Vector2 = poly[0]
	var min_x: float = p0.x
	var max_x: float = p0.x
	var min_y: float = p0.y
	var max_y: float = p0.y
	for i in range(1, poly.size()):
		var p: Vector2 = poly[i]
		if p.x < min_x:
			min_x = p.x
		elif p.x > max_x:
			max_x = p.x
		if p.y < min_y:
			min_y = p.y
		elif p.y > max_y:
			max_y = p.y
	return Rect2(min_x, min_y, max_x - min_x, max_y - min_y)

static func _merge_two_if_overlapping(a: PackedVector2Array, b: PackedVector2Array) -> PackedVector2Array:
	var merged: Array[PackedVector2Array] = Geometry2D.merge_polygons(a, b)
	var outers: Array[PackedVector2Array] = []
	for mp in merged:
		if mp.size() >= 3 and not Geometry2D.is_polygon_clockwise(mp):
			outers.append(mp)
	if outers.size() == 1:
		return outers[0]
	return PackedVector2Array()

static func _build_lane_envelope_polygons(
	connections: Array[Dictionary],
	leg_entries: Array[Dictionary],
	mouth_data: Array[Dictionary],
	is_preview: bool = false
) -> Array[PackedVector2Array]:
	var stream_polys: Dictionary = {} # stream_id -> Array[PackedVector2Array]
	var stream_curves: Dictionary = {} # stream_id -> Dictionary[Vector2i, Dictionary]
	var curve_steps: int = 6 if is_preview else 12
	var inner_steps: int = 5 if is_preview else 10

	for conn in connections:
		# Opt-in U-turns stay inside the junction and never bloat the asphalt polygon
		if bool(conn.get("is_u_turn", false)):
			continue
		var p0: Vector2 = conn["p0"]
		var p1: Vector2 = conn["p1"]
		var p2: Vector2 = conn["p2"]
		var p3: Vector2 = conn["p3"]
		var lw: float = float(conn.get("width", 3.5))

		# Straight 0.35m tangent tails + JOIN_ROUND guarantee orthogonal, miter-spike-free mouths
		var ribbon_pts: PackedVector2Array = _sample_lane_curve_2d(p0, p1, p2, p3, curve_steps, 0.35)
		if ribbon_pts.size() < 2:
			continue

		var sid: int = int(conn.get("stream_id", 0))
		if not stream_polys.has(sid):
			stream_polys[sid] = []
			stream_curves[sid] = {}
		var sp_arr: Array = stream_polys[sid]
		var sc_map: Dictionary = stream_curves[sid]

		var offset_res: Array[PackedVector2Array] = Geometry2D.offset_polyline(
			ribbon_pts, lw * 0.5 + 0.015, Geometry2D.JOIN_ROUND, Geometry2D.END_BUTT
		)
		for rp in offset_res:
			if rp.size() >= 3:
				if Geometry2D.is_polygon_clockwise(rp):
					rp.reverse()
				sp_arr.append(rp)

		var inner_pts: PackedVector2Array = _sample_lane_curve_2d(p0, p1, p2, p3, inner_steps, 0.0)
		var key := Vector2i(int(conn.get("src_idx", 0)), int(conn.get("dst_idx", 0)))
		sc_map[key] = {"pts": inner_pts, "lw": lw}

	# Add pinhole-guard strips only when adjacent ribbons actually drift apart past midpoint overlap
	for sid_key in stream_curves.keys():
		var sc_map: Dictionary = stream_curves[sid_key]
		var sp_arr: Array = stream_polys[sid_key]
		for key_item in sc_map.keys():
			var k: Vector2i = key_item
			var rec_a: Dictionary = sc_map[k]
			var pts_a: PackedVector2Array = rec_a["pts"]
			var lw_a: float = float(rec_a["lw"])
			var mid_a: Vector2 = pts_a[pts_a.size() >> 1]
			var gap_thresh_sq: float = (lw_a * 0.96) * (lw_a * 0.96)

			for next_k in [Vector2i(k.x + 1, k.y), Vector2i(k.x, k.y + 1)]:
				if not sc_map.has(next_k):
					continue
				var rec_b: Dictionary = sc_map[next_k]
				var pts_b: PackedVector2Array = rec_b["pts"]
				var mid_b: Vector2 = pts_b[pts_b.size() >> 1]
				if mid_a.distance_squared_to(mid_b) <= gap_thresh_sq:
					continue
				if not _is_strip_non_crossing_fast(pts_a, pts_b):
					continue
				var strip: PackedVector2Array = _build_between_curves_poly(pts_a, pts_b)
				if strip.size() >= 3:
					if Geometry2D.is_polygon_clockwise(strip):
						strip.reverse()
					sp_arr.append(strip)

	# Hierarchical merge: collapse each stream into 1 polygon first, then union the streams
	var merged_streams: Array[PackedVector2Array] = []
	for sp_arr_item in stream_polys.values():
		var sp_arr: Array = sp_arr_item
		var typed_arr: Array[PackedVector2Array] = []
		for p_item in sp_arr:
			typed_arr.append(p_item)
		var collapsed: Array[PackedVector2Array] = _union_polygons_tree(typed_arr)
		for cp in collapsed:
			merged_streams.append(cp)

	var unioned: Array[PackedVector2Array] = _union_polygons_2d(merged_streams)
	return _clip_polygons_to_mouths(unioned, leg_entries, mouth_data)

static func _union_polygons_tree(polys: Array[PackedVector2Array]) -> Array[PackedVector2Array]:
	var work: Array[PackedVector2Array] = []
	for p in polys:
		if p.size() >= 3:
			work.append(p)
	if work.size() <= 1:
		return work

	# Pass 1: Fast binary-tree pairwise reduction (optimal for overlapping stream ribbons)
	var did_merge: bool = true
	while work.size() > 1 and did_merge:
		did_merge = false
		var next_level: Array[PackedVector2Array] = []
		var i: int = 0
		var count: int = work.size()
		while i < count:
			if i + 1 < count:
				var a: PackedVector2Array = work[i]
				var b: PackedVector2Array = work[i + 1]
				var box_a: Rect2 = _poly_aabb(a)
				var box_b: Rect2 = _poly_aabb(b)
				if box_a.intersects(box_b, true):
					var m: PackedVector2Array = _merge_two_if_overlapping(a, b)
					if not m.is_empty():
						next_level.append(m)
						did_merge = true
						i += 2
						continue
				next_level.append(a)
				next_level.append(b)
				i += 2
			else:
				next_level.append(work[i])
				i += 1
		work = next_level

	# Pass 2: AABB-filtered cleanup for any non-adjacent overlapping components
	if work.size() > 1:
		var active: Array[PackedVector2Array] = []
		var boxes: Array[Rect2] = []
		for p in work:
			var cur: PackedVector2Array = p
			var cur_box: Rect2 = _poly_aabb(cur)
			var next_active: Array[PackedVector2Array] = []
			var next_boxes: Array[Rect2] = []
			for idx in range(active.size()):
				var ex_box: Rect2 = boxes[idx]
				if cur_box.intersects(ex_box, true):
					var m: PackedVector2Array = _merge_two_if_overlapping(cur, active[idx])
					if not m.is_empty():
						cur = m
						cur_box = cur_box.merge(ex_box)
						continue
				next_active.append(active[idx])
				next_boxes.append(ex_box)
			next_active.append(cur)
			next_boxes.append(cur_box)
			active = next_active
			boxes = next_boxes
		work = active

	return work

static func _union_polygons_2d(polys: Array[PackedVector2Array]) -> Array[PackedVector2Array]:
	var merged: Array[PackedVector2Array] = _union_polygons_tree(polys)
	var scored: Array[Dictionary] = []
	for p in merged:
		var cleaned: PackedVector2Array = Geom2D.clean_polygon(p, 0.04)
		if cleaned.size() >= 3:
			scored.append({"poly": cleaned, "area": absf(Geom2D.signed_area(cleaned))})
	scored.sort_custom(Callable(JunctionSolver, "_cmp_poly_area_desc"))

	var out: Array[PackedVector2Array] = []
	for item in scored:
		out.append(item["poly"])
	return out

static func _is_turn_allowed_default(travel_in: Vector2, travel_out: Vector2, n_legs: int) -> bool:
	if n_legs <= 2:
		return travel_in.dot(travel_out) > -0.98
	var min_dot: float = cos(deg_to_rad(MAX_COMPATIBLE_TURN_DEG))
	return travel_in.dot(travel_out) >= min_dot

static func _build_all_lane_connections(
	leg_entries: Array[Dictionary],
	mouth_data: Array[Dictionary],
	allow_u_turns: bool = false
) -> Array[Dictionary]:
	var connections: Array[Dictionary] = []
	var n_legs: int = leg_entries.size()
	var stream_counter: int = 0

	# 1. Cross-port lane connections (j != i) form the fixed junction asphalt envelope.
	for i in range(n_legs):
		var port_a: ConnectionPort = leg_entries[i]["port"]
		var mouth_a: Dictionary = mouth_data[i]
		var in_lanes: Array[Dictionary] = LaneConnectorAlgo.get_sorted_port_lanes(port_a, mouth_a, true)
		if in_lanes.is_empty():
			continue

		for j in range(n_legs):
			if j == i:
				continue
			var port_b: ConnectionPort = leg_entries[j]["port"]
			var mouth_b: Dictionary = mouth_data[j]
			var out_lanes: Array[Dictionary] = LaneConnectorAlgo.get_sorted_port_lanes(port_b, mouth_b, false)
			if out_lanes.is_empty():
				continue

			stream_counter += 1
			var d0: Vector2 = -mouth_a["out_cut"]
			var d3: Vector2 = mouth_b["out_cut"]
			var stream_beziers: Array[Dictionary] = _build_stream_beziers_2d(in_lanes, out_lanes, d0, d3)

			var b_idx: int = 0
			for s_idx in range(in_lanes.size()):
				var src_l: Dictionary = in_lanes[s_idx]
				for d_idx in range(out_lanes.size()):
					var dst_l: Dictionary = out_lanes[d_idx]
					var bez: Dictionary = stream_beziers[b_idx]
					b_idx += 1
					var lw: float = maxf(float(src_l["width"]), float(dst_l["width"]))
					connections.append({
						"stream_id": stream_counter,
						"src_idx": s_idx,
						"dst_idx": d_idx,
						"from_port_id": port_a.id,
						"from_lane": int(src_l["lane_index"]),
						"to_port_id": port_b.id,
						"to_lane": int(dst_l["lane_index"]),
						"width": lw,
						"p0": bez["p0"],
						"p1": bez["p1"],
						"p2": bez["p2"],
						"p3": bez["p3"],
						"is_default_active": false,
						"is_active": false,
						"is_sharp_blocked": false,
						"is_u_turn": false,
						"is_default_u_turn": false
					})

	# 2. Untangle interior crossings among cross-port curves before appending U-turns
	_untangle_shared_endpoint_curves(connections)

	# 3. Opt-in same-port U-turns on two-way legs (never on 1-leg dead ends)
	if allow_u_turns and n_legs >= 2:
		for i in range(n_legs):
			var port_a: ConnectionPort = leg_entries[i]["port"]
			var mouth_a: Dictionary = mouth_data[i]
			var in_lanes: Array[Dictionary] = LaneConnectorAlgo.get_sorted_port_lanes(port_a, mouth_a, true)
			var out_lanes: Array[Dictionary] = LaneConnectorAlgo.get_sorted_port_lanes(port_a, mouth_a, false)
			if in_lanes.is_empty() or out_lanes.is_empty():
				continue

			# Handedness-agnostic innermost pair: minimum distance across the centerline
			var best_s: int = 0
			var best_d: int = 0
			var best_dist_sq: float = INF
			var best_idx_sum: int = 999999
			for s_idx in range(in_lanes.size()):
				var p_in: Vector2 = in_lanes[s_idx]["pos"]
				for d_idx in range(out_lanes.size()):
					var p_out: Vector2 = out_lanes[d_idx]["pos"]
					var d_sq: float = p_in.distance_squared_to(p_out)
					var idx_sum: int = int(in_lanes[s_idx]["lane_index"]) + int(out_lanes[d_idx]["lane_index"])
					if d_sq < best_dist_sq - 0.0001 or (absf(d_sq - best_dist_sq) <= 0.0001 and idx_sum < best_idx_sum):
						best_dist_sq = d_sq
						best_s = s_idx
						best_d = d_idx
						best_idx_sum = idx_sum

			stream_counter += 1
			var d0_u: Vector2 = -mouth_a["out_cut"]
			var d3_u: Vector2 = mouth_a["out_cut"]
			for s_idx in range(in_lanes.size()):
				var src_l: Dictionary = in_lanes[s_idx]
				for d_idx in range(out_lanes.size()):
					var dst_l: Dictionary = out_lanes[d_idx]
					var bez_u: Dictionary = _build_u_turn_bezier_2d(src_l["pos"], dst_l["pos"], d0_u, d3_u)
					var lw_u: float = maxf(float(src_l["width"]), float(dst_l["width"]))
					connections.append({
						"stream_id": stream_counter,
						"src_idx": s_idx,
						"dst_idx": d_idx,
						"from_port_id": port_a.id,
						"from_lane": int(src_l["lane_index"]),
						"to_port_id": port_a.id,
						"to_lane": int(dst_l["lane_index"]),
						"width": lw_u,
						"p0": bez_u["p0"],
						"p1": bez_u["p1"],
						"p2": bez_u["p2"],
						"p3": bez_u["p3"],
						"is_default_active": false,
						"is_active": false,
						"is_sharp_blocked": false,
						"is_u_turn": true,
						"is_default_u_turn": (s_idx == best_s and d_idx == best_d)
					})

	return connections

static func _enforce_lane_turn_clearance(
	leg_entries: Array[Dictionary],
	mouth_data: Array[Dictionary],
	cutbacks: PackedFloat32Array,
	max_cutbacks: PackedFloat32Array
) -> bool:
	var changed: bool = false
	var n_legs: int = leg_entries.size()

	for i in range(n_legs):
		var port_a: ConnectionPort = leg_entries[i]["port"]
		var mouth_a: Dictionary = mouth_data[i]
		var in_lanes: Array[Dictionary] = LaneConnectorAlgo.get_sorted_port_lanes(port_a, mouth_a, true)
		if in_lanes.is_empty():
			continue
		var d0: Vector2 = -mouth_a["out_cut"]
		var raw_in_a: Vector2 = -leg_entries[i]["out_dir"]

		for j in range(n_legs):
			if j == i:
				continue
			var port_b: ConnectionPort = leg_entries[j]["port"]
			var mouth_b: Dictionary = mouth_data[j]
			var out_lanes: Array[Dictionary] = LaneConnectorAlgo.get_sorted_port_lanes(port_b, mouth_b, false)
			if out_lanes.is_empty():
				continue

			var d3: Vector2 = mouth_b["out_cut"]
			var raw_out_b: Vector2 = leg_entries[j]["out_dir"]
			var cos_th: float = clampf(d0.dot(d3), -1.0, 1.0)
			var theta: float = acos(cos_th)
			var deflect_deg: float = rad_to_deg(theta)
			var raw_deflect_deg: float = rad_to_deg(acos(clampf(raw_in_a.dot(raw_out_b), -1.0, 1.0)))

			# Enforce ray-apex clearance on all turns up to MAX_COMPATIBLE_TURN_DEG (150 deg)
			if deflect_deg < 22.0 or deflect_deg > MAX_COMPATIBLE_TURN_DEG or raw_deflect_deg > MAX_COMPATIBLE_TURN_DEG:
				continue

			# Minimum tangent arm for a smooth R_min = 5.0m turn, plus arm-balance floor across all angles
			var min_arc_arm: float = clampf(5.0 * tan(theta * 0.5), 2.2, 7.5)
			var balance_ratio: float = lerpf(0.24, 0.46, clampf((deflect_deg - 22.0) / 100.0, 0.0, 1.0))
			var turn_cap: float = lerpf(20.0, MAX_CUTBACK_METERS, clampf((deflect_deg - 22.0) / 28.0, 0.0, 1.0))
			var cap_i: float = minf(max_cutbacks[i], turn_cap)
			var cap_j: float = minf(max_cutbacks[j], turn_cap)

			var req_step_i: float = 0.0
			var req_step_j: float = 0.0
			for src_l in in_lanes:
				var p0: Vector2 = src_l["pos"]
				for dst_l in out_lanes:
					var p3: Vector2 = dst_l["pos"]
					var ix: Dictionary = Geom2D.line_line_intersect(p0, d0, p3, -d3)
					if not bool(ix.get("hit", false)):
						continue
					var u: float = float(ix.get("u", -999.0))
					var v: float = float(ix.get("v", -999.0))
					if u < -24.0 or v < -24.0 or u > MAX_CUTBACK_METERS * 2.0 or v > MAX_CUTBACK_METERS * 2.0:
						continue
					var need_u: float = maxf(min_arc_arm, minf(maxf(v, 0.0) * balance_ratio, 8.5))
					var need_v: float = maxf(min_arc_arm, minf(maxf(u, 0.0) * balance_ratio, 8.5))
					if u < need_u - 0.05:
						req_step_i = maxf(req_step_i, need_u - u)
					if v < need_v - 0.05:
						req_step_j = maxf(req_step_j, need_v - v)

			if req_step_i > 0.05 and cutbacks[i] + 0.02 < cap_i:
				cutbacks[i] = minf(cutbacks[i] + minf(req_step_i, 4.0), cap_i)
				changed = true
			if req_step_j > 0.05 and cutbacks[j] + 0.02 < cap_j:
				cutbacks[j] = minf(cutbacks[j] + minf(req_step_j, 4.0), cap_j)
				changed = true

	return changed

static func _build_stream_beziers_2d(
	in_lanes: Array[Dictionary],
	out_lanes: Array[Dictionary],
	d0: Vector2,
	d3: Vector2
) -> Array[Dictionary]:
	var pairs: Array[Dictionary] = []
	var min_dist: float = INF
	var cos_th: float = clampf(d0.dot(d3), -1.0, 1.0)
	var theta: float = acos(cos_th)
	var deflect_deg: float = rad_to_deg(theta)

	var all_apex_valid: bool = (deflect_deg > 16.0 and deflect_deg <= MAX_COMPATIBLE_TURN_DEG)
	var fwd_axis_raw: Vector2 = d0 + d3
	var fwd_axis: Vector2 = fwd_axis_raw.normalized() if fwd_axis_raw.length_squared() > 0.0001 else d0
	var min_fwd: float = INF

	for src_l in in_lanes:
		var p0: Vector2 = src_l["pos"]
		for dst_l in out_lanes:
			var p3: Vector2 = dst_l["pos"]
			var chord: Vector2 = p3 - p0
			var dist: float = chord.length()
			if dist < min_dist:
				min_dist = dist
			var fwd_d: float = chord.dot(fwd_axis)
			if fwd_d < min_fwd:
				min_fwd = fwd_d

			var u: float = -1.0
			var v: float = -1.0
			var hit: bool = false
			if all_apex_valid:
				var ix: Dictionary = Geom2D.line_line_intersect(p0, d0, p3, -d3)
				hit = bool(ix.get("hit", false))
				if hit:
					u = float(ix.get("u", -1.0))
					v = float(ix.get("v", -1.0))
				if (not hit) or u <= 0.15 or v <= 0.15:
					all_apex_valid = false

			pairs.append({
				"p0": p0,
				"p3": p3,
				"chord": chord,
				"dist": dist,
				"u": u,
				"v": v
			})

	var results: Array[Dictionary] = []

	# Mode 1: Nearly straight / parallel lane shift (<= 16 deg) -> stream-uniform handles
	if deflect_deg <= 16.0:
		var h_straight: float = clampf(maxf(min_fwd, min_dist) * 0.40, 0.3, 14.0)
		for pr in pairs:
			var p0: Vector2 = pr["p0"]
			var p3: Vector2 = pr["p3"]
			if float(pr["dist"]) < 0.05:
				results.append({"p0": p0, "p1": p0, "p2": p3, "p3": p3})
			else:
				results.append({
					"p0": p0,
					"p1": p0 + d0 * h_straight,
					"p2": p3 - d3 * h_straight,
					"p3": p3
				})
		return results

	# Mode 2: Hairpin / sharp acute turn (> 150 deg) -> homothetic lateral-gap scaling
	if deflect_deg > MAX_COMPATIBLE_TURN_DEG:
		var lat_axis: Vector2 = Geom2D.right_normal(d0)
		for pr in pairs:
			var p0: Vector2 = pr["p0"]
			var p3: Vector2 = pr["p3"]
			var chord: Vector2 = pr["chord"]
			if float(pr["dist"]) < 0.05:
				results.append({"p0": p0, "p1": p0, "p2": p3, "p3": p3})
			else:
				var lat_gap: float = absf(chord.dot(lat_axis))
				var loop_r: float = maxf(lat_gap * 0.55, 1.2)
				var h0_u: float = clampf(loop_r + maxf(0.0, chord.dot(d0)) * 0.55, 1.2, 24.0)
				var h1_u: float = clampf(loop_r + maxf(0.0, chord.dot(d3)) * 0.55, 1.2, 24.0)
				results.append({
					"p0": p0,
					"p1": p0 + d0 * h0_u,
					"p2": p3 - d3 * h1_u,
					"p3": p3
				})
		return results

	# Mode 3: Valid positive tangent-apex intersection -> short-arm circular-arc Bezier
	# Keeps curvature at the shorter arm equal to a smooth circular arc (eliminates u/v^2 exit whip)
	# while preserving exact multi-lane concentricity because (u - v) is invariant across parallel lanes.
	if all_apex_valid:
		var q_tan: float = tan(theta * 0.25)
		var k_arc: float = clampf((2.0 / 3.0) * (1.0 - q_tan * q_tan), 0.28, 0.66)
		for pr in pairs:
			var p0: Vector2 = pr["p0"]
			var p3: Vector2 = pr["p3"]
			var dist: float = float(pr["dist"])
			if dist < 0.05:
				results.append({"p0": p0, "p1": p0, "p2": p3, "p3": p3})
				continue
			var u: float = float(pr["u"])
			var v: float = float(pr["v"])
			var s_arm: float = minf(u, v)
			var h0: float = minf(u - (1.0 - k_arc) * s_arm, u * 0.85)
			var h1: float = minf(v - (1.0 - k_arc) * s_arm, v * 0.85)
			var min_h: float = minf(dist * 0.18, 0.8)
			h0 = clampf(h0, min_h, u * 0.92)
			h1 = clampf(h1, min_h, v * 0.92)
			results.append({
				"p0": p0,
				"p1": p0 + d0 * h0,
				"p2": p3 - d3 * h1,
				"p3": p3
			})
		return results

	# Mode 4: Fallback when setback ceiling or neighboring junction forces negative/missing apex
	# Uses positive floor-bounded proportional chord handles so curves never invert.
	for pr in pairs:
		var p0: Vector2 = pr["p0"]
		var p3: Vector2 = pr["p3"]
		var chord: Vector2 = pr["chord"]
		var dist: float = float(pr["dist"])
		if dist < 0.05:
			results.append({"p0": p0, "p1": p0, "p2": p3, "p3": p3})
			continue
		var proj0: float = maxf(0.0, chord.dot(d0))
		var proj3: float = maxf(0.0, chord.dot(d3))
		var h0_f: float = clampf(maxf(dist * 0.32, proj0 * 0.42), minf(dist * 0.22, 1.0), 16.0)
		var h1_f: float = clampf(maxf(dist * 0.32, proj3 * 0.42), minf(dist * 0.22, 1.0), 16.0)
		results.append({
			"p0": p0,
			"p1": p0 + d0 * h0_f,
			"p2": p3 - d3 * h1_f,
			"p3": p3
		})
	return results

static func _build_u_turn_bezier_2d(p0: Vector2, p3: Vector2, d0: Vector2, d3: Vector2) -> Dictionary:
	var lat_gap: float = p0.distance_to(p3)
	if lat_gap < 0.05:
		return {"p0": p0, "p1": p0, "p2": p3, "p3": p3}
	# Semicircular 180-deg Bezier: h = (4/3)*R = (2/3)*lat_gap gives smooth constant-radius loop
	var h_u: float = clampf((2.0 / 3.0) * lat_gap, 1.4, 24.0)
	return {
		"p0": p0,
		"p1": p0 + d0 * h_u,
		"p2": p3 - d3 * h_u,
		"p3": p3
	}

# --- Continuation Chain Walking & Multi-Pass Region Solver (Milestone A) ---

static func _map_lanes_across_continuation(
	exit_port: ConnectionPort,
	seg_a: RoadSegment,
	entry_port: ConnectionPort,
	seg_b: RoadSegment
) -> Dictionary:
	var result: Dictionary = {}
	if seg_a == null or seg_b == null or seg_a.road_type == null or seg_b.road_type == null:
		return result

	var t_a: float = 0.0 if exit_port.is_start else 1.0
	var p_a: Vector2 = Geom2D.xz(seg_a.p0 if exit_port.is_start else seg_a.p3)
	var tan_a_raw: Vector2 = Geom2D.xz(Bezier4.eval_unit_tangent(seg_a.p0, seg_a.p1, seg_a.p2, seg_a.p3, t_a))
	var tan_a: Vector2 = tan_a_raw.normalized() if tan_a_raw.length_squared() > 0.000001 else Vector2.RIGHT
	var right_a: Vector2 = Geom2D.right_normal(tan_a)

	var t_b: float = 0.0 if entry_port.is_start else 1.0
	var p_b: Vector2 = Geom2D.xz(seg_b.p0 if entry_port.is_start else seg_b.p3)
	var tan_b_raw: Vector2 = Geom2D.xz(Bezier4.eval_unit_tangent(seg_b.p0, seg_b.p1, seg_b.p2, seg_b.p3, t_b))
	var tan_b: Vector2 = tan_b_raw.normalized() if tan_b_raw.length_squared() > 0.000001 else Vector2.RIGHT
	var right_b: Vector2 = Geom2D.right_normal(tan_b)

	var b_info: Array[Dictionary] = []
	for lb_item in seg_b.road_type.lanes:
		var lb: LaneDef = lb_item
		var pos_b: Vector2 = p_b + right_b * lb.lateral_offset
		var is_fwd_b: bool = (lb.direction == LaneDef.Direction.FORWARD)
		var travel_b: Vector2 = tan_b if is_fwd_b else -tan_b
		b_info.append({
			"idx": lb.index,
			"pos": pos_b,
			"travel": travel_b,
			"is_drivable": lb.is_drivable(),
			"kind": int(lb.kind)
		})

	var used_b: Dictionary = {}
	for la_item in seg_a.road_type.lanes:
		var la: LaneDef = la_item
		var pos_a: Vector2 = p_a + right_a * la.lateral_offset
		var is_fwd_a: bool = (la.direction == LaneDef.Direction.FORWARD)
		var travel_a: Vector2 = tan_a if is_fwd_a else -tan_a
		var la_drivable: bool = la.is_drivable()
		var la_kind: int = int(la.kind)

		var best_idx: int = -1
		var best_score: float = INF
		for bi in b_info:
			var b_idx: int = int(bi["idx"])
			if used_b.has(b_idx):
				continue
			if bool(bi["is_drivable"]) != la_drivable:
				continue
			if not la_drivable:
				if int(bi["kind"]) != la_kind:
					continue
			else:
				var b_travel: Vector2 = bi["travel"]
				if travel_a.dot(b_travel) < 0.5:
					continue
			var dist_ab: float = pos_a.distance_to(bi["pos"])
			if dist_ab < best_score:
				best_score = dist_ab
				best_idx = b_idx
		if best_idx >= 0:
			used_b[best_idx] = true
			result[la.index] = best_idx
		else:
			result[la.index] = la.index

	return result

static func _walk_continuation_chain(start_port: ConnectionPort, graph: RoadGraph) -> Dictionary:
	var links: Array[Dictionary] = []
	var total_len: float = 0.0
	var far_port: ConnectionPort = null
	var far_node: JunctionNode = null

	if start_port == null or graph == null:
		return {
			"links": links,
			"total_length": 0.0,
			"far_port": null,
			"far_node": null
		}

	var cur_port: ConnectionPort = start_port
	var cur_seg: RoadSegment = graph.segments.get(cur_port.segment_id)
	if cur_seg == null or cur_seg.road_type == null:
		return {
			"links": links,
			"total_length": 0.0,
			"far_port": null,
			"far_node": null
		}

	var cur_lane_map: Dictionary = {}
	for lane_item in cur_seg.road_type.lanes:
		var lane: LaneDef = lane_item
		cur_lane_map[lane.index] = lane.index

	var visited_segs: Dictionary = {}
	var visited_nodes: Dictionary = {}
	if not start_port.node_id.is_empty():
		visited_nodes[start_port.node_id] = true

	for _step in range(64):
		if cur_seg == null or cur_seg.road_type == null or visited_segs.has(cur_seg.id):
			break
		visited_segs[cur_seg.id] = true

		var exit_pid: String = cur_seg.end_port_id if cur_port.is_start else cur_seg.start_port_id
		var exit_port: ConnectionPort = graph.ports.get(exit_pid)
		var exit_node: JunctionNode = graph.nodes.get(exit_port.node_id) if exit_port != null else null
		var seg_len: float = cur_seg.get_length()

		links.append({
			"seg": cur_seg,
			"entry_port": cur_port,
			"exit_port": exit_port,
			"is_start": cur_port.is_start,
			"start_dist": total_len,
			"length": seg_len,
			"end_dist": total_len + seg_len,
			"lane_map": cur_lane_map.duplicate(),
			"exit_node": exit_node
		})
		total_len += seg_len
		far_port = exit_port
		far_node = exit_node

		if exit_node == null or exit_node.kind != JunctionNode.NodeKind.CONTINUATION:
			break
		if visited_nodes.has(exit_node.id):
			break
		visited_nodes[exit_node.id] = true

		# Find the other port on this degree-2 CONTINUATION node
		var next_port: ConnectionPort = null
		for npid in exit_node.port_ids:
			if npid != exit_pid:
				next_port = graph.ports.get(npid)
				break
		if next_port == null:
			break
		var next_seg: RoadSegment = graph.segments.get(next_port.segment_id)
		if next_seg == null or next_seg.road_type == null or visited_segs.has(next_seg.id):
			break

		var step_map: Dictionary = _map_lanes_across_continuation(exit_port, cur_seg, next_port, next_seg)
		var composed_map: Dictionary = {}
		for orig_idx_item in cur_lane_map.keys():
			var orig_idx: int = int(orig_idx_item)
			var mid_idx: int = int(cur_lane_map[orig_idx])
			composed_map[orig_idx] = int(step_map.get(mid_idx, mid_idx))

		cur_port = next_port
		cur_seg = next_seg
		cur_lane_map = composed_map

	return {
		"links": links,
		"total_length": total_len,
		"far_port": far_port,
		"far_node": far_node
	}

static func _find_chain_link_index(chain: Dictionary, dist_m: float) -> int:
	var links: Array = chain.get("links", [])
	if links.is_empty():
		return -1
	var d: float = maxf(0.0, dist_m)
	for i in range(links.size()):
		var link: Dictionary = links[i]
		if d <= float(link["end_dist"]) + 0.0001 or i == links.size() - 1:
			return i
	return links.size() - 1

static func _snap_cutback_past_close_continuations(cutback_m: float, chain: Dictionary, max_cutback: float) -> float:
	var links: Array = chain.get("links", [])
	if links.size() <= 1:
		return clampf(cutback_m, 0.0, max_cutback)

	var c: float = clampf(cutback_m, 0.0, max_cutback)
	for i in range(links.size() - 1):
		var link: Dictionary = links[i]
		var boundary_d: float = float(link["end_dist"])
		if c >= boundary_d - SPILLOVER_MARGIN_M and c < boundary_d + SPILLOVER_CLEAR_PAST_NODE_M:
			var next_link: Dictionary = links[i + 1]
			var next_end: float = float(next_link["end_dist"])
			var target_d: float = minf(boundary_d + SPILLOVER_CLEAR_PAST_NODE_M, next_end - 0.1)
			if target_d > boundary_d and target_d <= max_cutback + 0.001:
				c = minf(target_d, max_cutback)
			else:
				break
	return clampf(c, 0.0, max_cutback)

static func _sample_curb_pair_on_chain(
	chain: Dictionary,
	fallback_seg: RoadSegment,
	fallback_port: ConnectionPort,
	dist_m: float
) -> Dictionary:
	var links: Array = chain.get("links", [])
	if links.is_empty():
		return _sample_curb_pair(fallback_seg, fallback_port, dist_m)

	var idx: int = _find_chain_link_index(chain, dist_m)
	var link: Dictionary = links[idx]
	var seg: RoadSegment = link["seg"]
	var is_start_l: bool = bool(link["is_start"])
	var seg_len: float = float(link["length"])
	var local_d: float = clampf(dist_m - float(link["start_dist"]), 0.0, seg_len)
	var t_s: float = seg.lut.distance_to_t(local_d) if is_start_l else seg.lut.distance_to_t(maxf(0.0, seg_len - local_d))

	var c_pt: Vector2 = Geom2D.xz(Bezier4.eval_point(seg.p0, seg.p1, seg.p2, seg.p3, t_s))
	var tan_2: Vector2 = Geom2D.xz(Bezier4.eval_unit_tangent(seg.p0, seg.p1, seg.p2, seg.p3, t_s))
	tan_2 = tan_2.normalized() if tan_2.length_squared() > 0.000001 else Vector2.RIGHT
	var out_dir: Vector2 = tan_2 if is_start_l else -tan_2
	var right_dir: Vector2 = Geom2D.right_normal(out_dir)
	var half_w: float = seg.road_type.total_width * 0.5
	return {
		"c_pt": c_pt,
		"l_pt": c_pt - right_dir * half_w,
		"r_pt": c_pt + right_dir * half_w
	}

static func _sample_chain_mouth(
	port: ConnectionPort,
	orig_seg: RoadSegment,
	chain: Dictionary,
	cutback_m: float
) -> Dictionary:
	var links: Array = chain.get("links", [])
	var seg: RoadSegment = orig_seg
	var is_start_l: bool = port.is_start
	var local_d: float = maxf(0.0, cutback_m)
	var lane_map: Dictionary = {}

	if not links.is_empty():
		var idx: int = _find_chain_link_index(chain, cutback_m)
		var link: Dictionary = links[idx]
		seg = link["seg"]
		is_start_l = bool(link["is_start"])
		local_d = clampf(cutback_m - float(link["start_dist"]), 0.0, float(link["length"]))
		lane_map = link["lane_map"]

	var seg_len: float = seg.get_length()
	var t_cut: float = seg.lut.distance_to_t(local_d) if is_start_l else seg.lut.distance_to_t(maxf(0.0, seg_len - local_d))

	var c_cut_3: Vector3 = Bezier4.eval_point(seg.p0, seg.p1, seg.p2, seg.p3, t_cut)
	var tan_3: Vector3 = Bezier4.eval_unit_tangent(seg.p0, seg.p1, seg.p2, seg.p3, t_cut)
	var tan_2: Vector2 = Geom2D.xz(tan_3)
	tan_2 = tan_2.normalized() if tan_2.length_squared() > 0.000001 else (port.out_dir if is_start_l else -port.out_dir)
	var out_cut: Vector2 = tan_2 if is_start_l else -tan_2
	var right_cut: Vector2 = Geom2D.right_normal(out_cut)
	var right_seg: Vector2 = Geom2D.right_normal(tan_2)
	var c_cut_2: Vector2 = Geom2D.xz(c_cut_3)
	var half_w: float = seg.road_type.total_width * 0.5

	port.lane_anchors.clear()
	var far_lanes: Array = seg.road_type.lanes
	for orig_lane_item in orig_seg.road_type.lanes:
		var orig_lane: LaneDef = orig_lane_item
		if not orig_lane.is_drivable():
			continue
		var far_idx: int = int(lane_map.get(orig_lane.index, orig_lane.index))
		if far_idx < 0 or far_idx >= far_lanes.size():
			continue
		var far_lane: LaneDef = far_lanes[far_idx]
		if not far_lane.is_drivable():
			continue
		var lane_pos_2d: Vector2 = c_cut_2 + right_seg * far_lane.lateral_offset
		var is_fwd_far: bool = (far_lane.direction == LaneDef.Direction.FORWARD)
		var travel_dir: Vector2 = tan_2 if is_fwd_far else -tan_2
		var is_incoming: bool = (travel_dir.dot(out_cut) < 0.0)
		port.lane_anchors.append({
			"lane_index": orig_lane.index,
			"pos": lane_pos_2d,
			"dir": travel_dir,
			"is_incoming": is_incoming,
			"width": far_lane.width
		})

	return {
		"c_cut": c_cut_2,
		"out_cut": out_cut,
		"right_cut": right_cut,
		"l_cut": c_cut_2 - right_cut * half_w,
		"r_cut": c_cut_2 + right_cut * half_w
	}

static func _commit_port_cutback_on_chain(
	owner_node: JunctionNode,
	port: ConnectionPort,
	orig_seg: RoadSegment,
	chain: Dictionary,
	cutback_m: float
) -> Dictionary:
	var links: Array = chain.get("links", [])
	if links.is_empty():
		return _apply_port_cutback(port, orig_seg, cutback_m)

	var target_idx: int = _find_chain_link_index(chain, cutback_m)
	port.swallowed_segment_ids.clear()
	port.swallowed_node_ids.clear()

	# Swallow all intermediate stub segments and CONTINUATION nodes strictly before target_idx
	for i in range(target_idx):
		var stub_link: Dictionary = links[i]
		var stub_seg: RoadSegment = stub_link["seg"]
		stub_seg.is_swallowed_by_junction = true
		stub_seg.swallowed_by_node_id = owner_node.id
		stub_seg.t_cut_start = 0.5
		stub_seg.t_cut_end = 0.5
		port.swallowed_segment_ids.append(stub_seg.id)

		var mid_node: JunctionNode = stub_link["exit_node"]
		if mid_node != null:
			mid_node.is_swallowed_by_junction = true
			port.swallowed_node_ids.append(mid_node.id)

	var target_link: Dictionary = links[target_idx]
	var target_seg: RoadSegment = target_link["seg"]
	var target_entry_port: ConnectionPort = target_link["entry_port"]
	var is_start_l: bool = bool(target_link["is_start"])
	var target_len: float = float(target_link["length"])
	var local_d: float = clampf(cutback_m - float(target_link["start_dist"]), 0.0, target_len)

	var t_cut: float = 0.0
	if is_start_l:
		t_cut = target_seg.lut.distance_to_t(local_d)
		target_seg.t_cut_start = t_cut
	else:
		t_cut = target_seg.lut.distance_to_t(maxf(0.0, target_len - local_d))
		target_seg.t_cut_end = t_cut

	if target_seg.t_cut_start > target_seg.t_cut_end:
		var mid_t: float = 0.5 * (target_seg.t_cut_start + target_seg.t_cut_end)
		target_seg.t_cut_start = mid_t
		target_seg.t_cut_end = mid_t
		t_cut = mid_t

	port.cutback_dist = cutback_m
	port.t_cut = t_cut
	port.effective_segment_id = target_seg.id
	port.effective_route_port_id = target_entry_port.id if target_entry_port != null else port.id
	port.effective_is_start = is_start_l
	port.effective_lane_map = (target_link["lane_map"] as Dictionary).duplicate()

	var c_cut_3: Vector3 = Bezier4.eval_point(target_seg.p0, target_seg.p1, target_seg.p2, target_seg.p3, t_cut)
	var tan_3: Vector3 = Bezier4.eval_unit_tangent(target_seg.p0, target_seg.p1, target_seg.p2, target_seg.p3, t_cut)
	var tan_2: Vector2 = Geom2D.xz(tan_3)
	tan_2 = tan_2.normalized() if tan_2.length_squared() > 0.000001 else (port.out_dir if is_start_l else -port.out_dir)
	var out_cut: Vector2 = tan_2 if is_start_l else -tan_2
	var right_cut: Vector2 = Geom2D.right_normal(out_cut)
	var right_seg: Vector2 = Geom2D.right_normal(tan_2)
	var c_cut_2: Vector2 = Geom2D.xz(c_cut_3)
	var half_w: float = target_seg.road_type.total_width * 0.5

	port.lane_anchors.clear()
	var far_lanes: Array = target_seg.road_type.lanes
	for orig_lane_item in orig_seg.road_type.lanes:
		var orig_lane: LaneDef = orig_lane_item
		if not orig_lane.is_drivable():
			continue
		var far_idx: int = int(port.effective_lane_map.get(orig_lane.index, orig_lane.index))
		if far_idx < 0 or far_idx >= far_lanes.size():
			continue
		var far_lane: LaneDef = far_lanes[far_idx]
		if not far_lane.is_drivable():
			continue
		var lane_pos_2d: Vector2 = c_cut_2 + right_seg * far_lane.lateral_offset
		var is_fwd_far: bool = (far_lane.direction == LaneDef.Direction.FORWARD)
		var travel_dir: Vector2 = tan_2 if is_fwd_far else -tan_2
		var is_incoming: bool = (travel_dir.dot(out_cut) < 0.0)
		port.lane_anchors.append({
			"lane_index": orig_lane.index,
			"pos": lane_pos_2d,
			"dir": travel_dir,
			"is_incoming": is_incoming,
			"width": far_lane.width
		})

	return {
		"c_cut": c_cut_2,
		"out_cut": out_cut,
		"right_cut": right_cut,
		"l_cut": c_cut_2 - right_cut * half_w,
		"r_cut": c_cut_2 + right_cut * half_w
	}

static func _build_leg_entries(node: JunctionNode, graph: RoadGraph) -> Array[Dictionary]:
	var leg_entries: Array[Dictionary] = []
	for pid in node.port_ids:
		var port: ConnectionPort = graph.ports.get(pid)
		if port == null:
			continue
		var seg: RoadSegment = graph.segments.get(port.segment_id)
		if seg == null or seg.road_type == null:
			continue

		var t_end_raw: float = 0.0 if port.is_start else 1.0
		var end_v3: Vector3 = seg.p0 if port.is_start else seg.p3
		var tan_v3: Vector3 = Bezier4.eval_unit_tangent(seg.p0, seg.p1, seg.p2, seg.p3, t_end_raw)
		var out_2d: Vector2 = Geom2D.xz(tan_v3)
		if not port.is_start:
			out_2d = -out_2d
		if out_2d.length_squared() < 0.000001:
			var chord: Vector2 = Geom2D.xz(seg.p3 - seg.p0)
			if not port.is_start:
				chord = -chord
			out_2d = chord.normalized() if chord.length_squared() > 0.000001 else Vector2.RIGHT
		else:
			out_2d = out_2d.normalized()

		var right_2d: Vector2 = Geom2D.right_normal(out_2d)
		var half_w: float = seg.road_type.total_width * 0.5
		var pos_2d: Vector2 = Geom2D.xz(end_v3)

		port.world_pos = end_v3
		port.out_dir = out_2d
		port.right_dir = right_2d

		var in_lane_pts: Array[Vector2] = []
		var out_lane_pts: Array[Vector2] = []
		for lane in seg.road_type.lanes:
			if not lane.is_drivable():
				continue
			var lat_in_port: float = lane.lateral_offset if port.is_start else -lane.lateral_offset
			var lpt: Vector2 = pos_2d + right_2d * lat_in_port
			var is_fwd: bool = (lane.direction == LaneDef.Direction.FORWARD)
			var is_incoming: bool = (not is_fwd) if port.is_start else is_fwd
			if is_incoming:
				in_lane_pts.append(lpt)
			else:
				out_lane_pts.append(lpt)

		leg_entries.append({
			"port": port,
			"seg": seg,
			"pos_2d": pos_2d,
			"out_dir": out_2d,
			"right_dir": right_2d,
			"half_w": half_w,
			"r0": pos_2d + right_2d * half_w,
			"l0": pos_2d - right_2d * half_w,
			"in_lane_pts": in_lane_pts,
			"out_lane_pts": out_lane_pts,
			"dir_angle": fposmod(atan2(out_2d.y, out_2d.x), TAU),
			"sort_key": 0.0,
			"chain": {}
		})
	return leg_entries

static func _classify_node_from_legs(node: JunctionNode, leg_entries: Array[Dictionary]) -> JunctionNode.NodeKind:
	var n_legs: int = leg_entries.size()
	if n_legs == 0:
		return JunctionNode.NodeKind.ORPHAN
	if n_legs == 1:
		return JunctionNode.NodeKind.ENDPOINT
	if n_legs == 2:
		var e0: Dictionary = leg_entries[0]
		var e1: Dictionary = leg_entries[1]
		var p0_2d: Vector2 = e0["pos_2d"]
		var p1_2d: Vector2 = e1["pos_2d"]
		var d0: Vector2 = e0["out_dir"]
		var d1: Vector2 = e1["out_dir"]
		var same_world_profile: bool = _ports_match_seamlessly_in_world(e0, e1)
		var aligned_pos: bool = (p0_2d.distance_to(p1_2d) <= 0.05)
		var angle_between_deg: float = rad_to_deg(acos(clampf(d0.dot(d1), -1.0, 1.0)))
		if same_world_profile and aligned_pos and angle_between_deg >= CONTINUATION_MIN_DEG and not node.allow_u_turns:
			return JunctionNode.NodeKind.CONTINUATION
		return JunctionNode.NodeKind.TRANSITION
	return JunctionNode.NodeKind.JUNCTION

static func _clear_node_derived_fields(node: JunctionNode) -> void:
	node.boundary_poly = PackedVector2Array()
	node.boundary_polys.clear()
	node.corner_records.clear()
	node.all_lane_connections.clear()
	node.default_lane_connections.clear()
	node.active_lane_connections.clear()
	node.lane_conflicts.clear()
	node.connector_conflicts.clear()
	node.connector_lengths.clear()
	node.orphan_entry_count = 0
	node.orphan_exit_count = 0
	node.is_degenerate = false

static func _clear_inactive_node_controls(node: JunctionNode, reset_u_turns: bool) -> void:
	node.reset_to_default_connections()
	node.port_signs.clear()
	if reset_u_turns:
		node.allow_u_turns = false
	node.lights_enabled = false
	node.always_green_conns.clear()
	node.signal_phases.clear()
	node.has_custom_signal_plan = false

static func _compute_cutbacks_for_node(
	node: JunctionNode,
	leg_entries: Array[Dictionary],
	corner_gaps: PackedFloat32Array,
	max_cutbacks: PackedFloat32Array,
	center_2d: Vector2
) -> Dictionary:
	var n_legs: int = leg_entries.size()
	var anchor_2d: Vector2 = center_2d

	var cutbacks: PackedFloat32Array = PackedFloat32Array()
	cutbacks.resize(n_legs)
	for i in range(n_legs):
		var pos_i: Vector2 = leg_entries[i]["pos_2d"]
		var out_i: Vector2 = leg_entries[i]["out_dir"]
		var proj_along: float = (pos_i - anchor_2d).dot(out_i)
		var base_cut: float = maxf(1.0, -proj_along + 1.0) if proj_along < 0.0 else 1.0
		cutbacks[i] = minf(base_cut, max_cutbacks[i])

	var acute_rad: float = deg_to_rad(ACUTE_GORE_DEG)

	# Step 2A: All-pairs continuous taper + angle-capped compatible lane intersections
	for i in range(n_legs):
		for j in range(i + 1, n_legs):
			var a: Dictionary = leg_entries[i]
			var b: Dictionary = leg_entries[j]
			var out_a: Vector2 = a["out_dir"]
			var out_b: Vector2 = b["out_dir"]
			var ang_ij: float = acos(clampf(out_a.dot(out_b), -1.0, 1.0))
			var compatible: bool = _legs_have_compatible_flow(a, b, n_legs)

			if compatible and ang_ij >= deg_to_rad(115.0):
				var lat_shift: float = _max_compatible_lateral_shift(a, b)
				var half_diff: float = absf(float(a["half_w"]) - float(b["half_w"]))
				var effective_shift: float = maxf(lat_shift, half_diff)
				var taper_weight: float = clampf((rad_to_deg(ang_ij) - 115.0) / 45.0, 0.0, 1.0)
				if effective_shift > 0.25 or n_legs == 2:
					var min_total: float = 6.0 if (n_legs == 2 and node.allow_u_turns) else 4.0
					var req_total: float = clampf(maxf(min_total, 1.45 * effective_shift), min_total, 22.0) * taper_weight
					var axis_raw: Vector2 = out_b - out_a
					if axis_raw.length_squared() > 0.0001:
						var axis: Vector2 = axis_raw.normalized()
						var pos_a: Vector2 = a["pos_2d"]
						var pos_b: Vector2 = b["pos_2d"]
						var proj_a: float = (pos_a - anchor_2d).dot(-axis)
						var proj_b: float = (pos_b - anchor_2d).dot(axis)
						var target_half: float = req_total * 0.5
						var raw_need_a: float = maxf(0.0, target_half - proj_a)
						var raw_need_b: float = maxf(0.0, target_half - proj_b)
						var share_a: float = minf(raw_need_a, max_cutbacks[i])
						var share_b: float = minf(raw_need_b, max_cutbacks[j])
						var deficit_a: float = raw_need_a - share_a
						var deficit_b: float = raw_need_b - share_b
						share_b = minf(share_b + deficit_a, max_cutbacks[j])
						share_a = minf(share_a + deficit_b, max_cutbacks[i])
						cutbacks[i] = maxf(cutbacks[i], share_a)
						cutbacks[j] = maxf(cutbacks[j], share_b)

			if ang_ij <= acute_rad:
				var seg_a: RoadSegment = a["seg"]
				var seg_b: RoadSegment = b["seg"]
				var right_a: Vector2 = a["right_dir"]
				var lat_dist: float = absf((b["pos_2d"] - a["pos_2d"]).dot(right_a))
				if lat_dist < (float(a["half_w"]) + float(b["half_w"]) + 0.15):
					var max_acute: float = minf(minf(max_cutbacks[i], max_cutbacks[j]), 2.0 * maxf(seg_a.road_type.total_width, seg_b.road_type.total_width))
					var gore_dist: float = _compute_acute_gore_cutback(a, b, max_acute)
					cutbacks[i] = maxf(cutbacks[i], gore_dist)
					cutbacks[j] = maxf(cutbacks[j], gore_dist)
			elif compatible and ang_ij < deg_to_rad(172.0):
				var lat_shift_c: float = _max_compatible_lateral_shift(a, b)
				var deflect_deg: float = rad_to_deg(PI - ang_ij)
				var shallow_cap: float = clampf(maxf(5.5, 0.95 * lat_shift_c), 5.5, 14.5)
				var blend: float = clampf((deflect_deg - 15.0) / 50.0, 0.0, 1.0)
				var pair_cap: float = lerpf(shallow_cap, MAX_CUTBACK_METERS, blend * blend)
				var offset_reach: float = maxf(a["pos_2d"].distance_to(anchor_2d), b["pos_2d"].distance_to(anchor_2d))
				var max_reach: float = maxf(float(a["half_w"]) + float(b["half_w"]) + offset_reach + 14.0, 32.0)
				var lane_setback: float = clampf(2.4 * sin(ang_ij * 0.5), 1.6, 3.2)
				var req_pair: Vector2 = _compatible_lane_intersection_cutbacks(a, b, max_reach, lane_setback)
				if req_pair.x > 0.0:
					cutbacks[i] = maxf(cutbacks[i], minf(minf(req_pair.x, pair_cap), max_cutbacks[i]))
				if req_pair.y > 0.0:
					cutbacks[j] = maxf(cutbacks[j], minf(minf(req_pair.y, pair_cap), max_cutbacks[j]))

	# Step 2B: Adjacent clockwise curb-line intersections with smooth shallow-angle cap
	var pair_meta: Array[Dictionary] = []
	for i in range(n_legs):
		var j: int = (i + 1) % n_legs
		var a: Dictionary = leg_entries[i]
		var b: Dictionary = leg_entries[j]

		var gap: float = corner_gaps[i]
		var r0_a: Vector2 = a["r0"]
		var l0_b: Vector2 = b["l0"]
		var out_a: Vector2 = a["out_dir"]
		var out_b: Vector2 = b["out_dir"]
		var compatible: bool = _legs_have_compatible_flow(a, b, n_legs)
		var ctype: String = "DIRECT_SPAN"

		if gap >= deg_to_rad(COLLINEAR_MAX_DEG):
			ctype = "OUTER_BEND"
		elif gap >= deg_to_rad(COLLINEAR_MIN_DEG):
			ctype = "OUTER_SPAN"
		elif gap <= deg_to_rad(PARALLEL_GORE_DEG):
			ctype = "GORE_SEAM"
		else:
			var ix: Dictionary = Geom2D.line_line_intersect(r0_a, out_a, l0_b, out_b)
			if bool(ix.get("hit", false)):
				var u: float = float(ix.get("u", -999.0))
				var v: float = float(ix.get("v", -999.0))
				var offset_reach: float = maxf(a["pos_2d"].distance_to(anchor_2d), b["pos_2d"].distance_to(anchor_2d))
				var max_reach: float = maxf(float(a["half_w"]) + float(b["half_w"]) + offset_reach + 16.0, 36.0)
				var fillet_arm: float = _desired_fillet_arm(gap, compatible)
				var gap_deg: float = rad_to_deg(gap)
				var edge_cap: float = MAX_CUTBACK_METERS
				if gap_deg > 130.0:
					var obt_t: float = clampf((162.0 - gap_deg) / 32.0, 0.0, 1.0)
					edge_cap = lerpf(12.0, MAX_CUTBACK_METERS, obt_t * obt_t)
				elif gap_deg < 24.0:
					edge_cap = 14.0
				if u > 0.0 and u <= edge_cap and v > -max_reach and v <= MAX_CUTBACK_METERS:
					cutbacks[i] = maxf(cutbacks[i], minf(minf(u + fillet_arm, edge_cap), max_cutbacks[i]))
				if v > 0.0 and v <= edge_cap and u > -max_reach and u <= MAX_CUTBACK_METERS:
					cutbacks[j] = maxf(cutbacks[j], minf(minf(v + fillet_arm, edge_cap), max_cutbacks[j]))
				ctype = "FILLET_CORNER" if compatible else "GORE_CORNER"

		pair_meta.append({
			"leg_a": i,
			"leg_b": j,
			"gap_rad": gap,
			"compatible": compatible,
			"corner_type": ctype,
			"r0_a": r0_a,
			"l0_b": l0_b
		})

	for i in range(n_legs):
		cutbacks[i] = clampf(cutbacks[i], 0.0, max_cutbacks[i])

	# Step 3: Iterative rebalancing (pure mouth sampling — zero segment mutation)
	var mouth_data: Array[Dictionary] = _evaluate_all_mouths(leg_entries, cutbacks)
	for _iter in range(20):
		var adjusted: bool = false

		if _enforce_forward_facing_corners(mouth_data, pair_meta, cutbacks, max_cutbacks):
			mouth_data = _evaluate_all_mouths(leg_entries, cutbacks)
			adjusted = true

		if _enforce_lane_turn_clearance(leg_entries, mouth_data, cutbacks, max_cutbacks):
			mouth_data = _evaluate_all_mouths(leg_entries, cutbacks)
			adjusted = true

		if _align_parallel_sibling_mouths(leg_entries, anchor_2d, cutbacks, max_cutbacks):
			mouth_data = _evaluate_all_mouths(leg_entries, cutbacks)
			adjusted = true

		var collided: bool = false
		for a_idx in range(n_legs):
			for b_idx in range(a_idx + 1, n_legs):
				if _do_mouths_or_ribbons_collide(leg_entries, mouth_data, cutbacks, a_idx, b_idx):
					var can_a: bool = cutbacks[a_idx] + 0.01 < max_cutbacks[a_idx]
					var can_b: bool = cutbacks[b_idx] + 0.01 < max_cutbacks[b_idx]
					var imbalance_limit: float = 4.0 if n_legs == 2 else 16.0
					if can_a and (not can_b and cutbacks[a_idx] - cutbacks[b_idx] < imbalance_limit or can_b and cutbacks[a_idx] <= cutbacks[b_idx] + 2.0):
						cutbacks[a_idx] = minf(cutbacks[a_idx] + 1.0, max_cutbacks[a_idx])
						collided = true
					if can_b and (not can_a and cutbacks[b_idx] - cutbacks[a_idx] < imbalance_limit or can_a and cutbacks[b_idx] <= cutbacks[a_idx] + 2.0):
						cutbacks[b_idx] = minf(cutbacks[b_idx] + 1.0, max_cutbacks[b_idx])
						collided = true
		if collided:
			mouth_data = _evaluate_all_mouths(leg_entries, cutbacks)
			adjusted = true

		if not adjusted:
			break

	return {
		"cutbacks": cutbacks,
		"pair_meta": pair_meta,
		"mouth_data": mouth_data
	}

# --- Pass 2: Deterministic Compound Cluster Detection (3-Node Cap) ---

static func _node_numeric_id(nid: String) -> int:
	var us_idx: int = nid.rfind("_")
	if us_idx >= 0 and us_idx + 1 < nid.length():
		var tail: String = nid.substr(us_idx + 1)
		if tail.is_valid_int():
			return int(tail)
	return 2147483647

static func _cmp_node_id_numeric(a: String, b: String) -> bool:
	var na: int = _node_numeric_id(a)
	var nb: int = _node_numeric_id(b)
	if na != nb:
		return na < nb
	return a < b

static func _cmp_compound_edge_desc(a: Dictionary, b: Dictionary) -> bool:
	var sa: float = float(a.get("severity", 0.0))
	var sb: float = float(b.get("severity", 0.0))
	if absf(sa - sb) > 0.001:
		return sa > sb
	var ua: String = str(a.get("u", ""))
	var ub: String = str(b.get("u", ""))
	if ua != ub:
		return _cmp_node_id_numeric(ua, ub)
	return _cmp_node_id_numeric(str(a.get("v", "")), str(b.get("v", "")))

static func _uf_find(parent: Dictionary, x: String) -> String:
	var cur: String = x
	while str(parent.get(cur, cur)) != cur:
		cur = str(parent[cur])
	var walk: String = x
	while str(parent.get(walk, walk)) != cur:
		var nxt: String = str(parent[walk])
		parent[walk] = cur
		walk = nxt
	return cur

static func _build_provisional_footprint(node: JunctionNode, mouth_data: Array[Dictionary]) -> PackedVector2Array:
	var pts := PackedVector2Array()
	pts.append(Geom2D.xz(node.anchor_pos))
	for m in mouth_data:
		pts.append(m["l_cut"])
		pts.append(m["r_cut"])
	if pts.size() < 3:
		return PackedVector2Array()
	var hull: PackedVector2Array = Geometry2D.convex_hull(pts)
	if hull.size() >= 3 and Geometry2D.is_polygon_clockwise(hull):
		hull.reverse()
	return hull

static func _do_provisional_footprints_collide(
	nid_a: String,
	nid_b: String,
	legs_a: Array[Dictionary],
	legs_b: Array[Dictionary],
	mouths_a: Array[Dictionary],
	mouths_b: Array[Dictionary],
	cuts_a: PackedFloat32Array,
	cuts_b: PackedFloat32Array,
	hull_a: PackedVector2Array,
	hull_b: PackedVector2Array
) -> bool:
	# 1. Convex-hull overlap check (catches slanted side legs encroaching into neighbor junction box)
	if hull_a.size() >= 3 and hull_b.size() >= 3:
		var inter_polys: Array[PackedVector2Array] = Geometry2D.intersect_polygons(hull_a, hull_b)
		for ip in inter_polys:
			if ip.size() >= 3 and absf(Geom2D.signed_area(ip)) > 0.25:
				return true

	# 2. Non-shared leg mouth & 2.5m curb-stub intersection check
	for ia in range(legs_a.size()):
		var chain_a: Dictionary = legs_a[ia].get("chain", {})
		var far_a: JunctionNode = chain_a.get("far_node", null)
		if far_a != null and far_a.id == nid_b:
			continue
		var ma: Dictionary = mouths_a[ia]
		var la: Vector2 = ma["l_cut"]
		var ra: Vector2 = ma["r_cut"]
		var stub_a: Dictionary = _sample_curb_pair_on_chain(chain_a, legs_a[ia]["seg"], legs_a[ia]["port"], cuts_a[ia] + 2.5)
		var a_edges: Array = [[la, ra], [la, stub_a["l_pt"]], [ra, stub_a["r_pt"]]]

		for ib in range(legs_b.size()):
			var chain_b: Dictionary = legs_b[ib].get("chain", {})
			var far_b: JunctionNode = chain_b.get("far_node", null)
			if far_b != null and far_b.id == nid_a:
				continue
			var mb: Dictionary = mouths_b[ib]
			var lb: Vector2 = mb["l_cut"]
			var rb: Vector2 = mb["r_cut"]
			var stub_b: Dictionary = _sample_curb_pair_on_chain(chain_b, legs_b[ib]["seg"], legs_b[ib]["port"], cuts_b[ib] + 2.5)
			var b_edges: Array = [[lb, rb], [lb, stub_b["l_pt"]], [rb, stub_b["r_pt"]]]

			for ae in a_edges:
				for be in b_edges:
					var ix: Dictionary = Geom2D.segments_intersect(ae[0], ae[1], be[0], be[1])
					if bool(ix.get("hit", false)):
						return true

	return false

static func _count_cluster_external_legs(
	member_ids: Array[String],
	leg_entries_by_node: Dictionary
) -> int:
	var mset: Dictionary = {}
	for mid in member_ids:
		mset[mid] = true
	var ext_count: int = 0
	for mid in member_ids:
		var legs: Array[Dictionary] = leg_entries_by_node.get(mid, [] as Array[Dictionary])
		for entry in legs:
			var chain: Dictionary = entry.get("chain", {})
			var far_node: JunctionNode = chain.get("far_node", null)
			if far_node == null or not mset.has(far_node.id):
				ext_count += 1
	return ext_count

static func _detect_compound_clusters(
	active_ids: Array[String],
	active_set: Dictionary,
	leg_entries_by_node: Dictionary,
	probe_cuts_by_node: Dictionary,
	probe_max_by_node: Dictionary,
	probe_mouths_by_node: Dictionary,
	probe_hulls_by_node: Dictionary
) -> Array[Array]:
	var pair_best_sev: Dictionary = {} # "u|v" -> Dictionary{u, v, severity}

	for nid_a in active_ids:
		var legs_a: Array[Dictionary] = leg_entries_by_node[nid_a]
		var pcuts_a: PackedFloat32Array = probe_cuts_by_node[nid_a]
		var pmax_a: PackedFloat32Array = probe_max_by_node[nid_a]
		var mouths_a: Array[Dictionary] = probe_mouths_by_node[nid_a]
		var hull_a: PackedVector2Array = probe_hulls_by_node[nid_a]

		for ia in range(legs_a.size()):
			var entry_a: Dictionary = legs_a[ia]
			var port_a: ConnectionPort = entry_a["port"]
			var chain_a: Dictionary = entry_a.get("chain", {})
			var far_node: JunctionNode = chain_a.get("far_node", null)
			var far_port: ConnectionPort = chain_a.get("far_port", null)
			if far_node == null or far_port == null or far_node.id == nid_a:
				continue
			if not active_set.has(far_node.id):
				continue

			var nid_b: String = far_node.id
			var total_len: float = float(chain_a.get("total_length", 0.0))
			if total_len > MAX_COMPOUND_LINK_LENGTH_M:
				continue

			# Trigger 1: Shared-chain cutback deficit (with starvation estimate when short stub capped Pass 1)
			var nat_a: float = port_a.natural_cutback_dist
			var nat_b: float = far_port.natural_cutback_dist
			var demand_a: float = nat_a
			if pcuts_a[ia] >= pmax_a[ia] - 0.05 and pmax_a[ia] < MAX_CUTBACK_METERS - 0.1:
				demand_a = maxf(demand_a, float(entry_a["half_w"]) * 1.5)

			var demand_b: float = nat_b
			var legs_b: Array[Dictionary] = leg_entries_by_node[nid_b]
			var pcuts_b: PackedFloat32Array = probe_cuts_by_node[nid_b]
			var pmax_b: PackedFloat32Array = probe_max_by_node[nid_b]
			for ib in range(legs_b.size()):
				var pb: ConnectionPort = legs_b[ib]["port"]
				if pb.id == far_port.id:
					if pcuts_b[ib] >= pmax_b[ib] - 0.05 and pmax_b[ib] < MAX_CUTBACK_METERS - 0.1:
						demand_b = maxf(demand_b, float(legs_b[ib]["half_w"]) * 1.5)
					break

			var deficit: float = (demand_a + demand_b + COMPOUND_TRIGGER_MARGIN_M) - total_len
			var trigger: bool = (deficit > 0.0)
			var severity: float = deficit if trigger else 0.0

			# Trigger 2: Angled side-leg footprint/mouth encroachment (e.g. slanted nearby leg)
			if not trigger:
				var mouths_b: Array[Dictionary] = probe_mouths_by_node[nid_b]
				var hull_b: PackedVector2Array = probe_hulls_by_node[nid_b]
				if _do_provisional_footprints_collide(
					nid_a, nid_b, legs_a, legs_b, mouths_a, mouths_b, pcuts_a, pcuts_b, hull_a, hull_b
				):
					trigger = true
					severity = maxf(0.5, MAX_COMPOUND_LINK_LENGTH_M - total_len)

			if not trigger:
				continue

			var u: String = nid_a if _cmp_node_id_numeric(nid_a, nid_b) else nid_b
			var v: String = nid_b if u == nid_a else nid_a
			var pkey: String = "%s|%s" % [u, v]
			if not pair_best_sev.has(pkey) or severity > float((pair_best_sev[pkey] as Dictionary)["severity"]):
				pair_best_sev[pkey] = {"u": u, "v": v, "severity": severity}

	if pair_best_sev.is_empty():
		return []

	var cand_edges: Array[Dictionary] = []
	for item in pair_best_sev.values():
		cand_edges.append(item)
	cand_edges.sort_custom(Callable(JunctionSolver, "_cmp_compound_edge_desc"))

	# Order-invariant Union-Find with strict 3-node cap
	var parent: Dictionary = {}
	var comp_members: Dictionary = {} # root -> Array[String]
	for nid in active_ids:
		parent[nid] = nid
		comp_members[nid] = [nid] as Array[String]

	for edge in cand_edges:
		var u: String = str(edge["u"])
		var v: String = str(edge["v"])
		var ru: String = _uf_find(parent, u)
		var rv: String = _uf_find(parent, v)
		if ru == rv:
			continue
		var mem_u: Array[String] = comp_members[ru]
		var mem_v: Array[String] = comp_members[rv]
		if mem_u.size() + mem_v.size() > COMPOUND_MAX_NODES:
			continue

		var merged: Array[String] = []
		for m in mem_u:
			merged.append(m)
		for m in mem_v:
			merged.append(m)
		if _count_cluster_external_legs(merged, leg_entries_by_node) < 2:
			continue

		parent[rv] = ru
		comp_members[ru] = merged
		comp_members.erase(rv)

	var clusters: Array[Array] = []
	for root_item in comp_members.keys():
		var members: Array[String] = comp_members[root_item]
		if members.size() >= 2:
			members.sort_custom(Callable(JunctionSolver, "_cmp_node_id_numeric"))
			clusters.append(members)

	return clusters

static func _solve_node_geometry_and_controls(
	node: JunctionNode,
	graph: RoadGraph,
	leg_entries: Array[Dictionary],
	corner_gaps: PackedFloat32Array,
	final_max: PackedFloat32Array,
	center_2d: Vector2,
	cached_cutback_res: Dictionary = {}
) -> void:
	var n_legs: int = leg_entries.size()
	if n_legs < 2:
		return

	var final_res: Dictionary = (
		cached_cutback_res
		if not cached_cutback_res.is_empty()
		else _compute_cutbacks_for_node(node, leg_entries, corner_gaps, final_max, center_2d)
	)
	var final_cuts: PackedFloat32Array = final_res["cutbacks"]
	var pair_meta: Array[Dictionary] = final_res["pair_meta"]

	var eff_pids: Array[String] = []
	var mouth_data: Array[Dictionary] = []
	for i in range(n_legs):
		var port_i: ConnectionPort = leg_entries[i]["port"]
		var seg_i: RoadSegment = leg_entries[i]["seg"]
		var chain_i: Dictionary = leg_entries[i]["chain"]
		eff_pids.append(port_i.id)
		var snapped_cut: float = _snap_cutback_past_close_continuations(final_cuts[i], chain_i, final_max[i])
		var m_info: Dictionary = _commit_port_cutback_on_chain(node, port_i, seg_i, chain_i, snapped_cut)
		mouth_data.append(m_info)

	node.effective_port_ids = eff_pids

	# Full lane connections + Clipper lane-envelope patch run on real graphs only;
	# live drag previews jump straight to the fast curb-fillet polygon (Step 4C).
	if not graph.is_preview_graph:
		# Step 4A: Generate cross-port lane connections + opt-in same-port U-turns
		node.all_lane_connections = _build_all_lane_connections(leg_entries, mouth_data, node.allow_u_turns)
		_resolve_lane_connection_states(node, leg_entries, mouth_data)

		for i in range(n_legs):
			var j: int = (i + 1) % n_legs
			var ma: Dictionary = mouth_data[i]
			var mb: Dictionary = mouth_data[j]
			node.corner_records.append({
				"leg_a": i,
				"leg_b": j,
				"corner_type": "LANE_ENVELOPE",
				"has_apex": false,
				"apex": Vector2.ZERO,
				"r0_a": ma["r_cut"],
				"l0_b": mb["l_cut"],
				"l_cut_a": ma["l_cut"],
				"r_cut_a": ma["r_cut"],
				"l_cut_b": mb["l_cut"]
			})

		# Step 4B: Build complete Lane-Envelope Junction Patch (U-turns skipped inside)
		if not node.all_lane_connections.is_empty():
			var env_polys: Array[PackedVector2Array] = _build_lane_envelope_polygons(
				node.all_lane_connections, leg_entries, mouth_data, false
			)
			var valid_env: Array[PackedVector2Array] = []
			for ep in env_polys:
				if ep.size() >= 3 and not Geometry2D.triangulate_polygon(ep).is_empty():
					valid_env.append(ep)
			if not valid_env.is_empty():
				node.boundary_polys = valid_env
				node.boundary_poly = valid_env[0]
				node.is_degenerate = false
				return

	# Step 4C: Fast curb-based polygon (used for live drag previews and fallback)
	var raw_poly: PackedVector2Array = _assemble_boundary_polygon(mouth_data, pair_meta, node.corner_records, true)
	var clean_poly: PackedVector2Array = Geom2D.clean_polygon(raw_poly, 0.04)

	if clean_poly.size() >= 4 and Geom2D.has_self_intersection(clean_poly):
		var straight_records: Array[Dictionary] = []
		var straight_raw: PackedVector2Array = _assemble_boundary_polygon(mouth_data, pair_meta, straight_records, false)
		var straight_clean: PackedVector2Array = Geom2D.clean_polygon(straight_raw, 0.04)
		if straight_clean.size() >= 3 and not Geom2D.has_self_intersection(straight_clean):
			clean_poly = straight_clean
			node.corner_records = straight_records

	if clean_poly.size() < 3:
		node.is_degenerate = true
		node.boundary_poly = clean_poly
		if not clean_poly.is_empty():
			node.boundary_polys = [clean_poly]
		if not graph.is_preview_graph:
			print("[WARN] Junction ", node.id, " has <3 boundary vertices")
		return

	var has_cross: bool = Geom2D.has_self_intersection(clean_poly)
	var tris: PackedInt32Array = Geometry2D.triangulate_polygon(clean_poly)
	if has_cross or tris.is_empty():
		node.is_degenerate = true
		var hull: PackedVector2Array = Geometry2D.convex_hull(clean_poly)
		node.boundary_poly = hull
		node.boundary_polys = [hull]
		if not graph.is_preview_graph:
			print("[WARN] Junction ", node.id, " degenerate/self-intersecting polygon; using red convex-hull fallback")
	else:
		node.is_degenerate = false
		node.boundary_poly = clean_poly
		node.boundary_polys = [clean_poly]

static func expand_region(seed_node_ids: Array[String], graph: RoadGraph) -> Array[String]:
	var region_set: Dictionary = {}
	var queue: Array[String] = []
	var expand_neighbors_of: Dictionary = {}

	for raw_id in seed_node_ids:
		var nid: String = str(raw_id)
		if nid.is_empty() or not graph.nodes.has(nid) or region_set.has(nid):
			continue
		region_set[nid] = true
		expand_neighbors_of[nid] = true
		queue.append(nid)

	var head: int = 0
	while head < queue.size():
		var cur_id: String = queue[head]
		head += 1
		var cur_node: JunctionNode = graph.nodes.get(cur_id)
		if cur_node == null:
			continue

		# Always pull in all members of an existing compound cluster together
		if not cur_node.compound_member_ids.is_empty():
			expand_neighbors_of[cur_id] = true
			for cmid in cur_node.compound_member_ids:
				if not cmid.is_empty() and graph.nodes.has(cmid):
					expand_neighbors_of[cmid] = true
					if not region_set.has(cmid):
						region_set[cmid] = true
						queue.append(cmid)

		var should_walk_out: bool = (
			expand_neighbors_of.has(cur_id)
			or cur_node.kind == JunctionNode.NodeKind.CONTINUATION
			or cur_node.is_swallowed_by_junction
		)

		for pid in cur_node.port_ids:
			var port: ConnectionPort = graph.ports.get(pid)
			if port == null:
				continue

			for sw_nid in port.swallowed_node_ids:
				if not sw_nid.is_empty() and graph.nodes.has(sw_nid) and not region_set.has(sw_nid):
					region_set[sw_nid] = true
					queue.append(sw_nid)

			var seg: RoadSegment = graph.segments.get(port.segment_id)
			if seg == null:
				continue

			if not seg.swallowed_by_node_id.is_empty() and graph.nodes.has(seg.swallowed_by_node_id):
				var sw_owner: String = seg.swallowed_by_node_id
				if not region_set.has(sw_owner):
					region_set[sw_owner] = true
					expand_neighbors_of[sw_owner] = true
					queue.append(sw_owner)

			if not should_walk_out:
				continue

			var far_pid: String = seg.end_port_id if port.is_start else seg.start_port_id
			var far_port: ConnectionPort = graph.ports.get(far_pid)
			if far_port == null or far_port.node_id.is_empty():
				continue
			var far_nid: String = far_port.node_id
			if graph.nodes.has(far_nid) and not region_set.has(far_nid):
				region_set[far_nid] = true
				queue.append(far_nid)

	var out: Array[String] = []
	for nid_item in region_set.keys():
		out.append(str(nid_item))
	out.sort_custom(Callable(JunctionSolver, "_cmp_node_id_numeric"))
	return out

static func solve_junction(node: JunctionNode, graph: RoadGraph) -> void:
	if node == null or graph == null:
		return
	var region_ids: Array[String] = expand_region([node.id], graph)
	solve_region(region_ids, graph)

static func solve_region(region_node_ids: Array[String], graph: RoadGraph) -> void:
	if graph == null or region_node_ids.is_empty():
		return

	var sorted_ids: Array[String] = []
	var region_set: Dictionary = {}
	for raw_id in region_node_ids:
		var nid: String = str(raw_id)
		if not nid.is_empty() and graph.nodes.has(nid) and not region_set.has(nid):
			region_set[nid] = true
			sorted_ids.append(nid)
	if sorted_ids.is_empty():
		return
	sorted_ids.sort_custom(Callable(JunctionSolver, "_cmp_node_id_numeric"))

	# --- Step 0: Non-destructive reset of region segments, ports, and derived node state ---
	var segs_to_reset: Dictionary = {}
	for nid in sorted_ids:
		var node: JunctionNode = graph.nodes[nid]
		for isid in node.compound_internal_segment_ids:
			if not isid.is_empty():
				segs_to_reset[isid] = true
		for pid in node.port_ids:
			var port: ConnectionPort = graph.ports.get(pid)
			if port == null:
				continue
			if not port.segment_id.is_empty():
				segs_to_reset[port.segment_id] = true
			if not port.effective_segment_id.is_empty():
				segs_to_reset[port.effective_segment_id] = true
			for sw_sid in port.swallowed_segment_ids:
				if not sw_sid.is_empty():
					segs_to_reset[sw_sid] = true

	for sid_item in segs_to_reset.keys():
		var seg: RoadSegment = graph.segments.get(str(sid_item))
		if seg == null:
			continue
		if seg.is_swallowed_by_junction and (seg.swallowed_by_node_id.is_empty() or region_set.has(seg.swallowed_by_node_id)):
			seg.is_swallowed_by_junction = false
			seg.swallowed_by_node_id = ""
			seg.t_cut_start = 0.0
			seg.t_cut_end = 1.0
		else:
			var sp: ConnectionPort = graph.ports.get(seg.start_port_id)
			var ep: ConnectionPort = graph.ports.get(seg.end_port_id)
			if sp != null and region_set.has(sp.node_id):
				seg.t_cut_start = 0.0
			if ep != null and region_set.has(ep.node_id):
				seg.t_cut_end = 1.0

	var leg_entries_by_node: Dictionary = {}
	var active_ids: Array[String] = []
	var active_set: Dictionary = {}
	var inactive_ids: Array[String] = []

	for nid in sorted_ids:
		var node: JunctionNode = graph.nodes[nid]
		_clear_node_derived_fields(node)
		node.is_swallowed_by_junction = false
		node.compound_cluster_id = ""
		node.compound_host_id = ""
		node.compound_member_ids.clear()
		node.compound_internal_segment_ids.clear()
		node.effective_port_ids.clear()

		for pid in node.port_ids:
			var port: ConnectionPort = graph.ports.get(pid)
			if port == null:
				continue
			port.cutback_dist = 0.0
			port.natural_cutback_dist = 0.0
			port.t_cut = 0.0 if port.is_start else 1.0
			port.is_compound_internal = false
			port.effective_segment_id = port.segment_id
			port.effective_route_port_id = port.id
			port.effective_is_start = port.is_start
			port.effective_lane_map.clear()
			port.swallowed_segment_ids.clear()
			port.swallowed_node_ids.clear()
			port.lane_anchors.clear()

		var leg_entries: Array[Dictionary] = _build_leg_entries(node, graph)
		node.kind = _classify_node_from_legs(node, leg_entries)
		leg_entries_by_node[nid] = leg_entries
		if node.kind == JunctionNode.NodeKind.JUNCTION or node.kind == JunctionNode.NodeKind.TRANSITION:
			active_ids.append(nid)
			active_set[nid] = true
		else:
			inactive_ids.append(nid)

	# --- Pass 1: Independent Natural Setback Probe (order-invariant + continuation chains) ---
	var corner_gaps_by_node: Dictionary = {}
	var probe_cuts_by_node: Dictionary = {}
	var probe_max_by_node: Dictionary = {}
	var probe_mouths_by_node: Dictionary = {}
	var probe_res_by_node: Dictionary = {}
	var probe_hulls_by_node: Dictionary = {}

	for nid in active_ids:
		var node: JunctionNode = graph.nodes[nid]
		var leg_entries: Array[Dictionary] = leg_entries_by_node[nid]
		_sort_leg_entries_cw(leg_entries)
		var corner_gaps: PackedFloat32Array = _compute_corner_gaps(leg_entries)
		corner_gaps_by_node[nid] = corner_gaps

		var n_legs: int = leg_entries.size()
		var probe_max: PackedFloat32Array = PackedFloat32Array()
		probe_max.resize(n_legs)

		for i in range(n_legs):
			var port_i: ConnectionPort = leg_entries[i]["port"]
			var chain: Dictionary = _walk_continuation_chain(port_i, graph)
			leg_entries[i]["chain"] = chain
			var total_len: float = float(chain["total_length"])
			var far_node: JunctionNode = chain["far_node"]
			var far_port: ConnectionPort = chain["far_port"]

			if far_node == null or far_node.kind == JunctionNode.NodeKind.ENDPOINT or far_node.kind == JunctionNode.NodeKind.ORPHAN or far_node.kind == JunctionNode.NodeKind.CONTINUATION or region_set.has(far_node.id):
				probe_max[i] = minf(MAX_CUTBACK_METERS, maxf(0.0, total_len - MIN_REMAINING_SEGMENT_BODY))
			else:
				var far_cut: float = far_port.cutback_dist if far_port != null else 0.0
				probe_max[i] = minf(MAX_CUTBACK_METERS, maxf(0.0, total_len - far_cut - MIN_REMAINING_SEGMENT_BODY))

		var probe_res: Dictionary = _compute_cutbacks_for_node(
			node, leg_entries, corner_gaps, probe_max, Geom2D.xz(node.anchor_pos)
		)
		var probe_cuts: PackedFloat32Array = probe_res["cutbacks"]
		var probe_mouths: Array[Dictionary] = probe_res["mouth_data"]
		probe_cuts_by_node[nid] = probe_cuts
		probe_max_by_node[nid] = probe_max
		probe_mouths_by_node[nid] = probe_mouths
		probe_res_by_node[nid] = probe_res
		probe_hulls_by_node[nid] = _build_provisional_footprint(node, probe_mouths)

		for i in range(n_legs):
			var port_i: ConnectionPort = leg_entries[i]["port"]
			var chain_i: Dictionary = leg_entries[i]["chain"]
			var snapped: float = _snap_cutback_past_close_continuations(probe_cuts[i], chain_i, probe_max[i])
			port_i.natural_cutback_dist = snapped

	# --- Pass 2: Deterministic Compound Cluster Detection (3-Node Cap) ---
	var compound_clusters: Array[Array] = _detect_compound_clusters(
		active_ids, active_set, leg_entries_by_node,
		probe_cuts_by_node, probe_max_by_node, probe_mouths_by_node, probe_hulls_by_node
	)

	var compound_member_to_host: Dictionary = {} # member_nid -> host_nid
	var compound_host_legs: Dictionary = {} # host_nid -> Array[Dictionary]
	var compound_host_center: Dictionary = {} # host_nid -> Vector2

	for members_raw in compound_clusters:
		var members: Array[String] = []
		var member_set: Dictionary = {}
		var center_sum: Vector2 = Vector2.ZERO
		for m_item in members_raw:
			var mid: String = str(m_item)
			members.append(mid)
			member_set[mid] = true
			center_sum += Geom2D.xz((graph.nodes[mid] as JunctionNode).anchor_pos)

		var host_id: String = members[0]
		var cluster_id: String = "compound_" + host_id
		var host_node: JunctionNode = graph.nodes[host_id]
		var internal_seg_set: Dictionary = {}
		var ext_legs: Array[Dictionary] = []

		for mid in members:
			compound_member_to_host[mid] = host_id
			var m_node: JunctionNode = graph.nodes[mid]
			m_node.compound_cluster_id = cluster_id
			m_node.compound_host_id = host_id
			m_node.compound_member_ids = members.duplicate()

			var m_legs: Array[Dictionary] = leg_entries_by_node[mid]
			for entry in m_legs:
				var port_e: ConnectionPort = entry["port"]
				var chain_e: Dictionary = entry.get("chain", {})
				var far_node_e: JunctionNode = chain_e.get("far_node", null)
				if far_node_e != null and member_set.has(far_node_e.id):
					port_e.is_compound_internal = true
					var links: Array = chain_e.get("links", [])
					for li in range(links.size()):
						var link: Dictionary = links[li]
						var stub_seg: RoadSegment = link["seg"]
						stub_seg.is_swallowed_by_junction = true
						stub_seg.swallowed_by_node_id = host_id
						stub_seg.t_cut_start = 0.5
						stub_seg.t_cut_end = 0.5
						internal_seg_set[stub_seg.id] = true
						if li < links.size() - 1:
							var mid_cont: JunctionNode = link["exit_node"]
							if mid_cont != null:
								mid_cont.is_swallowed_by_junction = true
				else:
					port_e.is_compound_internal = false
					ext_legs.append(entry)

		var internal_segs: Array[String] = []
		for sid_item in internal_seg_set.keys():
			internal_segs.append(str(sid_item))
		internal_segs.sort()
		host_node.compound_internal_segment_ids = internal_segs

		_sort_leg_entries_cw(ext_legs)
		host_node.kind = JunctionNode.NodeKind.JUNCTION if ext_legs.size() >= 3 else JunctionNode.NodeKind.TRANSITION
		compound_host_legs[host_id] = ext_legs
		compound_host_center[host_id] = center_sum / float(members.size())

	# --- Pass 3: Order-Invariant Final Solve (Single Active Nodes + Compound Hosts) ---
	for nid in active_ids:
		var node: JunctionNode = graph.nodes[nid]
		if compound_member_to_host.has(nid) and str(compound_member_to_host[nid]) != nid:
			# Compound secondary: keep boundary/connections empty, but DO NOT wipe saved user controls
			node.effective_port_ids.clear()
			continue

		var is_compound: bool = compound_host_legs.has(nid)
		var leg_entries: Array[Dictionary] = compound_host_legs[nid] if is_compound else leg_entries_by_node[nid]
		var corner_gaps: PackedFloat32Array = _compute_corner_gaps(leg_entries) if is_compound else corner_gaps_by_node[nid]
		var center_2d: Vector2 = compound_host_center[nid] if is_compound else Geom2D.xz(node.anchor_pos)
		var n_legs: int = leg_entries.size()

		var final_max: PackedFloat32Array = PackedFloat32Array()
		final_max.resize(n_legs)
		for i in range(n_legs):
			var port_i: ConnectionPort = leg_entries[i]["port"]
			var chain_i: Dictionary = leg_entries[i]["chain"]
			var total_len: float = float(chain_i["total_length"])
			var avail: float = maxf(0.0, total_len - MIN_REMAINING_SEGMENT_BODY)
			var far_node: JunctionNode = chain_i["far_node"]
			var far_port: ConnectionPort = chain_i["far_port"]

			if far_node == null or far_node.kind == JunctionNode.NodeKind.ENDPOINT or far_node.kind == JunctionNode.NodeKind.ORPHAN or far_node.kind == JunctionNode.NodeKind.CONTINUATION:
				final_max[i] = minf(MAX_CUTBACK_METERS, avail)
			elif region_set.has(far_node.id):
				var my_nat: float = port_i.natural_cutback_dist
				var far_nat: float = far_port.natural_cutback_dist if far_port != null else 0.0
				if my_nat + far_nat <= avail:
					final_max[i] = minf(MAX_CUTBACK_METERS, maxf(my_nat, avail - far_nat))
				else:
					var denom: float = my_nat + far_nat
					var share: float = (my_nat / denom) if denom > 0.001 else 0.5
					final_max[i] = minf(MAX_CUTBACK_METERS, avail * share)
			else:
				var far_cut: float = far_port.cutback_dist if far_port != null else 0.0
				final_max[i] = minf(MAX_CUTBACK_METERS, maxf(0.0, total_len - far_cut - MIN_REMAINING_SEGMENT_BODY))

		var cached_res: Dictionary = {}
		if not is_compound and probe_res_by_node.has(nid):
			var p_cuts: PackedFloat32Array = probe_cuts_by_node[nid]
			var p_max: PackedFloat32Array = probe_max_by_node[nid]
			var can_reuse: bool = (p_cuts.size() == n_legs and p_max.size() == n_legs)
			if can_reuse:
				for i in range(n_legs):
					var eff_cap: float = minf(p_max[i], final_max[i])
					if p_cuts[i] >= eff_cap - 0.02 and absf(final_max[i] - p_max[i]) > 0.001:
						can_reuse = false
						break
			if can_reuse:
				cached_res = probe_res_by_node[nid]

		_solve_node_geometry_and_controls(node, graph, leg_entries, corner_gaps, final_max, center_2d, cached_res)

	# --- Finalize ORPHAN / ENDPOINT / CONTINUATION nodes (preserving swallowed state) ---
	for nid in inactive_ids:
		var node: JunctionNode = graph.nodes[nid]
		var leg_entries: Array[Dictionary] = leg_entries_by_node[nid]
		if not node.is_swallowed_by_junction:
			for entry in leg_entries:
				var seg_i: RoadSegment = entry["seg"]
				var port_i: ConnectionPort = entry["port"]
				if not seg_i.is_swallowed_by_junction:
					_apply_port_cutback(port_i, seg_i, 0.0)
		if not graph.is_preview_graph:
			var reset_u: bool = (node.kind == JunctionNode.NodeKind.ORPHAN or node.kind == JunctionNode.NodeKind.ENDPOINT)
			_clear_inactive_node_controls(node, reset_u)

static func _resolve_lane_connection_states(
	node: JunctionNode,
	leg_entries: Array[Dictionary],
	mouth_data: Array[Dictionary]
) -> void:
	# 1. Solve pure geometric default connections for the current junction layout
	var routing_res: Dictionary = LaneConnectorAlgo.compute_default_connections(leg_entries, mouth_data)
	var default_keys: Dictionary = routing_res.get("active_keys", {})
	var sharp_streams: Dictionary = routing_res.get("sharp_blocked_streams", {})

	var valid_keys: Dictionary = {}
	for conn in node.all_lane_connections:
		var f_pid: String = str(conn["from_port_id"])
		var f_lane: int = int(conn["from_lane"])
		var t_pid: String = str(conn["to_port_id"])
		var t_lane: int = int(conn["to_lane"])
		var ckey: String = LaneConnectorAlgo.make_connection_key(f_pid, f_lane, t_pid, t_lane)
		var skey: String = LaneConnectorAlgo.make_stream_key(f_pid, t_pid)
		valid_keys[ckey] = true

		var is_u_turn: bool = bool(conn.get("is_u_turn", false))
		var is_def: bool = default_keys.has(ckey) or bool(conn.get("is_default_u_turn", false))
		if is_u_turn and is_def:
			default_keys[ckey] = true
		var is_sharp: bool = false if is_u_turn else sharp_streams.has(skey)
		conn["is_default_active"] = is_def
		conn["is_sharp_blocked"] = is_sharp
		if is_def:
			node.default_lane_connections.append(conn)

	# 2. Stateless diff persistence: overlay surviving non-default overrides over the new default.
	var active_key_set: Dictionary = default_keys.duplicate()
	var cleaned_overrides: Dictionary = {}
	for k_item in node.manual_overrides.keys():
		var ckey: String = str(k_item)
		if not valid_keys.has(ckey):
			continue
		var want_active: bool = bool(node.manual_overrides[k_item])
		var is_def: bool = default_keys.has(ckey)
		if want_active == is_def:
			continue
		cleaned_overrides[ckey] = want_active
		if want_active:
			active_key_set[ckey] = true
		else:
			active_key_set.erase(ckey)

	node.manual_overrides = cleaned_overrides
	node.has_manual_overrides = not cleaned_overrides.is_empty()

	# 3. Finalize active connection list and count active lanes per anchor
	var in_active_counts: Dictionary = {}
	var out_active_counts: Dictionary = {}
	for conn in node.all_lane_connections:
		var f_pid: String = str(conn["from_port_id"])
		var f_lane: int = int(conn["from_lane"])
		var t_pid: String = str(conn["to_port_id"])
		var t_lane: int = int(conn["to_lane"])
		var ckey: String = LaneConnectorAlgo.make_connection_key(f_pid, f_lane, t_pid, t_lane)
		var is_act: bool = active_key_set.has(ckey)
		conn["is_active"] = is_act
		if is_act:
			node.active_lane_connections.append(conn)
			var ikey: String = "%s|%d" % [f_pid, f_lane]
			var okey: String = "%s|%d" % [t_pid, t_lane]
			in_active_counts[ikey] = int(in_active_counts.get(ikey, 0)) + 1
			out_active_counts[okey] = int(out_active_counts.get(okey, 0)) + 1

	# 4. Count orphaned Entry and Exit lane nodes on this junction
	var orphan_in: int = 0
	var orphan_out: int = 0
	for entry in leg_entries:
		var port: ConnectionPort = entry["port"]
		if port == null:
			continue
		for a_item in port.lane_anchors:
			var a_dict: Dictionary = a_item
			var lkey: String = "%s|%d" % [port.id, int(a_dict.get("lane_index", 0))]
			if bool(a_dict.get("is_incoming", false)):
				if int(in_active_counts.get(lkey, 0)) == 0:
					orphan_in += 1
			else:
				if int(out_active_counts.get(lkey, 0)) == 0:
					orphan_out += 1

	node.orphan_entry_count = orphan_in
	node.orphan_exit_count = orphan_out

	# 5. Precompute crossing/merge/diverge conflicts and reservation lookup tables
	var conflict_res: Dictionary = ConflictDetector.analyze_junction(node)
	node.lane_conflicts.clear()
	var raw_conflicts: Array = conflict_res.get("conflicts", [])
	for c_item in raw_conflicts:
		node.lane_conflicts.append(c_item)
	node.connector_conflicts = conflict_res.get("by_connector", {})
	node.connector_lengths = conflict_res.get("connector_lengths", {})

	# 6. Prune stale signs/connectors; exclude U-turns from topology signature so toggling them preserves custom light phases
	var sig_parts: PackedStringArray = PackedStringArray()
	for pid in node.get_effective_port_ids():
		sig_parts.append("P:" + pid)
	for conn in node.all_lane_connections:
		if bool(conn.get("is_u_turn", false)):
			continue
		sig_parts.append(LaneConnectorAlgo.make_connection_key(
			str(conn["from_port_id"]), int(conn["from_lane"]),
			str(conn["to_port_id"]), int(conn["to_lane"])
		))
	sig_parts.sort()
	var new_topo_sig: String = ";".join(sig_parts)
	var topo_changed: bool = (not node.control_topology_sig.is_empty()) and (node.control_topology_sig != new_topo_sig)
	node.control_topology_sig = new_topo_sig

	node.prune_control_config()
	if topo_changed and node.lights_enabled:
		node.reset_signals_to_default_preset()

static func _clip_polygons_to_mouths(
	polys: Array[PackedVector2Array],
	leg_entries: Array[Dictionary],
	mouth_data: Array[Dictionary]
) -> Array[PackedVector2Array]:
	if polys.is_empty() or leg_entries.size() != mouth_data.size():
		return polys

	var current: Array[PackedVector2Array] = []
	for p in polys:
		var cp: PackedVector2Array = p
		if Geometry2D.is_polygon_clockwise(cp):
			cp.reverse()
		current.append(cp)

	for i in range(leg_entries.size()):
		var m: Dictionary = mouth_data[i]
		var c_cut: Vector2 = m["c_cut"]
		var out_cut: Vector2 = m["out_cut"]
		var right_cut: Vector2 = m["right_cut"]
		var half_w: float = float(leg_entries[i]["half_w"]) + 0.08
		var depth_out: float = 0.85

		var cutter := PackedVector2Array([
			c_cut - right_cut * half_w,
			c_cut + right_cut * half_w,
			c_cut + right_cut * half_w + out_cut * depth_out,
			c_cut - right_cut * half_w + out_cut * depth_out
		])
		if Geometry2D.is_polygon_clockwise(cutter):
			cutter.reverse()

		var next_polys: Array[PackedVector2Array] = []
		for poly in current:
			var pieces: Array[PackedVector2Array] = Geometry2D.clip_polygons(poly, cutter)
			for piece in pieces:
				if piece.size() >= 3 and not Geometry2D.is_polygon_clockwise(piece):
					if absf(Geom2D.signed_area(piece)) > 0.05:
						next_polys.append(piece)

		if not next_polys.is_empty():
			current = next_polys

	var scored: Array[Dictionary] = []
	for p in current:
		var cleaned: PackedVector2Array = _simplify_collinear_polygon(Geom2D.clean_polygon(p, 0.04), 0.015)
		if cleaned.size() >= 3:
			scored.append({"poly": cleaned, "area": absf(Geom2D.signed_area(cleaned))})

	if scored.is_empty():
		return polys

	scored.sort_custom(Callable(JunctionSolver, "_cmp_poly_area_desc"))
	var out: Array[PackedVector2Array] = []
	for item in scored:
		out.append(item["poly"])
	return out

static func _simplify_collinear_polygon(poly: PackedVector2Array, perp_tol: float = 0.015) -> PackedVector2Array:
	var pts: Array[Vector2] = []
	for i in range(poly.size()):
		pts.append(poly[i])

	var changed: bool = true
	while changed and pts.size() > 3:
		changed = false
		var i: int = 0
		while i < pts.size() and pts.size() > 3:
			var n: int = pts.size()
			var a: Vector2 = pts[(i - 1 + n) % n]
			var b: Vector2 = pts[i]
			var c: Vector2 = pts[(i + 1) % n]
			var ac: Vector2 = c - a
			var ac_len_sq: float = ac.length_squared()
			if ac_len_sq < 0.0001:
				pts.remove_at(i)
				changed = true
				continue
			var proj: float = (b - a).dot(ac) / ac_len_sq
			if proj >= 0.0 and proj <= 1.0:
				var perp: float = absf(ac.cross(b - a)) / sqrt(ac_len_sq)
				if perp <= perp_tol:
					pts.remove_at(i)
					changed = true
					continue
			i += 1

	var out := PackedVector2Array()
	out.resize(pts.size())
	for k in range(pts.size()):
		out[k] = pts[k]
	return out

static func _untangle_shared_endpoint_curves(connections: Array[Dictionary]) -> void:
	var n: int = connections.size()
	if n < 2:
		return

	# Cache base tangents, handle lengths, deflection angles, and stream membership
	var meta: Array[Dictionary] = []
	meta.resize(n)
	var stream_indices: Dictionary = {} # stream_id -> Array[int]
	var by_origin: Dictionary = {}      # "from_port|from_lane" -> Array[int]
	var by_dest: Dictionary = {}        # "to_port|to_lane" -> Array[int]

	for i in range(n):
		var c: Dictionary = connections[i]
		var p0: Vector2 = c["p0"]
		var p1: Vector2 = c["p1"]
		var p2: Vector2 = c["p2"]
		var p3: Vector2 = c["p3"]
		var v0: Vector2 = p1 - p0
		var v3: Vector2 = p3 - p2
		var h0: float = v0.length()
		var h1: float = v3.length()
		var chord: Vector2 = p3 - p0
		var fallback_dir: Vector2 = chord.normalized() if chord.length_squared() > 0.000001 else Vector2.RIGHT
		var d0: Vector2 = (v0 / h0) if h0 > 0.0001 else fallback_dir
		var d3: Vector2 = (v3 / h1) if h1 > 0.0001 else fallback_dir
		var turn_deg: float = rad_to_deg(acos(clampf(d0.dot(d3), -1.0, 1.0)))
		var sid: int = int(c.get("stream_id", 0))

		meta[i] = {
			"sid": sid,
			"p0": p0,
			"p3": p3,
			"d0": d0,
			"d3": d3,
			"base_h0": h0,
			"base_h1": h1,
			"turn_deg": turn_deg,
			"is_hairpin": turn_deg > MAX_COMPATIBLE_TURN_DEG
		}

		if not stream_indices.has(sid):
			stream_indices[sid] = []
		var s_arr: Array = stream_indices[sid]
		s_arr.append(i)

		var okey: String = "%s|%d" % [str(c["from_port_id"]), int(c["from_lane"])]
		if not by_origin.has(okey):
			by_origin[okey] = []
		var o_arr: Array = by_origin[okey]
		o_arr.append(i)

		var dkey: String = "%s|%d" % [str(c["to_port_id"]), int(c["to_lane"])]
		if not by_dest.has(dkey):
			by_dest[dkey] = []
		var d_arr: Array = by_dest[dkey]
		d_arr.append(i)

	# Track uniform (h0_scale, h1_scale) per stream_id so multi-lane streams remain concentric
	var stream_scales: Dictionary = {} # sid -> Vector2(scale_h0, scale_h1)
	for sid_key in stream_indices.keys():
		stream_scales[int(sid_key)] = Vector2(1.0, 1.0)

	# Up to 2 passes to catch any secondary interaction after tightening a stream
	for _pass in range(2):
		var any_changed: bool = false

		# Pass A: Cross-stream DIVERGES (shared Entry lane)
		for group_item in by_origin.values():
			var group: Array = group_item
			var g_len: int = group.size()
			if g_len < 2:
				continue
			for a_k in range(g_len):
				var idx_a: int = int(group[a_k])
				for b_k in range(a_k + 1, g_len):
					var idx_b: int = int(group[b_k])
					if int(meta[idx_a]["sid"]) == int(meta[idx_b]["sid"]):
						continue
					if _resolve_shared_endpoint_pair(connections, meta, stream_indices, stream_scales, idx_a, idx_b, true):
						any_changed = true

		# Pass B: Cross-stream MERGES (shared Exit lane)
		for group_item in by_dest.values():
			var group: Array = group_item
			var g_len: int = group.size()
			if g_len < 2:
				continue
			for a_k in range(g_len):
				var idx_a: int = int(group[a_k])
				for b_k in range(a_k + 1, g_len):
					var idx_b: int = int(group[b_k])
					if int(meta[idx_a]["sid"]) == int(meta[idx_b]["sid"]):
						continue
					if _resolve_shared_endpoint_pair(connections, meta, stream_indices, stream_scales, idx_a, idx_b, false):
						any_changed = true

		if not any_changed:
			break

static func _resolve_shared_endpoint_pair(
	connections: Array[Dictionary],
	meta: Array[Dictionary],
	stream_indices: Dictionary,
	stream_scales: Dictionary,
	idx_a: int,
	idx_b: int,
	is_diverge: bool
) -> bool:
	var ma: Dictionary = meta[idx_a]
	var mb: Dictionary = meta[idx_b]
	var hair_a: bool = bool(ma["is_hairpin"])
	var hair_b: bool = bool(mb["is_hairpin"])
	if hair_a and hair_b:
		return false

	var ca: Dictionary = connections[idx_a]
	var cb: Dictionary = connections[idx_b]
	if bool(ca.get("is_u_turn", false)) or bool(cb.get("is_u_turn", false)):
		return false

	if _are_curves_opposite_sides(ca, cb, ma, is_diverge):
		return false

	var pts_a: PackedVector2Array = _sample_clustered_curve_2d(ca["p0"], ca["p1"], ca["p2"], ca["p3"])
	var pts_b: PackedVector2Array = _sample_clustered_curve_2d(cb["p0"], cb["p1"], cb["p2"], cb["p3"])
	if not _polylines_cross_interior(pts_a, pts_b, is_diverge):
		return false

	var try_order: Array[int] = []
	if hair_a:
		try_order = [idx_a]
	elif hair_b:
		try_order = [idx_b]
	elif float(ma["turn_deg"]) >= float(mb["turn_deg"]):
		try_order = [idx_a, idx_b]
	else:
		try_order = [idx_b, idx_a]

	var candidates: Array[Vector2] = [
		Vector2(0.86, 1.00),
		Vector2(0.74, 1.00),
		Vector2(0.62, 1.00),
		Vector2(0.52, 1.00),
		Vector2(0.45, 1.00),
		Vector2(0.56, 0.82),
		Vector2(0.48, 0.72),
		Vector2(0.45, 0.60)
	]

	for target_idx in try_order:
		var other_pts: PackedVector2Array = pts_b if target_idx == idx_a else pts_a
		var tm: Dictionary = meta[target_idx]
		var t_sid: int = int(tm["sid"])
		var cur_sc: Vector2 = stream_scales[t_sid]
		var base_h0: float = float(tm["base_h0"])
		var base_h1: float = float(tm["base_h1"])
		var p0: Vector2 = tm["p0"]
		var p3: Vector2 = tm["p3"]
		var d0: Vector2 = tm["d0"]
		var d3: Vector2 = tm["d3"]

		for cand in candidates:
			var sc0: float = maxf(0.42, cur_sc.x * (cand.x if is_diverge else cand.y))
			var sc1: float = maxf(0.42, cur_sc.y * (cand.y if is_diverge else cand.x))
			var test_p1: Vector2 = p0 + d0 * (base_h0 * sc0)
			var test_p2: Vector2 = p3 - d3 * (base_h1 * sc1)
			var test_pts: PackedVector2Array = _sample_clustered_curve_2d(p0, test_p1, test_p2, p3)
			if not _polylines_cross_interior(test_pts, other_pts, is_diverge):
				var final_sc0: float = maxf(0.42, sc0 * (0.94 if is_diverge else 1.0))
				var final_sc1: float = maxf(0.42, sc1 * (1.0 if is_diverge else 0.94))
				_apply_stream_handle_scales(connections, meta, stream_indices, stream_scales, t_sid, final_sc0, final_sc1)
				return true

	return false

static func _apply_stream_handle_scales(
	connections: Array[Dictionary],
	meta: Array[Dictionary],
	stream_indices: Dictionary,
	stream_scales: Dictionary,
	sid: int,
	new_sc0: float,
	new_sc1: float
) -> void:
	var cur: Vector2 = stream_scales[sid]
	var sc0: float = minf(cur.x, new_sc0)
	var sc1: float = minf(cur.y, new_sc1)
	stream_scales[sid] = Vector2(sc0, sc1)

	var idxs: Array = stream_indices[sid]
	for idx_item in idxs:
		var i: int = int(idx_item)
		var m: Dictionary = meta[i]
		var c: Dictionary = connections[i]
		c["p1"] = m["p0"] + m["d0"] * (float(m["base_h0"]) * sc0)
		c["p2"] = m["p3"] - m["d3"] * (float(m["base_h1"]) * sc1)

static func _are_curves_opposite_sides(
	ca: Dictionary,
	cb: Dictionary,
	ma: Dictionary,
	is_diverge: bool
) -> bool:
	if is_diverge:
		var origin: Vector2 = ca["p0"]
		var n: Vector2 = Geom2D.right_normal(ma["d0"])
		var a2: float = (ca["p2"] - origin).dot(n)
		var a3: float = (ca["p3"] - origin).dot(n)
		var b2: float = (cb["p2"] - origin).dot(n)
		var b3: float = (cb["p3"] - origin).dot(n)
		if minf(a2, a3) >= -0.002 and maxf(b2, b3) <= 0.002:
			return true
		if maxf(a2, a3) <= 0.002 and minf(b2, b3) >= -0.002:
			return true
		return false

	var dest: Vector2 = ca["p3"]
	var n_m: Vector2 = Geom2D.right_normal(ma["d3"])
	var a0: float = (ca["p0"] - dest).dot(n_m)
	var a1: float = (ca["p1"] - dest).dot(n_m)
	var b0: float = (cb["p0"] - dest).dot(n_m)
	var b1: float = (cb["p1"] - dest).dot(n_m)
	if minf(a0, a1) >= -0.002 and maxf(b0, b1) <= 0.002:
		return true
	if maxf(a0, a1) <= 0.002 and minf(b0, b1) >= -0.002:
		return true
	return false

static func _sample_clustered_curve_2d(p0: Vector2, p1: Vector2, p2: Vector2, p3: Vector2) -> PackedVector2Array:
	const TS: Array[float] = [0.0, 0.02, 0.06, 0.12, 0.22, 0.35, 0.50, 0.65, 0.78, 0.88, 0.94, 0.98, 1.0]
	var pts := PackedVector2Array()
	pts.resize(TS.size())
	for k in range(TS.size()):
		var t: float = TS[k]
		var u: float = 1.0 - t
		pts[k] = (u * u * u) * p0 + (3.0 * u * u * t) * p1 + (3.0 * u * t * t) * p2 + (t * t * t) * p3
	return pts

static func _polylines_cross_interior(
	pts_a: PackedVector2Array,
	pts_b: PackedVector2Array,
	is_diverge: bool
) -> bool:
	var segs: int = pts_a.size() - 1
	var last_seg: int = segs - 1
	for ka in range(segs):
		var a0: Vector2 = pts_a[ka]
		var a1: Vector2 = pts_a[ka + 1]
		var min_ax: float = minf(a0.x, a1.x)
		var max_ax: float = maxf(a0.x, a1.x)
		var min_ay: float = minf(a0.y, a1.y)
		var max_ay: float = maxf(a0.y, a1.y)
		for kb in range(segs):
			# Skip the shared endpoint segment pair itself
			if is_diverge and ka == 0 and kb == 0:
				continue
			if (not is_diverge) and ka == last_seg and kb == last_seg:
				continue

			var b0: Vector2 = pts_b[kb]
			var b1: Vector2 = pts_b[kb + 1]
			if max_ax < minf(b0.x, b1.x) or maxf(b0.x, b1.x) < min_ax \
					or max_ay < minf(b0.y, b1.y) or maxf(b0.y, b1.y) < min_ay:
				continue

			var r: Vector2 = a1 - a0
			var s: Vector2 = b1 - b0
			var denom: float = r.cross(s)
			if absf(denom) < 0.000001:
				continue
			var qp: Vector2 = b0 - a0
			var u: float = qp.cross(s) / denom
			var v: float = qp.cross(r) / denom
			if u >= -0.001 and u <= 1.001 and v >= -0.001 and v <= 1.001:
				# Ignore grazing right at the shared endpoint vertex
				if is_diverge and ((ka == 0 and u < 0.05) or (kb == 0 and v < 0.05)):
					continue
				if (not is_diverge) and ((ka == last_seg and u > 0.95) or (kb == last_seg and v > 0.95)):
					continue
				return true
	return false
