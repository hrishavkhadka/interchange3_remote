class_name JunctionSolver
extends RefCounted

const MAX_CUTBACK_METERS: float = 44.0
const MAX_SHARED_SEGMENT_CUT_RATIO: float = 0.48
const MIN_REMAINING_SEGMENT_BODY: float = 3.0
const ACUTE_GAP_DEG: float = 24.0
const OPPOSING_MIN_DEG: float = 158.0
const COLLINEAR_MIN_DEG: float = 165.0
const COLLINEAR_MAX_DEG: float = 195.0
const CONTINUATION_MIN_DEG: float = 170.0
const PARALLEL_TIE_DEG: float = 8.0

static func solve_junction(node: JunctionNode, graph: RoadGraph) -> void:
	if node == null or graph == null:
		return

	node.boundary_poly = PackedVector2Array()
	node.corner_records.clear()
	node.is_degenerate = false

	# Collect valid attached ports, outward frames, and lane flow metadata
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
		port.cutback_dist = 0.0
		port.t_cut = t_end_raw
		port.lane_anchors.clear()

		var in_lane_pts: Array[Vector2] = []
		var out_lane_pts: Array[Vector2] = []
		for lane in seg.road_type.lanes:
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
			"dir_angle": fposmod(atan2(out_2d.y, out_2d.x), TAU)
		})

	var n_legs: int = leg_entries.size()
	if n_legs == 0:
		node.kind = JunctionNode.NodeKind.ORPHAN
		return

	if n_legs == 1:
		node.kind = JunctionNode.NodeKind.ENDPOINT
		var only_entry: Dictionary = leg_entries[0]
		_apply_port_cutback(only_entry["port"], only_entry["seg"], 0.0)
		return

	# Classify degree-2 nodes: seamless CONTINUATION vs. TRANSITION polygon
	if n_legs == 2:
		var e0: Dictionary = leg_entries[0]
		var e1: Dictionary = leg_entries[1]
		var s0: RoadSegment = e0["seg"]
		var s1: RoadSegment = e1["seg"]
		var p0_2d: Vector2 = e0["pos_2d"]
		var p1_2d: Vector2 = e1["pos_2d"]
		var d0: Vector2 = e0["out_dir"]
		var d1: Vector2 = e1["out_dir"]
		var same_pattern: bool = (s0.road_type.pattern == s1.road_type.pattern)
		var aligned_pos: bool = (p0_2d.distance_to(p1_2d) <= 0.05)
		var angle_between_deg: float = rad_to_deg(acos(clampf(d0.dot(d1), -1.0, 1.0)))
		if same_pattern and aligned_pos and angle_between_deg >= CONTINUATION_MIN_DEG:
			node.kind = JunctionNode.NodeKind.CONTINUATION
			_apply_port_cutback(e0["port"], s0, 0.0)
			_apply_port_cutback(e1["port"], s1, 0.0)
			return
		node.kind = JunctionNode.NodeKind.TRANSITION
	else:
		node.kind = JunctionNode.NodeKind.JUNCTION

	# Step 1: Sort ports clockwise by outward heading (with parallel lateral tie-breaker)
	leg_entries.sort_custom(Callable(JunctionSolver, "_sort_legs_cw"))

	# Step 2: Initialize far-end-aware cutback bounds per leg
	var cutbacks: PackedFloat32Array = PackedFloat32Array()
	cutbacks.resize(n_legs)
	var max_cutbacks: PackedFloat32Array = PackedFloat32Array()
	max_cutbacks.resize(n_legs)

	for i in range(n_legs):
		var seg_i: RoadSegment = leg_entries[i]["seg"]
		var port_i: ConnectionPort = leg_entries[i]["port"]
		max_cutbacks[i] = _compute_leg_max_cutback(seg_i, port_i, graph)
		cutbacks[i] = minf(1.0, max_cutbacks[i])

	var acute_rad: float = deg_to_rad(ACUTE_GAP_DEG)
	var opposing_rad: float = deg_to_rad(OPPOSING_MIN_DEG)

	# Step 2A: All-pairs traffic-compatible & parallel-taper cutbacks
	for i in range(n_legs):
		for j in range(i + 1, n_legs):
			var a: Dictionary = leg_entries[i]
			var b: Dictionary = leg_entries[j]
			var out_a: Vector2 = a["out_dir"]
			var out_b: Vector2 = b["out_dir"]
			var ang_ij: float = acos(clampf(out_a.dot(out_b), -1.0, 1.0))
			var compatible: bool = _legs_have_compatible_flow(a, b)

			if ang_ij >= opposing_rad:
				if compatible:
					var lat_shift: float = _max_compatible_lateral_shift(a, b)
					var half_diff: float = absf(float(a["half_w"]) - float(b["half_w"]))
					var effective_shift: float = maxf(lat_shift, half_diff)
					if effective_shift > 0.25 or n_legs == 2:
						var req_total: float = clampf(maxf(4.0, 1.45 * effective_shift), 4.0, 22.0)
						var share_a: float = minf(req_total * 0.5, max_cutbacks[i])
						var share_b: float = minf(req_total * 0.5, max_cutbacks[j])
						var deficit_a: float = req_total * 0.5 - share_a
						var deficit_b: float = req_total * 0.5 - share_b
						share_b = minf(share_b + deficit_a, max_cutbacks[j])
						share_a = minf(share_a + deficit_b, max_cutbacks[i])
						cutbacks[i] = maxf(cutbacks[i], share_a)
						cutbacks[j] = maxf(cutbacks[j], share_b)
			elif ang_ij <= acute_rad:
				var seg_a: RoadSegment = a["seg"]
				var seg_b: RoadSegment = b["seg"]
				var port_a: ConnectionPort = a["port"]
				var port_b: ConnectionPort = b["port"]
				var right_a: Vector2 = a["right_dir"]
				var lat_dist: float = absf((b["pos_2d"] - a["pos_2d"]).dot(right_a))
				if lat_dist < (float(a["half_w"]) + float(b["half_w"]) + 0.15):
					var max_acute: float = minf(minf(max_cutbacks[i], max_cutbacks[j]), 2.0 * maxf(seg_a.road_type.total_width, seg_b.road_type.total_width))
					var gore_dist: float = _compute_acute_gore_cutback(seg_a, port_a, seg_b, port_b, right_a, max_acute)
					cutbacks[i] = maxf(cutbacks[i], gore_dist)
					cutbacks[j] = maxf(cutbacks[j], gore_dist)
			else:
				if compatible:
					var max_reach: float = maxf(float(a["half_w"]) + float(b["half_w"]) + 14.0, 28.0)
					var lane_setback: float = clampf(2.2 * sin(ang_ij * 0.5), 1.5, 3.0)
					var req_pair: Vector2 = _compatible_lane_intersection_cutbacks(a, b, max_reach, lane_setback)
					if req_pair.x > 0.0:
						cutbacks[i] = maxf(cutbacks[i], minf(req_pair.x, max_cutbacks[i]))
					if req_pair.y > 0.0:
						cutbacks[j] = maxf(cutbacks[j], minf(req_pair.y, max_cutbacks[j]))

	# Step 2B: Adjacent clockwise curb-line intersections
	var pair_meta: Array[Dictionary] = []
	for i in range(n_legs):
		var j: int = (i + 1) % n_legs
		var a: Dictionary = leg_entries[i]
		var b: Dictionary = leg_entries[j]

		var ang_a: float = float(a["dir_angle"])
		var ang_b: float = float(b["dir_angle"])
		var gap: float = fposmod(ang_b - ang_a, TAU)
		if n_legs == 2 and gap < 0.001:
			gap = PI

		var r0_a: Vector2 = a["r0"]
		var l0_b: Vector2 = b["l0"]
		var out_a: Vector2 = a["out_dir"]
		var out_b: Vector2 = b["out_dir"]
		var compatible: bool = _legs_have_compatible_flow(a, b)
		var ctype: String = "DIRECT_SPAN"

		if gap >= deg_to_rad(COLLINEAR_MAX_DEG):
			ctype = "OUTER_BEND"
		elif gap >= deg_to_rad(COLLINEAR_MIN_DEG):
			ctype = "OUTER_SPAN"
		elif gap <= acute_rad:
			ctype = "GORE_SEAM"
		else:
			var ix: Dictionary = Geom2D.line_line_intersect(r0_a, out_a, l0_b, out_b)
			if bool(ix.get("hit", false)):
				var u: float = float(ix.get("u", -999.0))
				var v: float = float(ix.get("v", -999.0))
				var max_reach: float = maxf(float(a["half_w"]) + float(b["half_w"]) + 16.0, 32.0)
				var fillet_r: float = clampf(2.6 * sin(gap * 0.5), 1.4, 3.6) if compatible else 0.75
				if u > 0.0 and u <= MAX_CUTBACK_METERS and v > -max_reach and v <= MAX_CUTBACK_METERS:
					cutbacks[i] = maxf(cutbacks[i], minf(u + fillet_r, max_cutbacks[i]))
				if v > 0.0 and v <= MAX_CUTBACK_METERS and u > -max_reach and u <= MAX_CUTBACK_METERS:
					cutbacks[j] = maxf(cutbacks[j], minf(v + fillet_r, max_cutbacks[j]))
				ctype = "FILLET_CORNER" if compatible else "DIRECT_SPAN"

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

	# Step 3: Iterative clearance + Forward-Facing Corner Invariant (rebalances ALL legs!)
	var mouth_data: Array[Dictionary] = _evaluate_all_mouths(leg_entries, cutbacks)
	for _iter in range(16):
		var adjusted: bool = false

		# 3A: Push any leg whose mouth is overhung by an adjacent leg's pushed-out mouth
		if _enforce_forward_facing_corners(mouth_data, pair_meta, cutbacks, max_cutbacks):
			adjusted = true

		# 3B: Physical ribbon/mouth non-overlap clearance
		for a_idx in range(n_legs):
			for b_idx in range(a_idx + 1, n_legs):
				if _do_mouths_or_ribbons_collide(leg_entries, mouth_data, cutbacks, a_idx, b_idx):
					var can_a: bool = cutbacks[a_idx] + 0.01 < max_cutbacks[a_idx]
					var can_b: bool = cutbacks[b_idx] + 0.01 < max_cutbacks[b_idx]
					# Avoid pushing one leg wildly further than a capped neighbor on sharp 2-leg bends
					var imbalance_limit: float = 4.0 if n_legs == 2 else 16.0
					if can_a and (not can_b and cutbacks[a_idx] - cutbacks[b_idx] < imbalance_limit or can_b and cutbacks[a_idx] <= cutbacks[b_idx] + 2.0):
						cutbacks[a_idx] = minf(cutbacks[a_idx] + 1.0, max_cutbacks[a_idx])
						adjusted = true
					if can_b and (not can_a and cutbacks[b_idx] - cutbacks[a_idx] < imbalance_limit or can_a and cutbacks[b_idx] <= cutbacks[a_idx] + 2.0):
						cutbacks[b_idx] = minf(cutbacks[b_idx] + 1.0, max_cutbacks[b_idx])
						adjusted = true

		if not adjusted:
			break
		mouth_data = _evaluate_all_mouths(leg_entries, cutbacks)

	# Step 4: Assemble boundary polygon with smooth fillets & restored natural outer bend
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
		print("[WARN] Junction ", node.id, " has <3 boundary vertices")
		return

	var has_cross: bool = Geom2D.has_self_intersection(clean_poly)
	var tris: PackedInt32Array = Geometry2D.triangulate_polygon(clean_poly)
	if has_cross or tris.is_empty():
		node.is_degenerate = true
		node.boundary_poly = Geometry2D.convex_hull(clean_poly)
		print("[WARN] Junction ", node.id, " degenerate/self-intersecting polygon; using red convex-hull fallback")
	else:
		node.is_degenerate = false
		node.boundary_poly = clean_poly

static func _compute_leg_max_cutback(seg: RoadSegment, port: ConnectionPort, graph: RoadGraph) -> float:
	var seg_len: float = seg.get_length()
	if seg_len <= MIN_REMAINING_SEGMENT_BODY:
		return 0.0

	var other_pid: String = seg.end_port_id if port.is_start else seg.start_port_id
	var other_port: ConnectionPort = graph.ports.get(other_pid)
	var other_node: JunctionNode = graph.nodes.get(other_port.node_id) if other_port != null else null

	# If the far end is a free endpoint or seamless continuation, use full segment length minus a small body
	if other_node == null or other_node.port_ids.size() <= 1 or other_node.kind == JunctionNode.NodeKind.CONTINUATION:
		return minf(MAX_CUTBACK_METERS, maxf(0.0, seg_len - MIN_REMAINING_SEGMENT_BODY))

	# Far end is another junction/transition: respect its existing cutback or split budget cleanly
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
	var acute_rad: float = deg_to_rad(ACUTE_GAP_DEG)
	var col_min_rad: float = deg_to_rad(COLLINEAR_MIN_DEG)

	for i in range(n_legs):
		var j: int = (i + 1) % n_legs
		var pm: Dictionary = pair_meta[i]
		var gap_rad: float = float(pm.get("gap_rad", PI * 0.5))
		if gap_rad <= acute_rad or gap_rad >= col_min_rad:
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
		var min_arm: float = 1.6 if compatible else 0.75

		# If Leg B's mouth is behind/overhung by Leg A's mouth (v_in < min_arm), push Leg B outward
		if v_in < min_arm and cutbacks[j] + 0.02 < max_cutbacks[j]:
			var step_b: float = minf(min_arm - v_in, 4.5)
			cutbacks[j] = minf(cutbacks[j] + step_b, max_cutbacks[j])
			changed = true

		# If Leg A's mouth is behind/overhung by Leg B's mouth (u_in < min_arm), push Leg A outward
		if u_in < min_arm and cutbacks[i] + 0.02 < max_cutbacks[i]:
			var step_a: float = minf(min_arm - u_in, 4.5)
			cutbacks[i] = minf(cutbacks[i] + step_a, max_cutbacks[i])
			changed = true

	return changed

static func _legs_have_compatible_flow(a: Dictionary, b: Dictionary) -> bool:
	var a_in: Array = a["in_lane_pts"]
	var a_out: Array = a["out_lane_pts"]
	var b_in: Array = b["in_lane_pts"]
	var b_out: Array = b["out_lane_pts"]
	return (not a_in.is_empty() and not b_out.is_empty()) or (not b_in.is_empty() and not a_out.is_empty())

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
		var m_info: Dictionary = _apply_port_cutback(entry["port"], entry["seg"], cutbacks[i])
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

	var seg_a: RoadSegment = leg_entries[idx_a]["seg"]
	var port_a: ConnectionPort = leg_entries[idx_a]["port"]
	var seg_b: RoadSegment = leg_entries[idx_b]["seg"]
	var port_b: ConnectionPort = leg_entries[idx_b]["port"]

	var stub_a: Dictionary = _sample_curb_pair(seg_a, port_a, cutbacks[idx_a] + 2.5)
	var stub_b: Dictionary = _sample_curb_pair(seg_b, port_b, cutbacks[idx_b] + 2.5)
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
		"l_pt": c2 - r2 * hw,
		"r_pt": c2 + r2 * hw
	}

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
	var acute_rad: float = deg_to_rad(ACUTE_GAP_DEG)

	for i in range(n_legs):
		var j: int = (i + 1) % n_legs
		var ma: Dictionary = mouth_data[i]
		var mb: Dictionary = mouth_data[j]
		var pm: Dictionary = pair_meta[i]

		var l_a: Vector2 = ma["l_cut"]
		var r_a: Vector2 = ma["r_cut"]
		var in_a: Vector2 = -ma["out_cut"]
		var l_b: Vector2 = mb["l_cut"]
		var in_b: Vector2 = -mb["out_cut"]
		var span_dist: float = r_a.distance_to(l_b)
		var gap_rad: float = float(pm.get("gap_rad", PI * 0.5))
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
				# Nearly collinear opposing span (T-junction back or parallel ramp taper)
				var chord_dir: Vector2 = (l_b - r_a) / span_dist
				var proj_a: float = in_a.dot(chord_dir)
				var proj_b: float = in_b.dot(-chord_dir)
				if proj_a > 0.2 and proj_b > 0.2:
					var h_taper: float = clampf(span_dist * 0.36, 0.6, 7.5)
					_append_cubic_bridge_2d(raw_poly, r_a, r_a + in_a * h_taper, l_b + in_b * h_taper, l_b, 6)
				rec["corner_type"] = "OUTER_SPAN"
			elif gap_rad > col_max_rad:
				# Reflex outer bend (e.g. outside of sharp 2-leg bend): follow natural outer curb apex smoothly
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
			elif gap_rad <= acute_rad and not compatible:
				rec["corner_type"] = "GORE_SEAM"
			else:
				# Standard / inner corner: tangent-matched fillet toward the final-mouth inward curb apex
				var ix: Dictionary = Geom2D.line_line_intersect(r_a, in_a, l_b, in_b)
				var used_corner_arc: bool = false
				var max_arm: float = maxf(span_dist * 1.15, 14.0)
				if bool(ix.get("hit", false)):
					var u_in: float = float(ix.get("u", -1.0))
					var v_in: float = float(ix.get("v", -1.0))
					if u_in > 0.05 and v_in > 0.05 and u_in <= max_arm and v_in <= max_arm:
						var apex: Vector2 = ix.get("point", Vector2.ZERO)
						var pull: float = 0.58 if compatible else 0.35
						var c_p1: Vector2 = r_a + in_a * (u_in * pull)
						var c_p2: Vector2 = l_b + in_b * (v_in * pull)
						_append_cubic_bridge_2d(raw_poly, r_a, c_p1, c_p2, l_b, 6)
						rec["has_apex"] = true
						rec["apex"] = apex
						rec["corner_type"] = "FILLET_CORNER"
						used_corner_arc = true

				if not used_corner_arc:
					var chord_dir: Vector2 = (l_b - r_a) / span_dist
					var proj_a: float = in_a.dot(chord_dir)
					var proj_b: float = in_b.dot(-chord_dir)
					if proj_a > 0.15 and proj_b > 0.15:
						var h_len: float = minf(span_dist * 0.32, 6.0)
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

	var c_cut_3: Vector3 = Bezier4.eval_point(seg.p0, seg.p1, seg.p2, seg.p3, t_cut)
	var tan_3: Vector3 = Bezier4.eval_unit_tangent(seg.p0, seg.p1, seg.p2, seg.p3, t_cut)
	var out_cut: Vector2 = Geom2D.xz(tan_3)
	if not port.is_start:
		out_cut = -out_cut
	out_cut = out_cut.normalized() if out_cut.length_squared() > 0.000001 else port.out_dir
	var right_cut: Vector2 = Geom2D.right_normal(out_cut)
	var c_cut_2: Vector2 = Geom2D.xz(c_cut_3)
	var half_w: float = seg.road_type.total_width * 0.5

	port.lane_anchors.clear()
	for lane in seg.road_type.lanes:
		var lat_in_port: float = lane.lateral_offset if port.is_start else -lane.lateral_offset
		var lane_pos_2d: Vector2 = c_cut_2 + right_cut * lat_in_port
		var is_fwd: bool = (lane.direction == LaneDef.Direction.FORWARD)
		var is_incoming: bool = (not is_fwd) if port.is_start else is_fwd
		var travel_dir: Vector2 = -out_cut if is_incoming else out_cut
		port.lane_anchors.append({
			"lane_index": lane.index,
			"pos": lane_pos_2d,
			"dir": travel_dir,
			"is_incoming": is_incoming
		})

	return {
		"c_cut": c_cut_2,
		"out_cut": out_cut,
		"right_cut": right_cut,
		"l_cut": c_cut_2 - right_cut * half_w,
		"r_cut": c_cut_2 + right_cut * half_w
	}

static func _compute_acute_gore_cutback(
	seg_a: RoadSegment,
	port_a: ConnectionPort,
	seg_b: RoadSegment,
	port_b: ConnectionPort,
	ref_right_a: Vector2,
	max_dist: float
) -> float:
	var limit: float = max_dist
	var s: float = 0.5
	while s <= limit:
		var ca: Dictionary = _sample_curb_pair(seg_a, port_a, s)
		var cb: Dictionary = _sample_curb_pair(seg_b, port_b, s)
		var r_pt_a: Vector2 = ca["r_pt"]
		var l_pt_b: Vector2 = cb["l_pt"]
		if (l_pt_b - r_pt_a).dot(ref_right_a) >= 0.25:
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

static func _sort_legs_cw(a: Dictionary, b: Dictionary) -> bool:
	var ang_a: float = float(a.get("dir_angle", 0.0))
	var ang_b: float = float(b.get("dir_angle", 0.0))
	var diff: float = absf(wrapf(ang_a - ang_b, -PI, PI))
	if diff <= deg_to_rad(PARALLEL_TIE_DEG):
		var dir_a: Vector2 = a.get("out_dir", Vector2.RIGHT)
		var dir_b: Vector2 = b.get("out_dir", Vector2.RIGHT)
		var avg_dir: Vector2 = (dir_a + dir_b).normalized()
		var avg_right: Vector2 = Geom2D.right_normal(avg_dir)
		var pos_a: Vector2 = a.get("pos_2d", Vector2.ZERO)
		var pos_b: Vector2 = b.get("pos_2d", Vector2.ZERO)
		return pos_a.dot(avg_right) < pos_b.dot(avg_right)
	return ang_a < ang_b
