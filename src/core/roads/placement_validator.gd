class_name PlacementValidator
extends RefCounted

# Pure RefCounted build/edit validator shared across Build, Upgrade, LaneDrag,
# and future Roundabouts, Elevation (Phase 8A), MoveIt (Phase 8B), and Levels (Phase 9).

class Config extends RefCounted:
	# Hard pre-solve floor lets short connectors reach Stage 2 where spillover / compound
	# fusion decides if the stub is cleanly swallowed or stuck in the <10m dead zone.
	var pre_solve_min_length_m: float = 3.5
	var min_visible_body_m: float = 10.0
	var max_segment_length_m: float = 600.0

	# Curvature checked on the INSIDE of each curve bend:
	# - innermost drivable lane radius >= min_inner_lane_radius_m
	# - innermost outer curb/edge radius >= min_inner_edge_radius_m
	var min_inner_lane_radius_m: float = 5.0
	var min_inner_edge_radius_m: float = 1.5

	# Junction angle limit for non-offset ports sharing an anchor.
	var min_junction_angle_deg: float = 20.0

	# Clearances for non-connecting overlaps.
	var body_overlap_clearance_m: float = 0.35
	var junction_overlap_tol_sq_m: float = 0.25

	# Phase 8A elevation hook (no-op while Y is flat; overpasses pass when |dY| >= threshold).
	var min_vertical_clearance_m: float = 5.0

	# Phase 9 level editor hook: Array of {"poly": PackedVector2Array, "reason": String}
	var no_build_zones: Array[Dictionary] = []
	

static func ok_result() -> Dictionary:
	return {
		"ok": true,
		"code": "OK",
		"reason": "",
		"world_pos": Vector3.ZERO,
		"issues": [] as Array[Dictionary]
	}

# Stage 1: Fast pre-solve validation of a cubic Bezier draft before cloning/solving.
static func validate_draft_geometry(
	p0: Vector3,
	p1: Vector3,
	p2: Vector3,
	p3: Vector3,
	road_type: RoadType,
	start_node_id: String = "",
	end_node_id: String = "",
	cfg: Config = null
) -> Dictionary:
	var c: Config = cfg if cfg != null else Config.new()
	var issues: Array[Dictionary] = []

	if not start_node_id.is_empty() and start_node_id == end_node_id:
		_add_issue(issues, "SELF_LOOP", "Cannot connect a node to itself", p0)
		return _build_result(issues)

	var lut: ArcLengthLUT = ArcLengthLUT.new()
	lut.build(p0, p1, p2, p3, 64)
	var total_len: float = lut.total_length
	var mid_pt: Vector3 = Bezier4.eval_point(p0, p1, p2, p3, 0.5)

	if total_len < c.pre_solve_min_length_m:
		_add_issue(
			issues,
			"TOO_SHORT",
			"Segment too short (%.1fm < %.1fm)" % [total_len, c.pre_solve_min_length_m],
			mid_pt
		)
		return _build_result(issues)

	if total_len > c.max_segment_length_m:
		_add_issue(
			issues,
			"TOO_LONG",
			"Segment too long (%.1fm > %.0fm)" % [total_len, c.max_segment_length_m],
			mid_pt
		)

	# Adaptive centerline samples for self-intersection, cusp, and no-build checks.
	var samples: int = clampi(int(ceil(total_len / 4.0)), 24, 64)
	var pts3: PackedVector3Array = Bezier4.sample_points(p0, p1, p2, p3, samples)
	var chord_xz: float = Geom2D.xz(p3 - p0).length()

	# Curvature & cusp check evaluated on the actual INSIDE lane and INSIDE outer edge.
	var curve_issue: Dictionary = _check_inner_curvature_and_cusps(p0, p1, p2, p3, road_type, chord_xz, samples, c)
	if not curve_issue.is_empty():
		issues.append(curve_issue)

	# Centerline self-intersection check.
	var self_hit: Dictionary = _check_polyline_self_intersection(pts3)
	if bool(self_hit.get("hit", false)):
		_add_issue(
			issues,
			"CURVE_SELF_INTERSECT",
			"Road curve crosses itself",
			self_hit.get("pos", mid_pt) as Vector3
		)

	# Optional Phase 9 no-build exclusion zones.
	if not c.no_build_zones.is_empty():
		var half_w: float = (road_type.total_width * 0.5) if road_type != null else 3.5
		var zone_hit: Dictionary = _check_no_build_zones(pts3, half_w, c.no_build_zones)
		if not zone_hit.is_empty():
			issues.append(zone_hit)

	return _build_result(issues)

# Stage 2: Post-solve checks on an already-solved preview graph (zero extra solver calls).
# Pass orig_graph so pre-existing untouched short stubs are not falsely blamed.
static func validate_preview_placement(
	pgraph: RoadGraph,
	preview_seg_id: String,
	affected_node_ids: Array[String],
	extra_seg_ids: Array[String] = [],
	cfg: Config = null,
	orig_graph: RoadGraph = null
) -> Dictionary:
	var c: Config = cfg if cfg != null else Config.new()
	var issues: Array[Dictionary] = []

	if pgraph == null:
		_add_issue(issues, "MISSING_GRAPH", "Preview graph missing", Vector3.ZERO)
		return _build_result(issues)

	var pseg: RoadSegment = pgraph.segments.get(preview_seg_id)
	if pseg == null or pseg.road_type == null:
		_add_issue(issues, "MISSING_SEGMENT", "Preview segment missing", Vector3.ZERO)
		return _build_result(issues)

	# 1. Dead-zone 10m minimum visible body rule (allows cleanly swallowed compound/spillover stubs).
	_check_min_body_rule(pgraph, pseg, extra_seg_ids, affected_node_ids, orig_graph, c, issues)

	# 2. Sharp junction angles on new segment endpoints (parallel flush siblings exempted).
	_check_endpoint_sharp_angles(pgraph, pseg, c, issues)

	# 3. Newly formed / affected junction degeneracy check.
	var active_affected: Array[JunctionNode] = []
	for nid in affected_node_ids:
		var node: JunctionNode = pgraph.nodes.get(nid)
		if node == null or node.is_swallowed_by_junction or node.is_compound_secondary():
			continue
		if node.kind != JunctionNode.NodeKind.JUNCTION and node.kind != JunctionNode.NodeKind.TRANSITION:
			continue
		if node.is_degenerate:
			_add_issue(
				issues,
				"JUNCTION_DEGENERATE",
				"Junction geometry invalid (%s)" % node.id,
				node.anchor_pos
			)
		active_affected.append(node)

	# 4. Junction-on-junction footprint overlap (includes curved flares & 3-node compound limit).
	_check_junction_overlaps(pgraph, active_affected, c, issues)

	# 5. New segment body vs other visible road bodies.
	if not pseg.is_swallowed_by_junction and pseg.t_cut_end > pseg.t_cut_start + 0.001:
		_check_segment_vs_roads(pgraph, pseg, c, issues)

	# 6. Newly formed / reshaped junction curves vs unrelated visible roads.
	_check_junctions_vs_roads(pgraph, active_affected, c, issues)

	return _build_result(issues)

# Combined helper for Upgrade / LaneDrag edit previews.
static func validate_segment_edit(
	orig_graph: RoadGraph,
	preview_graph: RoadGraph,
	edited_seg_id: String,
	affected_node_ids: Array[String],
	cfg: Config = null
) -> Dictionary:
	var c: Config = cfg if cfg != null else Config.new()
	var issues: Array[Dictionary] = []
	if preview_graph == null:
		_add_issue(issues, "MISSING_GRAPH", "Preview graph missing", Vector3.ZERO)
		return _build_result(issues)

	var eseg: RoadSegment = preview_graph.segments.get(edited_seg_id)
	if eseg == null or eseg.road_type == null:
		_add_issue(issues, "MISSING_SEGMENT", "Edited segment missing", Vector3.ZERO)
		return _build_result(issues)

	var draft_res: Dictionary = validate_draft_geometry(
		eseg.p0, eseg.p1, eseg.p2, eseg.p3, eseg.road_type, "", "", c
	)
	if not bool(draft_res.get("ok", true)):
		var d_issues: Array = draft_res.get("issues", [])
		for di_item in d_issues:
			issues.append(di_item as Dictionary)

	var post_res: Dictionary = validate_preview_placement(
		preview_graph, edited_seg_id, affected_node_ids, [] as Array[String], c, orig_graph
	)
	if not bool(post_res.get("ok", true)):
		var p_issues: Array = post_res.get("issues", [])
		for pi_item in p_issues:
			issues.append(pi_item as Dictionary)

	return _build_result(issues)

# ------------------------------------------------------------------
# Stage 1 Helpers
# ------------------------------------------------------------------

static func _check_inner_curvature_and_cusps(
	p0: Vector3,
	p1: Vector3,
	p2: Vector3,
	p3: Vector3,
	road_type: RoadType,
	chord_xz: float,
	samples: int,
	cfg: Config
) -> Dictionary:
	var half_w: float = (road_type.total_width * 0.5) if road_type != null else 3.5
	var max_right_drivable: float = 0.0
	var min_left_drivable: float = 0.0
	var found_drivable: bool = false
	if road_type != null:
		for lane in road_type.lanes:
			if not lane.is_drivable():
				continue
			if not found_drivable:
				max_right_drivable = lane.lateral_offset
				min_left_drivable = lane.lateral_offset
				found_drivable = true
			else:
				max_right_drivable = maxf(max_right_drivable, lane.lateral_offset)
				min_left_drivable = minf(min_left_drivable, lane.lateral_offset)

	var cusp_speed_floor: float = 0.05 * maxf(chord_xz, 1.0)
	var worst_deficit: float = -1.0
	var worst_issue: Dictionary = {}

	for i in range(samples + 1):
		var t: float = float(i) / float(samples)
		var d1_3: Vector3 = _eval_d1(p0, p1, p2, p3, t)
		var d2_3: Vector3 = _eval_d2(p0, p1, p2, p3, t)
		var d1: Vector2 = Geom2D.xz(d1_3)
		var d2: Vector2 = Geom2D.xz(d2_3)
		var speed: float = d1.length()
		if speed < cusp_speed_floor:
			return {
				"code": "CURVE_SELF_INTERSECT",
				"reason": "Road curve pinches or reverses onto itself",
				"world_pos": Bezier4.eval_point(p0, p1, p2, p3, t)
			}

		var signed_cross: float = d1.x * d2.y - d1.y * d2.x
		var abs_cross: float = absf(signed_cross)
		if abs_cross < 0.0001:
			continue

		var denom: float = speed * speed * speed
		var kappa: float = abs_cross / denom
		if kappa < 0.0001:
			continue

		var r_center: float = 1.0 / kappa
		# With right_normal(tx, tz) = (-tz, tx): positive cross bends toward +lateral_offset (RIGHT).
		var bend_right: bool = (signed_cross > 0.0)
		var inner_lane_off: float = max_right_drivable if bend_right else -min_left_drivable
		var r_inner_lane: float = r_center - inner_lane_off
		var r_inner_edge: float = r_center - half_w

		if r_inner_edge < cfg.min_inner_edge_radius_m:
			var deficit_e: float = cfg.min_inner_edge_radius_m - r_inner_edge
			if deficit_e > worst_deficit:
				worst_deficit = deficit_e
				worst_issue = {
					"code": "CURVE_TOO_TIGHT",
					"reason": "Inner edge folds (R=%.1fm < %.1fm)" % [maxf(r_inner_edge, 0.0), cfg.min_inner_edge_radius_m],
					"world_pos": Bezier4.eval_point(p0, p1, p2, p3, t)
				}
		elif r_inner_lane < cfg.min_inner_lane_radius_m:
			var deficit_l: float = cfg.min_inner_lane_radius_m - r_inner_lane
			if deficit_l > worst_deficit:
				worst_deficit = deficit_l
				worst_issue = {
					"code": "CURVE_TOO_TIGHT",
					"reason": "Inner lane too tight (R=%.1fm < %.1fm)" % [maxf(r_inner_lane, 0.0), cfg.min_inner_lane_radius_m],
					"world_pos": Bezier4.eval_point(p0, p1, p2, p3, t)
				}

	return worst_issue

static func _eval_d1(p0: Vector3, p1: Vector3, p2: Vector3, p3: Vector3, t: float) -> Vector3:
	var u: float = 1.0 - t
	return (p1 - p0) * (3.0 * u * u) + (p2 - p1) * (6.0 * u * t) + (p3 - p2) * (3.0 * t * t)

static func _eval_d2(p0: Vector3, p1: Vector3, p2: Vector3, p3: Vector3, t: float) -> Vector3:
	var u: float = 1.0 - t
	return (p2 - p1 * 2.0 + p0) * (6.0 * u) + (p3 - p2 * 2.0 + p1) * (6.0 * t)

static func _check_polyline_self_intersection(pts: PackedVector3Array) -> Dictionary:
	var n: int = pts.size()
	if n < 4:
		return {"hit": false, "pos": Vector3.ZERO}
	for i in range(n - 3):
		var a0: Vector2 = Geom2D.xz(pts[i])
		var a1: Vector2 = Geom2D.xz(pts[i + 1])
		for j in range(i + 2, n - 1):
			var b0: Vector2 = Geom2D.xz(pts[j])
			var b1: Vector2 = Geom2D.xz(pts[j + 1])
			if _segs_intersect_2d(a0, a1, b0, b1):
				var mid: Vector3 = (pts[i] + pts[i + 1] + pts[j] + pts[j + 1]) * 0.25
				return {"hit": true, "pos": mid}
	return {"hit": false, "pos": Vector3.ZERO}

static func _check_no_build_zones(
	pts: PackedVector3Array,
	half_w: float,
	zones: Array[Dictionary]
) -> Dictionary:
	for z_item in zones:
		var poly: PackedVector2Array = z_item.get("poly", PackedVector2Array())
		if poly.size() < 3:
			continue
		var z_reason: String = str(z_item.get("reason", "Inside no-build zone"))
		var box: Rect2 = _poly_aabb(poly).grow(half_w)
		for pt3 in pts:
			var p2: Vector2 = Geom2D.xz(pt3)
			if not box.has_point(p2):
				continue
			if _distance_to_poly_2d(p2, poly) < half_w:
				return {
					"code": "NO_BUILD_ZONE",
					"reason": z_reason,
					"world_pos": pt3
				}
	return {}

# ------------------------------------------------------------------
# Stage 2 Helpers
# ------------------------------------------------------------------

static func _check_min_body_rule(
	pgraph: RoadGraph,
	pseg: RoadSegment,
	extra_seg_ids: Array[String],
	affected_node_ids: Array[String],
	orig_graph: RoadGraph,
	cfg: Config,
	issues: Array[Dictionary]
) -> void:
	var checked: Dictionary = {}
	var candidate_ids: Array[String] = [pseg.id]
	for esid in extra_seg_ids:
		if not candidate_ids.has(esid):
			candidate_ids.append(esid)

	# Also verify existing non-swallowed segments touching affected nodes didn't fall into the dead zone.
	for nid in affected_node_ids:
		var node: JunctionNode = pgraph.nodes.get(nid)
		if node == null:
			continue
		for pid in node.port_ids:
			var port: ConnectionPort = pgraph.ports.get(pid)
			if port != null and not port.segment_id.is_empty() and not candidate_ids.has(port.segment_id):
				candidate_ids.append(port.segment_id)

	for sid in candidate_ids:
		if checked.has(sid):
			continue
		checked[sid] = true
		var seg: RoadSegment = pgraph.segments.get(sid)
		if seg == null or seg.is_swallowed_by_junction:
			continue
		var vis_len: float = _visible_body_length(seg)
		if vis_len >= cfg.min_visible_body_m:
			continue

		# Do not blame unrelated pre-existing short stubs that were not shrunk by this action.
		if sid != pseg.id and not extra_seg_ids.has(sid) and orig_graph != null and orig_graph.segments.has(sid):
			var orig_seg: RoadSegment = orig_graph.segments.get(sid)
			var orig_vis: float = _visible_body_length(orig_seg)
			if orig_vis < cfg.min_visible_body_m and vis_len >= orig_vis - 0.05:
				continue

		var mid_t: float = 0.5 * (seg.t_cut_start + seg.t_cut_end)
		var mark_pos: Vector3 = Bezier4.eval_point(seg.p0, seg.p1, seg.p2, seg.p3, mid_t)
		var msg: String = (
			"Segment too short (%.1fm < %.0fm) — move further apart or closer to fuse"
			% [vis_len, cfg.min_visible_body_m]
		)
		_add_issue(issues, "SEGMENT_TOO_SHORT", msg, mark_pos)

static func _check_endpoint_sharp_angles(
	pgraph: RoadGraph,
	pseg: RoadSegment,
	cfg: Config,
	issues: Array[Dictionary]
) -> void:
	var new_w: float = pseg.road_type.total_width if pseg.road_type != null else 7.0
	for pid in [pseg.start_port_id, pseg.end_port_id]:
		var np: ConnectionPort = pgraph.ports.get(pid)
		if np == null:
			continue
		var node: JunctionNode = pgraph.nodes.get(np.node_id)
		if node == null or node.kind == JunctionNode.NodeKind.CONTINUATION:
			continue
		for opid in node.port_ids:
			if opid == np.id:
				continue
			var op: ConnectionPort = pgraph.ports.get(opid)
			if op == null:
				continue
			if _vertical_clear(np.world_pos.y, op.world_pos.y, cfg):
				continue
			var oseg: RoadSegment = pgraph.segments.get(op.segment_id)
			var other_w: float = (oseg.road_type.total_width) if (oseg != null and oseg.road_type != null) else 7.0

			# Exempt flush parallel sibling splits (e.g. LANE_FLUSH_L / LANE_FLUSH_R).
			var delta_pos: Vector2 = Geom2D.xz(np.world_pos - op.world_pos)
			var perp: Vector2 = Geom2D.right_normal(np.out_dir)
			var lat_sep: float = absf(delta_pos.dot(perp))
			if lat_sep >= 0.5 * (new_w + other_w) - 0.25:
				continue

			var angle_deg: float = rad_to_deg(acos(clampf(np.out_dir.dot(op.out_dir), -1.0, 1.0)))
			if angle_deg < cfg.min_junction_angle_deg:
				_add_issue(
					issues,
					"SHARP_ANGLE",
					"Junction angle too sharp (%.1f deg < %.0f deg)" % [angle_deg, cfg.min_junction_angle_deg],
					np.world_pos
				)

static func _check_junction_overlaps(
	pgraph: RoadGraph,
	active_affected: Array[JunctionNode],
	cfg: Config,
	issues: Array[Dictionary]
) -> void:
	if active_affected.is_empty():
		return
	var seen_pairs: Dictionary = {}
	for node_a in active_affected:
		var polys_a: Array[PackedVector2Array] = _get_node_polys(node_a)
		if polys_a.is_empty():
			continue
		for n_item in pgraph.nodes.values():
			var node_b: JunctionNode = n_item
			if node_b == null or node_b.id == node_a.id:
				continue
			if node_b.is_swallowed_by_junction or node_b.is_compound_secondary():
				continue
			if node_b.kind != JunctionNode.NodeKind.JUNCTION and node_b.kind != JunctionNode.NodeKind.TRANSITION:
				continue
			if _is_same_compound(node_a, node_b):
				continue
			if _vertical_clear(node_a.anchor_pos.y, node_b.anchor_pos.y, cfg):
				continue

			var pair_key: String = ("%s|%s" % [node_a.id, node_b.id]) if node_a.id < node_b.id else ("%s|%s" % [node_b.id, node_a.id])
			if seen_pairs.has(pair_key):
				continue
			seen_pairs[pair_key] = true

			var polys_b: Array[PackedVector2Array] = _get_node_polys(node_b)
			if polys_b.is_empty():
				continue

			var hit_found: bool = false
			var hit_pos: Vector3 = (node_a.anchor_pos + node_b.anchor_pos) * 0.5
			var area_sum: float = 0.0
			for pa in polys_a:
				var ba: Rect2 = _poly_aabb(pa)
				for pb in polys_b:
					if not ba.intersects(_poly_aabb(pb)):
						continue
					var inter: Array[PackedVector2Array] = Geometry2D.intersect_polygons(pa, pb)
					for ip in inter:
						var a_ip: float = _poly_area(ip)
						if a_ip > 0.01:
							area_sum += a_ip
							var cen: Vector2 = _poly_centroid(ip)
							hit_pos = Vector3(cen.x, 0.5 * (node_a.anchor_pos.y + node_b.anchor_pos.y), cen.y)
							if area_sum > cfg.junction_overlap_tol_sq_m:
								hit_found = true
								break
					if hit_found:
						break
				if hit_found:
					break

			if hit_found:
				var is_cap: bool = (node_a.compound_member_ids.size() >= 3 or node_b.compound_member_ids.size() >= 3)
				var code: String = "COMPOUND_OVERFLOW" if is_cap else "JUNCTION_OVERLAP"
				var reason: String = (
					"Junctions overlap (3-node compound limit)"
					if is_cap
					else "Junction footprints overlap (%s / %s)" % [node_a.id, node_b.id]
				)
				_add_issue(issues, code, reason, hit_pos)

static func _check_segment_vs_roads(
	pgraph: RoadGraph,
	pseg: RoadSegment,
	cfg: Config,
	issues: Array[Dictionary]
) -> void:
	var vis_len: float = _visible_body_length(pseg)
	if vis_len < 0.5:
		return
	var inset_m: float = minf(0.35, vis_len * 0.2)
	var s_start: float = pseg.lut.t_to_distance(pseg.t_cut_start) + inset_m
	var s_end: float = pseg.lut.t_to_distance(pseg.t_cut_end) - inset_m
	if s_end <= s_start:
		return

	var t_a0: float = pseg.lut.distance_to_t(s_start)
	var t_a1: float = pseg.lut.distance_to_t(s_end)
	var steps_a: int = clampi(int(ceil((s_end - s_start) / 3.0)), 8, 48)
	var pts_a: PackedVector3Array = Bezier4.sample_points_range(pseg.p0, pseg.p1, pseg.p2, pseg.p3, t_a0, t_a1, steps_a)
	var hw_a: float = pseg.road_type.total_width * 0.5
	var box_a: Rect2 = _points_aabb_2d(pts_a).grow(hw_a)

	var p_start_port: ConnectionPort = pgraph.ports.get(pseg.start_port_id)
	var p_end_port: ConnectionPort = pgraph.ports.get(pseg.end_port_id)
	var start_cluster: String = _port_cluster_key(pgraph, p_start_port)
	var end_cluster: String = _port_cluster_key(pgraph, p_end_port)

	for s_item in pgraph.segments.values():
		var oseg: RoadSegment = s_item
		if oseg == null or oseg.id == pseg.id or oseg.road_type == null:
			continue
		if oseg.is_swallowed_by_junction or oseg.t_cut_end <= oseg.t_cut_start + 0.001:
			continue

		var hw_b: float = oseg.road_type.total_width * 0.5
		var o_len: float = _visible_body_length(oseg)
		if o_len < 0.25:
			continue
		var steps_b: int = clampi(int(ceil(o_len / 3.5)), 6, 48)
		var pts_b: PackedVector3Array = Bezier4.sample_points_range(
			oseg.p0, oseg.p1, oseg.p2, oseg.p3, oseg.t_cut_start, oseg.t_cut_end, steps_b
		)
		var box_b: Rect2 = _points_aabb_2d(pts_b).grow(hw_b)
		if not box_a.intersects(box_b):
			continue

		var o_start_port: ConnectionPort = pgraph.ports.get(oseg.start_port_id)
		var o_end_port: ConnectionPort = pgraph.ports.get(oseg.end_port_id)
		var o_sc: String = _port_cluster_key(pgraph, o_start_port)
		var o_ec: String = _port_cluster_key(pgraph, o_end_port)
		var share_start: bool = (not start_cluster.is_empty() and (start_cluster == o_sc or start_cluster == o_ec))
		var share_end: bool = (not end_cluster.is_empty() and (end_cluster == o_sc or end_cluster == o_ec))
		var min_dist: float = maxf(0.2, hw_a + hw_b - cfg.body_overlap_clearance_m)

		var found: bool = false
		var hit_pos: Vector3 = Vector3.ZERO
		for ia in range(pts_a.size()):
			var pa3: Vector3 = pts_a[ia]
			var approx_dist_start: float = (s_end - s_start) * (float(ia) / float(maxi(1, pts_a.size() - 1)))
			var approx_dist_end: float = (s_end - s_start) - approx_dist_start
			# Short mouth grace prevents false positives on valid acute ramps meeting at a shared junction.
			if share_start and approx_dist_start < 2.5:
				continue
			if share_end and approx_dist_end < 2.5:
				continue

			var pa2: Vector2 = Geom2D.xz(pa3)
			for ib in range(pts_b.size() - 1):
				var b0: Vector3 = pts_b[ib]
				var b1: Vector3 = pts_b[ib + 1]
				var res_d: Dictionary = _point_to_seg_closest_3d(pa2, pa3.y, b0, b1)
				var py_b: float = float(res_d["y"])
				if _vertical_clear(pa3.y, py_b, cfg):
					continue
				if float(res_d["dist"]) < min_dist:
					hit_pos = Vector3(
						0.5 * (pa3.x + float(res_d["x"])),
						0.5 * (pa3.y + py_b),
						0.5 * (pa3.z + float(res_d["z"]))
					)
					found = true
					break
			if found:
				break

		if found:
			_add_issue(issues, "ROAD_OVERLAP", "Overlaps existing road (%s)" % oseg.id, hit_pos)
			return

static func _check_junctions_vs_roads(
	pgraph: RoadGraph,
	active_affected: Array[JunctionNode],
	cfg: Config,
	issues: Array[Dictionary]
) -> void:
	for node in active_affected:
		var polys: Array[PackedVector2Array] = _get_node_polys(node)
		if polys.is_empty():
			continue
		var attached: Dictionary = _collect_attached_segments(pgraph, node)

		var node_box: Rect2 = _poly_aabb(polys[0])
		for pi in range(1, polys.size()):
			node_box = node_box.merge(_poly_aabb(polys[pi]))

		for s_item in pgraph.segments.values():
			var seg: RoadSegment = s_item
			if seg == null or seg.road_type == null or attached.has(seg.id):
				continue
			if seg.is_swallowed_by_junction or seg.t_cut_end <= seg.t_cut_start + 0.001:
				continue
			var seg_len: float = _visible_body_length(seg)
			if seg_len < 0.5:
				continue
			var hw: float = seg.road_type.total_width * 0.5
			var inset_m: float = minf(0.35, seg_len * 0.2)
			var t0: float = seg.lut.distance_to_t(seg.lut.t_to_distance(seg.t_cut_start) + inset_m)
			var t1: float = seg.lut.distance_to_t(seg.lut.t_to_distance(seg.t_cut_end) - inset_m)
			if t1 <= t0 + 0.0005:
				continue
			var steps: int = clampi(int(ceil(seg_len / 3.0)), 6, 48)
			var pts: PackedVector3Array = Bezier4.sample_points_range(seg.p0, seg.p1, seg.p2, seg.p3, t0, t1, steps)
			var seg_box: Rect2 = _points_aabb_2d(pts).grow(hw)
			if not node_box.intersects(seg_box):
				continue

			var clearance: float = maxf(0.15, hw - cfg.body_overlap_clearance_m)
			var hit_found: bool = false
			var hit_pos: Vector3 = Vector3.ZERO
			for pt3 in pts:
				if _vertical_clear(pt3.y, node.anchor_pos.y, cfg):
					continue
				var p2: Vector2 = Geom2D.xz(pt3)
				if not node_box.grow(clearance).has_point(p2):
					continue
				for poly in polys:
					if _distance_to_poly_2d(p2, poly) < clearance:
						hit_pos = pt3
						hit_found = true
						break
				if hit_found:
					break

			if hit_found:
				_add_issue(
					issues,
					"JUNCTION_OVERLAP",
					"Junction curve overlaps road (%s)" % seg.id,
					hit_pos
				)
				break

# ------------------------------------------------------------------
# Pure Geometry & Graph Helpers
# ------------------------------------------------------------------

static func _vertical_clear(y_a: float, y_b: float, cfg: Config) -> bool:
	return absf(y_a - y_b) >= cfg.min_vertical_clearance_m

static func _visible_body_length(seg: RoadSegment) -> float:
	if seg == null or seg.is_swallowed_by_junction or seg.t_cut_end <= seg.t_cut_start + 0.0005:
		return 0.0
	var s0: float = seg.lut.t_to_distance(seg.t_cut_start)
	var s1: float = seg.lut.t_to_distance(seg.t_cut_end)
	return maxf(0.0, s1 - s0)

static func _get_node_polys(node: JunctionNode) -> Array[PackedVector2Array]:
	var out: Array[PackedVector2Array] = []
	if node == null:
		return out
	if not node.boundary_polys.is_empty():
		for p in node.boundary_polys:
			if p.size() >= 3:
				out.append(p)
	elif node.boundary_poly.size() >= 3:
		out.append(node.boundary_poly)
	return out

static func _is_same_compound(a: JunctionNode, b: JunctionNode) -> bool:
	if a.id == b.id:
		return true
	if not a.compound_cluster_id.is_empty() and a.compound_cluster_id == b.compound_cluster_id:
		return true
	return false

static func _port_cluster_key(pgraph: RoadGraph, port: ConnectionPort) -> String:
	if port == null:
		return ""
	var node: JunctionNode = pgraph.nodes.get(port.node_id)
	if node == null:
		return port.node_id
	if not node.compound_cluster_id.is_empty():
		return "cmp:" + node.compound_cluster_id
	return "node:" + node.id

static func _collect_attached_segments(pgraph: RoadGraph, node: JunctionNode) -> Dictionary:
	var out: Dictionary = {}
	var node_ids: Array[String] = [node.id]
	for mid in node.compound_member_ids:
		if not node_ids.has(mid):
			node_ids.append(mid)
	for sid in node.compound_internal_segment_ids:
		out[sid] = true

	for nid in node_ids:
		var mnode: JunctionNode = pgraph.nodes.get(nid)
		if mnode == null:
			continue
		for pid in mnode.port_ids:
			var p: ConnectionPort = pgraph.ports.get(pid)
			if p != null:
				if not p.segment_id.is_empty():
					out[p.segment_id] = true
				if not p.effective_segment_id.is_empty():
					out[p.effective_segment_id] = true
				for sw_sid in p.swallowed_segment_ids:
					out[sw_sid] = true

	for epid in node.get_effective_port_ids():
		var ep: ConnectionPort = pgraph.ports.get(epid)
		if ep != null:
			if not ep.segment_id.is_empty():
				out[ep.segment_id] = true
			if not ep.effective_segment_id.is_empty():
				out[ep.effective_segment_id] = true
			for sw_sid in ep.swallowed_segment_ids:
				out[sw_sid] = true

	return out

static func _add_issue(issues: Array[Dictionary], code: String, reason: String, world_pos: Vector3) -> void:
	issues.append({
		"code": code,
		"reason": reason,
		"world_pos": world_pos
	})

static func _build_result(issues: Array[Dictionary]) -> Dictionary:
	if issues.is_empty():
		return ok_result()
	var first: Dictionary = issues[0]
	return {
		"ok": false,
		"code": str(first.get("code", "INVALID")),
		"reason": str(first.get("reason", "Placement blocked")),
		"world_pos": first.get("world_pos", Vector3.ZERO) as Vector3,
		"issues": issues
	}

static func _points_aabb_2d(pts: PackedVector3Array) -> Rect2:
	if pts.is_empty():
		return Rect2()
	var min_x: float = pts[0].x
	var max_x: float = pts[0].x
	var min_z: float = pts[0].z
	var max_z: float = pts[0].z
	for i in range(1, pts.size()):
		var p: Vector3 = pts[i]
		min_x = minf(min_x, p.x)
		max_x = maxf(max_x, p.x)
		min_z = minf(min_z, p.z)
		max_z = maxf(max_z, p.z)
	return Rect2(min_x, min_z, max_x - min_x, max_z - min_z)

static func _poly_aabb(poly: PackedVector2Array) -> Rect2:
	if poly.is_empty():
		return Rect2()
	var min_x: float = poly[0].x
	var max_x: float = poly[0].x
	var min_y: float = poly[0].y
	var max_y: float = poly[0].y
	for i in range(1, poly.size()):
		var p: Vector2 = poly[i]
		min_x = minf(min_x, p.x)
		max_x = maxf(max_x, p.x)
		min_y = minf(min_y, p.y)
		max_y = maxf(max_y, p.y)
	return Rect2(min_x, min_y, max_x - min_x, max_y - min_y)

static func _poly_area(poly: PackedVector2Array) -> float:
	var n: int = poly.size()
	if n < 3:
		return 0.0
	var s: float = 0.0
	for i in range(n):
		var a: Vector2 = poly[i]
		var b: Vector2 = poly[(i + 1) % n]
		s += a.x * b.y - b.x * a.y
	return absf(s) * 0.5

static func _poly_centroid(poly: PackedVector2Array) -> Vector2:
	var n: int = poly.size()
	if n == 0:
		return Vector2.ZERO
	var sum: Vector2 = Vector2.ZERO
	for p in poly:
		sum += p
	return sum / float(n)

static func _distance_to_poly_2d(pt: Vector2, poly: PackedVector2Array) -> float:
	if Geometry2D.is_point_in_polygon(pt, poly):
		return 0.0
	var n: int = poly.size()
	var best: float = INF
	for i in range(n):
		var d: float = _point_to_seg_dist_2d(pt, poly[i], poly[(i + 1) % n])
		if d < best:
			best = d
	return best

static func _point_to_seg_dist_2d(pt: Vector2, a: Vector2, b: Vector2) -> float:
	var ab: Vector2 = b - a
	var len_sq: float = ab.length_squared()
	if len_sq < 1e-8:
		return pt.distance_to(a)
	var t: float = clampf((pt - a).dot(ab) / len_sq, 0.0, 1.0)
	return pt.distance_to(a + ab * t)

static func _point_to_seg_closest_3d(pa2: Vector2, _pa_y: float, b0: Vector3, b1: Vector3) -> Dictionary:
	var a: Vector2 = Geom2D.xz(b0)
	var b: Vector2 = Geom2D.xz(b1)
	var ab: Vector2 = b - a
	var len_sq: float = ab.length_squared()
	var t: float = 0.0 if len_sq < 1e-8 else clampf((pa2 - a).dot(ab) / len_sq, 0.0, 1.0)
	var cx: float = a.x + ab.x * t
	var cz: float = a.y + ab.y * t
	var cy: float = lerpf(b0.y, b1.y, t)
	var dx: float = pa2.x - cx
	var dz: float = pa2.y - cz
	return {"dist": sqrt(dx * dx + dz * dz), "x": cx, "y": cy, "z": cz}

static func _segs_intersect_2d(a0: Vector2, a1: Vector2, b0: Vector2, b1: Vector2) -> bool:
	var o1: float = _cross_2d(a1 - a0, b0 - a0)
	var o2: float = _cross_2d(a1 - a0, b1 - a0)
	var o3: float = _cross_2d(b1 - b0, a0 - b0)
	var o4: float = _cross_2d(b1 - b0, a1 - b0)
	return (o1 * o2 < -1e-6) and (o3 * o4 < -1e-6)

static func _cross_2d(a: Vector2, b: Vector2) -> float:
	return a.x * b.y - a.y * b.x
