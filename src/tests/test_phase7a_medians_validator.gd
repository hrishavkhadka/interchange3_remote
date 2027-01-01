extends SceneTree

var _passed: int = 0
var _failed: int = 0

func _initialize() -> void:
	print("=== Phase 7A Headless Test Suite: Medians/Curbs & PlacementValidator ===")
	_test_schema_widths_and_split()
	_test_edit_ops_and_serialization()
	_test_divided_continuation_routing_and_junction()
	_test_validator_stage1_geometry_and_inner_lane()
	_test_validator_stage2_dead_zone_angles_and_overlaps()
	_test_validator_false_positive_guards_and_elevation()

	print("=================================================================")
	print("Phase 7A Results: %d passed, %d failed" % [_passed, _failed])
	quit(0 if _failed == 0 else 1)

func _check(cond: bool, msg: String) -> void:
	if cond:
		_passed += 1
		print("  [PASS] ", msg)
	else:
		_failed += 1
		printerr("  [FAIL] ", msg)

func _add_straight(g: RoadGraph, a: Vector3, b: Vector3, pattern: String, lane_w: float = 3.5) -> RoadSegment:
	var n0: String = g.ensure_node_at(a)
	var n1: String = g.ensure_node_at(b)
	var p1: Vector3 = a.lerp(b, 1.0 / 3.0)
	var p2: Vector3 = a.lerp(b, 2.0 / 3.0)
	return g.add_segment_between_nodes(n0, n1, a, p1, p2, b, RoadType.from_pattern(pattern, lane_w))

func _make_quarter_arc(radius: float, y: float = 0.0) -> Array[Vector3]:
	# Cubic Bezier approximation of a 90-degree circular arc of radius R (bending right in XZ).
	var k: float = 0.55228475 * radius
	var p0 := Vector3(0.0, y, 0.0)
	var p1 := Vector3(0.0, y, -k)
	var p2 := Vector3(radius - k, y, -radius)
	var p3 := Vector3(radius, y, -radius)
	return [p0, p1, p2, p3]

func _test_schema_widths_and_split() -> void:
	print("-- Test 1: Medians/Curbs Schema, Half-Width Default & Split --")
	var rt_def: RoadType = RoadType.from_pattern("BBMFF", 3.5)
	_check(rt_def.lanes.size() == 5, "BBMFF has 5 strips")
	_check(absf(rt_def.lanes[2].width - 1.75) < 0.01, "Default M width is half of lane_width (1.75m)")
	_check(not rt_def.lanes[2].is_drivable(), "Median strip is non-drivable")
	_check(rt_def.lanes[2].kind == LaneDef.LaneKind.MEDIAN, "Median kind is MEDIAN")
	_check(absf(rt_def.total_width - 15.75) < 0.01, "BBMFF total_width = 4*3.5 + 1.75 = 15.75m")
	_check(absf(rt_def.lane_width - 3.5) < 0.01, "Drivable lane_width remains 3.5m")
	_check(absf(rt_def.lanes[2].left_edge() - (-0.875)) < 0.01 and absf(rt_def.lanes[2].right_edge() - 0.875) < 0.01, "Median left/right edges exact")

	var rt_custom: RoadType = RoadType.from_pattern("C1.0BBM2.5FFC1.0", 3.5)
	_check(rt_custom.lanes.size() == 7, "C1.0BBM2.5FFC1.0 has 7 strips")
	_check(rt_custom.lanes[0].kind == LaneDef.LaneKind.CURB and absf(rt_custom.lanes[0].width - 1.0) < 0.01, "Custom C1.0 width parsed")
	_check(rt_custom.lanes[3].kind == LaneDef.LaneKind.MEDIAN and absf(rt_custom.lanes[3].width - 2.5) < 0.01, "Custom M2.5 width parsed")
	_check(absf(rt_custom.total_width - 18.5) < 0.01, "Custom total_width = 18.5m")

	var rt_bad: RoadType = RoadType.from_pattern("MMC", 3.5)
	_check(rt_bad.drivable_lane_count() == 1 and rt_bad.pattern == "F", "Pure non-drivable pattern falls back to F")

	# Split preserves custom median/curb widths via duplicate_type()
	var g: RoadGraph = RoadGraph.new()
	var seg: RoadSegment = _add_straight(g, Vector3(0, 0, 0), Vector3(60, 0, 0), "C1.0BBM2.5FFC1.0")
	var split_res: Dictionary = g.split_segment_at_t(seg.id, 0.5)
	var left_seg: RoadSegment = g.segments.get(str(split_res.get("left_seg_id", "")))
	var right_seg: RoadSegment = g.segments.get(str(split_res.get("right_seg_id", "")))
	_check(left_seg != null and right_seg != null, "Split created both child segments")
	_check(absf(left_seg.road_type.lanes[3].width - 2.5) < 0.01, "Left split preserved M2.5 width")
	_check(absf(right_seg.road_type.lanes[0].width - 1.0) < 0.01, "Right split preserved C1.0 width")

func _test_edit_ops_and_serialization() -> void:
	print("-- Test 2: RoadEditOps & Snapshot Round-Trip on Divided/Curbed Roads --")
	var g: RoadGraph = RoadGraph.new()
	var seg: RoadSegment = _add_straight(g, Vector3(0, 0, 0), Vector3(40, 0, 0), "CBM2.5FC")

	# Flip symmetric divided curbed road: B <-> F in place, C & M2.5 preserved
	_check(RoadEditOps.reverse_road_direction(g, seg.id), "Flip succeeded on CBM2.5FC")
	_check(seg.road_type.pattern == "CFM2.5BC", "CBM2.5FC flipped to CFM2.5BC keeping C and M2.5")

	# LaneDrag RIGHT +1 inserts drivable lane INSIDE outer curb
	var drag_add: Dictionary = RoadEditOps.drag_edge_lanes(g, seg.id, RoadEditOps.EdgeSide.RIGHT, 1)
	_check(bool(drag_add.get("ok", false)) and seg.road_type.pattern == "CFM2.5BBC", "LaneDrag RIGHT +1 inserted inside outer curb (CFM2.5BBC)")

	# LaneDrag cannot remove below 1 drivable lane
	var g2: RoadGraph = RoadGraph.new()
	var seg2: RoadSegment = _add_straight(g2, Vector3(0, 0, 0), Vector3(40, 0, 0), "CFC")
	var drag_rem: Dictionary = RoadEditOps.drag_edge_lanes(g2, seg2.id, RoadEditOps.EdgeSide.RIGHT, -2)
	_check(not bool(drag_rem.get("ok", false)) and seg2.road_type.drivable_lane_count() == 1, "LaneDrag refuses removing last drivable lane")

	# Snapshot Undo/Redo & to_dict/from_dict round-trip
	g.push_undo_snapshot()
	RoadEditOps.upgrade_road_type(g, seg.id, "FF", 3.5)
	_check(seg.road_type.pattern == "FF", "Upgrade changed to FF")
	_check(g.undo(), "Undo restored snapshot")
	var seg_restored: RoadSegment = g.segments.get(seg.id)
	_check(seg_restored != null and seg_restored.road_type.pattern == "CFM2.5BBC", "Undo restored CFM2.5BBC with custom M2.5 width")
	_check(absf(seg_restored.road_type.lanes[2].width - 2.5) < 0.01, "Undo preserved exact median width 2.5m")

	# Snap dict omits non-drivable lanes
	var snap_d: Dictionary = seg_restored.to_snap_dict()
	var snap_lanes: Array = snap_d.get("lanes", [])
	_check(snap_lanes.size() == 3, "to_snap_dict emits only 3 drivable lanes (skips M and C)")

func _test_divided_continuation_routing_and_junction() -> void:
	print("-- Test 3: Divided Continuation, RouteGraph Cross-Median Block & 4-Way Anchors --")
	# 3A: Two aligned BBMFF segments classify as CONTINUATION (not TRANSITION)
	var g_cont: RoadGraph = RoadGraph.new()
	_add_straight(g_cont, Vector3(-40, 0, 0), Vector3(0, 0, 0), "BBMFF")
	_add_straight(g_cont, Vector3(0, 0, 0), Vector3(40, 0, 0), "BBMFF")
	var mid_id: String = g_cont.ensure_node_at(Vector3(0, 0, 0))
	var mid_node: JunctionNode = g_cont.nodes.get(mid_id)
	_check(mid_node != null and mid_node.kind == JunctionNode.NodeKind.CONTINUATION, "Aligned BBMFF -> BBMFF classifies as CONTINUATION")

	# 3B: FFMFF blocks cross-median lane changes while keeping 0<->1 and 3<->4 links
	var g_med: RoadGraph = RoadGraph.new()
	var s_med: RoadSegment = _add_straight(g_med, Vector3(0, 0, 0), Vector3(80, 0, 0), "FFMFF")
	var rg: RouteGraph = RouteGraph.new()
	rg.rebuild(g_med, TrafficConfig.new())
	var seg_tracks: Array[LaneTrack] = []
	for tr in rg.tracks:
		if tr.segment_id == s_med.id and tr.kind == LaneTrack.TrackKind.SEGMENT_LANE:
			seg_tracks.append(tr)
	_check(seg_tracks.size() == 4, "RouteGraph builds 4 drivable tracks on FFMFF (0 for M)")
	var track_by_lane: Dictionary = {}
	for tr in seg_tracks:
		track_by_lane[tr.lane_index] = tr
	var t0: LaneTrack = track_by_lane.get(0)
	var t1: LaneTrack = track_by_lane.get(1)
	var t3: LaneTrack = track_by_lane.get(3)
	var t4: LaneTrack = track_by_lane.get(4)
	_check(t0 != null and t1 != null and t3 != null and t4 != null, "Lane indices 0, 1, 3, 4 present (index 2 = M skipped)")
	_check(t0.lane_change_neighbor_ids.has(t1.id) and t1.lane_change_neighbor_ids.has(t0.id), "Left carriageway lanes 0<->1 can lane-change")
	_check(t3.lane_change_neighbor_ids.has(t4.id) and t4.lane_change_neighbor_ids.has(t3.id), "Right carriageway lanes 3<->4 can lane-change")
	_check(not t1.lane_change_neighbor_ids.has(t3.id) and not t3.lane_change_neighbor_ids.has(t1.id), "Cross-median lane change between 1 and 3 is blocked")
	
	# 3C: Divided 4-way (BBMFF) has identical (2 in, 2 out) port anchors per leg as BBFF
	var g_div: RoadGraph = RoadGraph.new()
	_add_straight(g_div, Vector3(-50, 0, 0), Vector3(0, 0, 0), "BBMFF")
	_add_straight(g_div, Vector3(0, 0, 0), Vector3(50, 0, 0), "BBMFF")
	_add_straight(g_div, Vector3(0, 0, -50), Vector3(0, 0, 0), "BBMFF")
	_add_straight(g_div, Vector3(0, 0, 0), Vector3(0, 0, 50), "BBMFF")
	var jid: String = g_div.ensure_node_at(Vector3(0, 0, 0))
	var jnode: JunctionNode = g_div.nodes.get(jid)
	_check(jnode != null and jnode.kind == JunctionNode.NodeKind.JUNCTION and not jnode.is_degenerate, "Divided 4-way (BBMFF) solves cleanly")
	var all_2_in_2_out: bool = true
	for pid in jnode.port_ids:
		var p: ConnectionPort = g_div.ports.get(pid)
		var inc: int = 0
		var outc: int = 0
		for a in p.lane_anchors:
			if bool(a.get("is_incoming", false)):
				inc += 1
			else:
				outc += 1
		if inc != 2 or outc != 2:
			all_2_in_2_out = false
	_check(all_2_in_2_out, "Every BBMFF 4-way port exposes exactly 2 incoming & 2 outgoing drivable anchors (matches BBFF preset)")
	var rg4: RouteGraph = RouteGraph.new()
	rg4.rebuild(g_div, TrafficConfig.new())
	_check(rg4.get_valid_od_pairs().size() >= 12, "Divided 4-way produces full routing OD pairs")

func _test_validator_stage1_geometry_and_inner_lane() -> void:
	print("-- Test 4: PlacementValidator Stage 1 (Length, Self-Loop, Inner-Lane Curvature, No-Build) --")
	var cfg := PlacementValidator.Config.new()
	var rt_narrow := RoadType.from_pattern("F", 3.5)
	var rt_wide := RoadType.from_pattern("BBBMFFF", 3.5) # total width = 22.75m, half_w = 11.375m

	# Too short (< 3.5m pre-solve floor)
	var r_short: Dictionary = PlacementValidator.validate_draft_geometry(
		Vector3(0, 0, 0), Vector3(0.8, 0, 0), Vector3(1.6, 0, 0), Vector3(2.4, 0, 0), rt_narrow, "", "", cfg
	)
	_check(not bool(r_short["ok"]) and r_short["code"] == "TOO_SHORT", "Rejects < 3.5m draft as TOO_SHORT")

	# Too long (> 600m)
	var r_long: Dictionary = PlacementValidator.validate_draft_geometry(
		Vector3(0, 0, 0), Vector3(250, 0, 0), Vector3(500, 0, 0), Vector3(700, 0, 0), rt_narrow, "", "", cfg
	)
	_check(not bool(r_long["ok"]) and r_long["code"] == "TOO_LONG", "Rejects > 600m draft as TOO_LONG")

	# Self-loop
	var r_loop: Dictionary = PlacementValidator.validate_draft_geometry(
		Vector3(0, 0, 0), Vector3(10, 0, 0), Vector3(20, 0, 0), Vector3(30, 0, 0), rt_narrow, "node_1", "node_1", cfg
	)
	_check(not bool(r_loop["ok"]) and r_loop["code"] == "SELF_LOOP", "Rejects same start/end node as SELF_LOOP")

	# Innermost-lane curvature freedom: R=9m quarter arc PASSES for narrow F (inner edge R=7.25m, inner lane R=9m)
	# but FAILS for wide BBBMFFF (inner edge folds, R = 9 - 11.375 < 0)
	var arc9: Array[Vector3] = _make_quarter_arc(9.0)
	var r_narrow_ok: Dictionary = PlacementValidator.validate_draft_geometry(
		arc9[0], arc9[1], arc9[2], arc9[3], rt_narrow, "", "", cfg
	)
	var r_wide_fail: Dictionary = PlacementValidator.validate_draft_geometry(
		arc9[0], arc9[1], arc9[2], arc9[3], rt_wide, "", "", cfg
	)
	_check(bool(r_narrow_ok["ok"]), "R=9m curve PASSES for narrow 1-lane road (F)")
	_check(not bool(r_wide_fail["ok"]) and r_wide_fail["code"] == "CURVE_TOO_TIGHT", "Same R=9m curve REJECTED for wide BBBMFFF (inner edge fold)")

	# Self-intersecting looping cubic
	var r_selfx: Dictionary = PlacementValidator.validate_draft_geometry(
		Vector3(0, 0, 0), Vector3(45, 0, -40), Vector3(-15, 0, -40), Vector3(30, 0, 0), rt_narrow, "", "", cfg
	)
	_check(not bool(r_selfx["ok"]) and (r_selfx["code"] == "CURVE_SELF_INTERSECT" or r_selfx["code"] == "CURVE_TOO_TIGHT"), "Rejects self-crossing loop cubic")

	# No-build exclusion zone hook
	var cfg_zone := PlacementValidator.Config.new()
	cfg_zone.no_build_zones.append({
		"poly": PackedVector2Array([Vector2(15, -10), Vector2(25, -10), Vector2(25, 10), Vector2(15, 10)]),
		"reason": "Protected water body"
	})
	var r_zone: Dictionary = PlacementValidator.validate_draft_geometry(
		Vector3(0, 0, 0), Vector3(13, 0, 0), Vector3(26, 0, 0), Vector3(40, 0, 0), rt_narrow, "", "", cfg_zone
	)
	_check(not bool(r_zone["ok"]) and r_zone["code"] == "NO_BUILD_ZONE", "Rejects road entering no-build zone")

func _test_validator_stage2_dead_zone_angles_and_overlaps() -> void:
	print("-- Test 5: PlacementValidator Stage 2 (10m Dead Zone, Sharp Angles, Road & Junction Overlaps) --")
	var cfg := PlacementValidator.Config.new()

	# 5A: Standalone 8m segment passes Stage 1 (>= 3.5m) but fails Stage 2 (< 10m visible body)
	var g_short: RoadGraph = RoadGraph.new()
	var s_short: RoadSegment = _add_straight(g_short, Vector3(0, 0, 0), Vector3(8, 0, 0), "BF")
	var n_a: String = g_short.ensure_node_at(Vector3(0, 0, 0))
	var n_b: String = g_short.ensure_node_at(Vector3(8, 0, 0))
	var r_dz1: Dictionary = PlacementValidator.validate_preview_placement(g_short, s_short.id, [n_a, n_b], [] as Array[String], cfg)
	_check(not bool(r_dz1["ok"]) and r_dz1["code"] == "SEGMENT_TOO_SHORT", "Standalone 8m segment blocked by 10m dead-zone rule")

	# 5B: Dead zone between two junctions (too far to fuse, too close -> visible body < 10m)
	var g_dz2: RoadGraph = RoadGraph.new()
	_add_straight(g_dz2, Vector3(0, 0, -40), Vector3(0, 0, 0), "BF")
	_add_straight(g_dz2, Vector3(0, 0, 0), Vector3(0, 0, 40), "BF")
	_add_straight(g_dz2, Vector3(-40, 0, 0), Vector3(0, 0, 0), "BF")
	_add_straight(g_dz2, Vector3(25, 0, -40), Vector3(25, 0, 0), "BF")
	_add_straight(g_dz2, Vector3(25, 0, 0), Vector3(25, 0, 40), "BF")
	_add_straight(g_dz2, Vector3(25, 0, 0), Vector3(65, 0, 0), "BF")
	var bridge: RoadSegment = _add_straight(g_dz2, Vector3(0, 0, 0), Vector3(25, 0, 0), "BF")
	var j0: String = g_dz2.ensure_node_at(Vector3(0, 0, 0))
	var j1: String = g_dz2.ensure_node_at(Vector3(25, 0, 0))
	var vis_bridge: float = PlacementValidator._visible_body_length(bridge)
	var r_dz2: Dictionary = PlacementValidator.validate_preview_placement(g_dz2, bridge.id, [j0, j1], [] as Array[String], cfg)
	_check(not bridge.is_swallowed_by_junction and vis_bridge < 10.0 and not bool(r_dz2["ok"]), "Unfused 25m inter-junction bridge (visible=%.1fm < 10m) blocked in dead zone" % vis_bridge)

	# 5C: Sharp angle (< 20 deg) non-offset rejected
	var g_ang: RoadGraph = RoadGraph.new()
	_add_straight(g_ang, Vector3(0, 0, 0), Vector3(50, 0, 0), "BF")
	var rad10: float = deg_to_rad(10.0)
	var s_ang: RoadSegment = _add_straight(g_ang, Vector3(0, 0, 0), Vector3(cos(rad10) * 50.0, 0.0, sin(rad10) * 50.0), "BF")
	var na: String = g_ang.ensure_node_at(Vector3(0, 0, 0))
	var nb: String = g_ang.ensure_node_at(Vector3(cos(rad10) * 50.0, 0.0, sin(rad10) * 50.0))
	var r_ang: Dictionary = PlacementValidator.validate_preview_placement(g_ang, s_ang.id, [na, nb], [] as Array[String], cfg)
	_check(not bool(r_ang["ok"]) and r_ang["code"] == "SHARP_ANGLE", "Rejects 10-degree acute junction as SHARP_ANGLE")

	# 5D: Road crossing an existing road without snapping/splitting -> ROAD_OVERLAP
	var g_ov: RoadGraph = RoadGraph.new()
	_add_straight(g_ov, Vector3(-40, 0, 0), Vector3(40, 0, 0), "BF")
	var s_cross: RoadSegment = _add_straight(g_ov, Vector3(0, 0, -40), Vector3(0, 0, 40), "BF")
	var n_c0: String = g_ov.ensure_node_at(Vector3(0, 0, -40))
	var n_c1: String = g_ov.ensure_node_at(Vector3(0, 0, 40))
	var r_ov: Dictionary = PlacementValidator.validate_preview_placement(g_ov, s_cross.id, [n_c0, n_c1], [] as Array[String], cfg)
	_check(not bool(r_ov["ok"]) and r_ov["code"] == "ROAD_OVERLAP", "Rejects unsnapped crossing road as ROAD_OVERLAP")

	# 5E: Newly formed junction's corner curve overlapping a nearby parallel road -> JUNCTION_OVERLAP
	var g_jroad: RoadGraph = RoadGraph.new()
	# Existing parallel road running along Z = 8.5m (doesn't touch Z = 0 horizontal road itself)
	_add_straight(g_jroad, Vector3(-50, 0, 8.5), Vector3(50, 0, 8.5), "BF")
	# Main horizontal road along Z = 0
	_add_straight(g_jroad, Vector3(-50, 0, 0), Vector3(0, 0, 0), "BF")
	_add_straight(g_jroad, Vector3(0, 0, 0), Vector3(50, 0, 0), "BF")
	# Add north leg at X=0 -> forms T-junction whose south/north corner fillet flares into Z=8.5m road
	var s_leg: RoadSegment = _add_straight(g_jroad, Vector3(0, 0, 0), Vector3(0, 0, -40), "BF")
	var n_j0: String = g_jroad.ensure_node_at(Vector3(0, 0, 0))
	var n_j1: String = g_jroad.ensure_node_at(Vector3(0, 0, -40))
	# Widen legs slightly via BBMFF or use a south leg crossing? Check with south-side nearby road at Z=-6.5m!
	var g_jflare: RoadGraph = RoadGraph.new()
	_add_straight(g_jflare, Vector3(-50, 0, 0), Vector3(0, 0, 0), "BBMFF")
	_add_straight(g_jflare, Vector3(0, 0, 0), Vector3(50, 0, 0), "BBMFF")
	# Nearby road runs past the corner flare at X = 12, Z = 11..50 (clear of main road body, clipped by junction fillet)
	_add_straight(g_jflare, Vector3(11.5, 0, -45), Vector3(11.5, 0, -10.5), "BF")
	var s_flare: RoadSegment = _add_straight(g_jflare, Vector3(0, 0, 0), Vector3(0, 0, -45), "BBMFF")
	var nf0: String = g_jflare.ensure_node_at(Vector3(0, 0, 0))
	var nf1: String = g_jflare.ensure_node_at(Vector3(0, 0, -45))
	var r_jflare: Dictionary = PlacementValidator.validate_preview_placement(g_jflare, s_flare.id, [nf0, nf1], [] as Array[String], cfg)
	_check(not bool(r_jflare["ok"]) and (r_jflare["code"] == "JUNCTION_OVERLAP" or r_jflare["code"] == "ROAD_OVERLAP"), "Newly formed junction corner flare overlapping nearby road is blocked")

func _test_validator_false_positive_guards_and_elevation() -> void:
	print("-- Test 6: False-Positive Guards (25-deg Ramp, Flush Split, Compound Fuse, Elevation Overpass) --")
	var cfg := PlacementValidator.Config.new()

	# 6A: Valid 25-degree highway slip-ramp MUST PASS
	var g_ramp: RoadGraph = RoadGraph.new()
	_add_straight(g_ramp, Vector3(-40, 0, 0), Vector3(0, 0, 0), "FF")
	_add_straight(g_ramp, Vector3(0, 0, 0), Vector3(60, 0, 0), "FF")
	var rad25: float = deg_to_rad(25.0)
	var s_ramp: RoadSegment = _add_straight(g_ramp, Vector3(0, 0, 0), Vector3(cos(rad25) * 60.0, 0.0, sin(rad25) * 60.0), "F")
	var nr0: String = g_ramp.ensure_node_at(Vector3(0, 0, 0))
	var nr1: String = g_ramp.ensure_node_at(Vector3(cos(rad25) * 60.0, 0.0, sin(rad25) * 60.0))
	var r_ramp: Dictionary = PlacementValidator.validate_preview_placement(g_ramp, s_ramp.id, [nr0, nr1], [] as Array[String], cfg)
	_check(bool(r_ramp["ok"]), "Valid 25-degree highway slip-ramp PASSES (code=%s)" % str(r_ramp["code"]))

	# 6B: Valid flush parallel highway split (0 deg with lateral offset) MUST PASS
	var g_flush: RoadGraph = RoadGraph.new()
	_add_straight(g_flush, Vector3(-40, 0, 0), Vector3(0, 0, 0), "FF")
	var n_root: String = g_flush.ensure_node_at(Vector3(0, 0, 0))
	var n_left: String = g_flush.ensure_node_at(Vector3(50, 0, -1.75))
	var n_right: String = g_flush.ensure_node_at(Vector3(50, 0, 1.75))
	g_flush.add_segment_between_nodes(
		n_root, n_left,
		Vector3(0, 0, -1.75), Vector3(16, 0, -1.75), Vector3(33, 0, -1.75), Vector3(50, 0, -1.75),
		RoadType.from_pattern("F", 3.5)
	)
	var s_right: RoadSegment = g_flush.add_segment_between_nodes(
		n_root, n_right,
		Vector3(0, 0, 1.75), Vector3(16, 0, 1.75), Vector3(33, 0, 1.75), Vector3(50, 0, 1.75),
		RoadType.from_pattern("F", 3.5)
	)
	var r_flush: Dictionary = PlacementValidator.validate_preview_placement(g_flush, s_right.id, [n_root, n_right], [] as Array[String], cfg)
	_check(bool(r_flush["ok"]), "Valid flush parallel highway bifurcation PASSES (code=%s)" % str(r_flush["code"]))

	# 6C: Close junctions that cleanly FUSE into a compound (swallowing short bridge) MUST PASS
	var g_cmp: RoadGraph = RoadGraph.new()
	_add_straight(g_cmp, Vector3(-50, 0, 0), Vector3(0, 0, 0), "BF")
	_add_straight(g_cmp, Vector3(0, 0, -50), Vector3(0, 0, 0), "BF")
	_add_straight(g_cmp, Vector3(10, 0, 0), Vector3(10, 0, 50), "BF")
	_add_straight(g_cmp, Vector3(10, 0, 0), Vector3(60, 0, 0), "BF")
	var s_cmp: RoadSegment = _add_straight(g_cmp, Vector3(0, 0, 0), Vector3(10, 0, 0), "BF")
	var nc0: String = g_cmp.ensure_node_at(Vector3(0, 0, 0))
	var nc1: String = g_cmp.ensure_node_at(Vector3(10, 0, 0))
	var r_cmp: Dictionary = PlacementValidator.validate_preview_placement(g_cmp, s_cmp.id, [nc0, nc1], [] as Array[String], cfg)
	_check(s_cmp.is_swallowed_by_junction and bool(r_cmp["ok"]), "Cleanly fused 10m staggered compound junction PASSES dead-zone rule (code=%s)" % str(r_cmp["code"]))

	# 6D: Elevation compatibility — crossing overpass at Y = 6.0m (>= 5.0m clearance) MUST PASS
	var g_elev: RoadGraph = RoadGraph.new()
	_add_straight(g_elev, Vector3(-40, 0, 0), Vector3(40, 0, 0), "BF")
	var s_over: RoadSegment = _add_straight(g_elev, Vector3(0, 6.0, -40), Vector3(0, 6.0, 40), "BF")
	var ne0: String = g_elev.ensure_node_at(Vector3(0, 6.0, -40))
	var ne1: String = g_elev.ensure_node_at(Vector3(0, 6.0, 40))
	var r_elev: Dictionary = PlacementValidator.validate_preview_placement(g_elev, s_over.id, [ne0, ne1], [] as Array[String], cfg)
	_check(bool(r_elev["ok"]), "Elevated overpass at Y=+6m crossing ground road PASSES (code=%s)" % str(r_elev["code"]))

	# 6E: Straight-through & gently bent 2-degree CONTINUATION on wide roads (FFFFBBB) MUST PASS
	var g_st: RoadGraph = RoadGraph.new()
	_add_straight(g_st, Vector3(-50, 0, 0), Vector3(0, 0, 0), "FFFFBBB")
	var s_st: RoadSegment = _add_straight(g_st, Vector3(0, 0, 0), Vector3(50, 0, 0), "FFFFBBB")
	var ns0: String = g_st.ensure_node_at(Vector3(0, 0, 0))
	var ns1: String = g_st.ensure_node_at(Vector3(50, 0, 0))
	var r_st: Dictionary = PlacementValidator.validate_preview_placement(g_st, s_st.id, [ns0, ns1], [] as Array[String], cfg)
	_check(bool(r_st["ok"]), "Straight 180-deg wide CONTINUATION (FFFFBBB) PASSES (code=%s)" % str(r_st["code"]))

	var g_gb: RoadGraph = RoadGraph.new()
	_add_straight(g_gb, Vector3(-50, 0, 0), Vector3(0, 0, 0), "FFFFBBB")
	var rad12: float = deg_to_rad(12.0)
	var end_gb := Vector3(cos(rad12) * 50.0, 0.0, sin(rad12) * 50.0)
	var s_gb: RoadSegment = _add_straight(g_gb, Vector3(0, 0, 0), end_gb, "FFFFBBB")
	var ng0: String = g_gb.ensure_node_at(Vector3(0, 0, 0))
	var ng1: String = g_gb.ensure_node_at(end_gb)
	var r_gb: Dictionary = PlacementValidator.validate_preview_placement(g_gb, s_gb.id, [ng0, ng1], [] as Array[String], cfg)
	_check(bool(r_gb["ok"]), "Gently bent 168-deg wide CONTINUATION (FFFFBBB) PASSES (code=%s)" % str(r_gb["code"]))
