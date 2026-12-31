extends SceneTree

# Headless verification suite for Milestone B:
# Compound junctions (2-node & 3-node), non-destructive un-fusion & config retention,
# angled side-leg encroachment trigger, strict 3-node cap with order invariance,
# and combined compound + continuation spill-over.
# Run from repo root via PowerShell:
#   godot --headless --script res://src/tests/test_milestone_b_compound.gd

var _passed: int = 0
var _failed: int = 0

func _init() -> void:
	print("=== [TEST MILESTONE B] Starting Compound Junction Verification ===")
	_test_staggered_t_fusion_and_unfusion()
	_test_angled_leg_encroachment_fusion()
	_test_strict_three_node_cap_and_order_invariance()
	_test_compound_plus_continuation_spillover()
	_test_compound_preset_compatibility()
	_test_compound_save_load_and_snapshot_roundtrip()
	_test_compound_host_reelection_and_recluster()
	_test_one_way_highway_ramp_compound()
	print("=== [TEST MILESTONE B] Done: %d passed, %d failed ===" % [_passed, _failed])
	quit(0 if _failed == 0 else 1)

func _expect(cond: bool, label: String) -> void:
	if cond:
		_passed += 1
		print("[TEST B][PASS] %s" % label)
	else:
		_failed += 1
		push_error("[TEST B][FAIL] %s" % label)

func _add_straight(graph: RoadGraph, a: Vector3, b: Vector3, pattern: String) -> RoadSegment:
	var n_a: String = graph.ensure_node_at(a)
	var n_b: String = graph.ensure_node_at(b)
	var p1: Vector3 = a.lerp(b, 0.3333)
	var p2: Vector3 = a.lerp(b, 0.6667)
	var rt: RoadType = RoadType.from_pattern(pattern, 3.5)
	return graph.add_segment_between_nodes(n_a, n_b, a, p1, p2, b, rt)

func _find_port_for_seg(graph: RoadGraph, node_id: String, seg_id: String) -> ConnectionPort:
	var node: JunctionNode = graph.nodes.get(node_id)
	if node == null:
		return null
	for pid in node.port_ids:
		var port: ConnectionPort = graph.ports.get(pid)
		if port != null and port.segment_id == seg_id:
			return port
	return null

# Test 1: Close staggered T-junctions fuse into 2-node compound, route cleanly,
#         retain signals/signs, and restore secondary node non-destructively on demolish.
func _test_staggered_t_fusion_and_unfusion() -> void:
	var g := RoadGraph.new()
	var seg_w: RoadSegment = _add_straight(g, Vector3(-40.0, 0.0, 0.0), Vector3(0.0, 0.0, 0.0), "BBFF")
	var seg_mid: RoadSegment = _add_straight(g, Vector3(0.0, 0.0, 0.0), Vector3(12.0, 0.0, 0.0), "BBFF")
	var seg_e: RoadSegment = _add_straight(g, Vector3(12.0, 0.0, 0.0), Vector3(52.0, 0.0, 0.0), "BBFF")
	var seg_n: RoadSegment = _add_straight(g, Vector3(0.0, 0.0, 0.0), Vector3(0.0, 0.0, -40.0), "BBFF")
	var seg_s: RoadSegment = _add_straight(g, Vector3(12.0, 0.0, 0.0), Vector3(12.0, 0.0, 40.0), "BBFF")

	var n_w: String = (g.ports[seg_w.start_port_id] as ConnectionPort).node_id
	var n_a: String = (g.ports[seg_mid.start_port_id] as ConnectionPort).node_id
	var n_b: String = (g.ports[seg_mid.end_port_id] as ConnectionPort).node_id
	var n_e: String = (g.ports[seg_e.end_port_id] as ConnectionPort).node_id
	var n_n: String = (g.ports[seg_n.end_port_id] as ConnectionPort).node_id
	var n_s: String = (g.ports[seg_s.end_port_id] as ConnectionPort).node_id

	var node_a: JunctionNode = g.nodes[n_a]
	var node_b: JunctionNode = g.nodes[n_b]
	var host: JunctionNode = node_a if node_a.is_compound_host() else node_b
	var sec: JunctionNode = node_b if host == node_a else node_a

	_expect(host.is_compound_host() and sec.is_compound_secondary(), "Staggered T-junctions fused into 2-node compound")
	_expect(host.compound_member_ids.size() == 2, "Compound host tracks 2 members")
	_expect(host.get_effective_port_ids().size() == 4, "Compound host owns 4 external ports")
	_expect(seg_mid.is_swallowed_by_junction and seg_mid.swallowed_by_node_id == host.id, "Internal stub seg_mid swallowed by compound host")
	_expect(host.boundary_poly.size() >= 3 and not host.is_degenerate, "Compound host has valid non-degenerate polygon")
	_expect(sec.boundary_poly.is_empty() and sec.active_lane_connections.is_empty(), "Compound secondary has cleared derived geometry/connections")

	# Put a sign on an absorbed member's external port and enable traffic lights on compound host
	var s_port: ConnectionPort = _find_port_for_seg(g, n_b, seg_s.id)
	_expect(s_port != null, "Located south external port on member B")
	if s_port != null:
		host.set_port_sign(s_port.id, JunctionNode.SignType.STOP)
	host.lights_enabled = true
	host.reset_signals_to_default_preset()

	var cfg := TrafficConfig.new()
	var rg := RouteGraph.new()
	rg.rebuild(g, cfg)
	var sig := TrafficSignalController.new()
	sig.rebuild(g)
	var res := JunctionReservationManager.new()
	res.rebuild(g)

	if s_port != null:
		_expect(host.get_port_sign(s_port.id) == JunctionNode.SignType.STOP, "Host retains STOP sign on absorbed member port after signal/reservation rebuild")
	_expect(not host.signal_phases.is_empty(), "Unified compound traffic signal plan generated on host")

	# Verify all 12 cross-leg routes (including N<->S dogleg across both member nodes)
	var ends: Array[String] = [n_w, n_e, n_n, n_s]
	var all_ok: bool = true
	for src in ends:
		for dst in ends:
			if src == dst:
				continue
			if not bool(RoutePathfinder.find_best_route_from_node(rg, src, dst, cfg)["ok"]):
				all_ok = false
	_expect(all_ok, "All 12 cross-leg routes (including N<->S dogleg) succeed across compound junction")

	# Demolish south leg -> B drops to CONTINUATION, compound un-fuses cleanly
	g.remove_segment(seg_s.id)
	_expect(not node_a.is_compound_host() and not node_b.is_compound_secondary(), "Compound un-fuses cleanly after removing south leg")
	_expect(node_b.kind == JunctionNode.NodeKind.CONTINUATION, "Node B returns to CONTINUATION after south leg removed")
	var rg2 := RouteGraph.new()
	rg2.rebuild(g, cfg)
	_expect(bool(RoutePathfinder.find_best_route_from_node(rg2, n_w, n_e, cfg)["ok"]), "W->E route succeeds after compound un-fusion")
	_expect(bool(RoutePathfinder.find_best_route_from_node(rg2, n_n, n_e, cfg)["ok"]), "N->E route succeeds after compound un-fusion")

# Test 2: Angled side leg encroaching toward neighbor junction triggers compound fusion.
func _test_angled_leg_encroachment_fusion() -> void:
	var g := RoadGraph.new()
	_add_straight(g, Vector3(-40.0, 0.0, 0.0), Vector3(0.0, 0.0, 0.0), "BBFF")
	var seg_mid: RoadSegment = _add_straight(g, Vector3(0.0, 0.0, 0.0), Vector3(24.0, 0.0, 0.0), "BBFF")
	_add_straight(g, Vector3(24.0, 0.0, 0.0), Vector3(64.0, 0.0, 0.0), "BBFF")
	# Vertical north leg at A=(0,0)
	_add_straight(g, Vector3(0.0, 0.0, 0.0), Vector3(0.0, 0.0, -40.0), "BBFF")
	# Sharply slanted leg from B=(24,0) aiming back northwest toward A's corner
	_add_straight(g, Vector3(24.0, 0.0, 0.0), Vector3(-16.0, 0.0, -24.0), "BBFF")

	var n_a: String = (g.ports[seg_mid.start_port_id] as ConnectionPort).node_id
	var n_b: String = (g.ports[seg_mid.end_port_id] as ConnectionPort).node_id
	var node_a: JunctionNode = g.nodes[n_a]
	var node_b: JunctionNode = g.nodes[n_b]
	var fused: bool = (
		(node_a.is_compound_host() and node_b.is_compound_secondary())
		or (node_b.is_compound_host() and node_a.is_compound_secondary())
	)
	_expect(fused, "Angled side leg encroaching on nearby junction triggers compound fusion")
	_expect(seg_mid.is_swallowed_by_junction, "Shared segment between angled-encroaching junctions swallowed")

# Test 3: 4 closely spaced junctions enforce strict 3-node compound cap & remain order-invariant.
# Test 3: 4 closely spaced junctions enforce strict 3-node compound cap & remain order-invariant.
func _test_strict_three_node_cap_and_order_invariance() -> void:
	# Layout: 4 junctions along X at x = 0, 10, 20, 32 (gaps: 10m, 10m, 12m)
	# Tightest 3 (0, 10, 20) must fuse into one 3-node compound; 4th (32) must stay separate!
	var g1 := RoadGraph.new()
	var s1_w: RoadSegment = _add_straight(g1, Vector3(-40.0, 0.0, 0.0), Vector3(0.0, 0.0, 0.0), "BBFF")
	var s1_01: RoadSegment = _add_straight(g1, Vector3(0.0, 0.0, 0.0), Vector3(10.0, 0.0, 0.0), "BBFF")
	var s1_12: RoadSegment = _add_straight(g1, Vector3(10.0, 0.0, 0.0), Vector3(20.0, 0.0, 0.0), "BBFF")
	var s1_23: RoadSegment = _add_straight(g1, Vector3(20.0, 0.0, 0.0), Vector3(32.0, 0.0, 0.0), "BBFF")
	var s1_e: RoadSegment = _add_straight(g1, Vector3(32.0, 0.0, 0.0), Vector3(72.0, 0.0, 0.0), "BBFF")
	# Add side legs left-to-right
	var s1_n0: RoadSegment = _add_straight(g1, Vector3(0.0, 0.0, 0.0), Vector3(0.0, 0.0, -40.0), "BBFF")
	_add_straight(g1, Vector3(10.0, 0.0, 0.0), Vector3(10.0, 0.0, 40.0), "BBFF")
	var s1_n2: RoadSegment = _add_straight(g1, Vector3(20.0, 0.0, 0.0), Vector3(20.0, 0.0, -40.0), "BBFF")
	var s1_s3: RoadSegment = _add_straight(g1, Vector3(32.0, 0.0, 0.0), Vector3(32.0, 0.0, 40.0), "BBFF")

	var n0: JunctionNode = g1.nodes[(g1.ports[s1_01.start_port_id] as ConnectionPort).node_id]
	var n1: JunctionNode = g1.nodes[(g1.ports[s1_01.end_port_id] as ConnectionPort).node_id]
	var n2: JunctionNode = g1.nodes[(g1.ports[s1_12.end_port_id] as ConnectionPort).node_id]
	var n3: JunctionNode = g1.nodes[(g1.ports[s1_23.end_port_id] as ConnectionPort).node_id]

	var max_cluster: int = 0
	for n_item in g1.nodes.values():
		var n: JunctionNode = n_item
		if n.compound_member_ids.size() > max_cluster:
			max_cluster = n.compound_member_ids.size()

	_expect(max_cluster == 3, "4 tight junctions capped strictly at 3-node compound (max=%d)" % max_cluster)
	_expect(n0.compound_cluster_id == n1.compound_cluster_id and n1.compound_cluster_id == n2.compound_cluster_id and not n0.compound_cluster_id.is_empty(), "Tightest 3 nodes (0, 10, 20) fused into one cluster")
	_expect(n3.compound_cluster_id.is_empty() and not n3.is_compound_secondary(), "4th node (x=32) stays separate outside the 3-node cap")
	_expect(not s1_23.is_swallowed_by_junction and s1_23.t_cut_end > s1_23.t_cut_start + 0.01, "Segment between 3-node compound and 4th node remains visible with proportional bounds")

	var cfg := TrafficConfig.new()
	var rg := RouteGraph.new()
	rg.rebuild(g1, cfg)
	var n_west: String = (g1.ports[s1_w.start_port_id] as ConnectionPort).node_id
	var n_n0: String = (g1.ports[s1_n0.end_port_id] as ConnectionPort).node_id
	var n_n2: String = (g1.ports[s1_n2.end_port_id] as ConnectionPort).node_id
	var n_s3: String = (g1.ports[s1_s3.end_port_id] as ConnectionPort).node_id
	var n_east: String = (g1.ports[s1_e.end_port_id] as ConnectionPort).node_id
	var ok_ws3: bool = bool(RoutePathfinder.find_best_route_from_node(rg, n_west, n_s3, cfg)["ok"])
	var ok_n0e: bool = bool(RoutePathfinder.find_best_route_from_node(rg, n_n0, n_east, cfg)["ok"])
	var ok_n2e: bool = bool(RoutePathfinder.find_best_route_from_node(rg, n_n2, n_east, cfg)["ok"])
	var ok_en2: bool = bool(RoutePathfinder.find_best_route_from_node(rg, n_east, n_n2, cfg)["ok"])
	var ok_s3w: bool = bool(RoutePathfinder.find_best_route_from_node(rg, n_s3, n_west, cfg)["ok"])
	print("[TEST B][INFO] 3-node+4th routes: W->S3=%s, N0->E=%s, N2->E=%s, E->N2=%s, S3->W=%s" % [ok_ws3, ok_n0e, ok_n2e, ok_en2, ok_s3w])
	_expect(ok_ws3 and ok_n0e and ok_n2e and ok_en2 and ok_s3w, "Eastbound & westbound lane-disciplined routes succeed through 3-node compound + 4th separate junction")

	# Build identical geometry with side legs added in REVERSE order (right-to-left)
	var g2 := RoadGraph.new()
	_add_straight(g2, Vector3(-40.0, 0.0, 0.0), Vector3(0.0, 0.0, 0.0), "BBFF")
	var s2_01: RoadSegment = _add_straight(g2, Vector3(0.0, 0.0, 0.0), Vector3(10.0, 0.0, 0.0), "BBFF")
	var s2_12: RoadSegment = _add_straight(g2, Vector3(10.0, 0.0, 0.0), Vector3(20.0, 0.0, 0.0), "BBFF")
	var s2_23: RoadSegment = _add_straight(g2, Vector3(20.0, 0.0, 0.0), Vector3(32.0, 0.0, 0.0), "BBFF")
	_add_straight(g2, Vector3(32.0, 0.0, 0.0), Vector3(72.0, 0.0, 0.0), "BBFF")
	_add_straight(g2, Vector3(32.0, 0.0, 0.0), Vector3(32.0, 0.0, 40.0), "BBFF")
	_add_straight(g2, Vector3(20.0, 0.0, 0.0), Vector3(20.0, 0.0, -40.0), "BBFF")
	_add_straight(g2, Vector3(10.0, 0.0, 0.0), Vector3(10.0, 0.0, 40.0), "BBFF")
	_add_straight(g2, Vector3(0.0, 0.0, 0.0), Vector3(0.0, 0.0, -40.0), "BBFF")

	var m0: JunctionNode = g2.nodes[(g2.ports[s2_01.start_port_id] as ConnectionPort).node_id]
	var m1: JunctionNode = g2.nodes[(g2.ports[s2_01.end_port_id] as ConnectionPort).node_id]
	var m2: JunctionNode = g2.nodes[(g2.ports[s2_12.end_port_id] as ConnectionPort).node_id]
	var m3: JunctionNode = g2.nodes[(g2.ports[s2_23.end_port_id] as ConnectionPort).node_id]

	_expect(
		m0.compound_cluster_id == m1.compound_cluster_id
		and m1.compound_cluster_id == m2.compound_cluster_id
		and not m0.compound_cluster_id.is_empty()
		and m3.compound_cluster_id.is_empty(),
		"Reverse build order produces identical 3-node cluster membership"
	)

# Test 4: Combined Milestone A + B — compound junction whose external leg also spills over a CONTINUATION stub.
func _test_compound_plus_continuation_spillover() -> void:
	var g := RoadGraph.new()
	var seg_far_w: RoadSegment = _add_straight(g, Vector3(-45.0, 0.0, 0.0), Vector3(-5.0, 0.0, 0.0), "BBFF")
	var seg_stub_w: RoadSegment = _add_straight(g, Vector3(-5.0, 0.0, 0.0), Vector3(0.0, 0.0, 0.0), "BBFF")
	var seg_mid: RoadSegment = _add_straight(g, Vector3(0.0, 0.0, 0.0), Vector3(12.0, 0.0, 0.0), "BBFF")
	var seg_e: RoadSegment = _add_straight(g, Vector3(12.0, 0.0, 0.0), Vector3(52.0, 0.0, 0.0), "BBFF")
	var seg_n: RoadSegment = _add_straight(g, Vector3(0.0, 0.0, 0.0), Vector3(0.0, 0.0, -40.0), "BBFF")
	var seg_s: RoadSegment = _add_straight(g, Vector3(12.0, 0.0, 0.0), Vector3(12.0, 0.0, 40.0), "BBFF")

	var n_far_w: String = (g.ports[seg_far_w.start_port_id] as ConnectionPort).node_id
	var n_cont: String = (g.ports[seg_stub_w.start_port_id] as ConnectionPort).node_id
	var n_e: String = (g.ports[seg_e.end_port_id] as ConnectionPort).node_id
	var n_s: String = (g.ports[seg_s.end_port_id] as ConnectionPort).node_id

	_expect(seg_mid.is_swallowed_by_junction, "Compound internal stub seg_mid swallowed")
	_expect(seg_stub_w.is_swallowed_by_junction and (g.nodes[n_cont] as JunctionNode).is_swallowed_by_junction, "External continuation stub & node swallowed by compound host")
	_expect(seg_far_w.t_cut_end < 0.999, "Compound external mouth spilled cleanly onto seg_far_w")

	var cfg := TrafficConfig.new()
	var rg := RouteGraph.new()
	rg.rebuild(g, cfg)
	_expect(bool(RoutePathfinder.find_best_route_from_node(rg, n_far_w, n_e, cfg)["ok"]), "Combined compound+spillover straight route succeeds")
	_expect(bool(RoutePathfinder.find_best_route_from_node(rg, n_far_w, n_s, cfg)["ok"]), "Combined compound+spillover turn route succeeds")

# Test 5: Fused 4-way compound is fully interchangeable with pure 4-way presets (and rejects 3-way).
func _test_compound_preset_compatibility() -> void:
	# Pure 4-way BBFF
	var g_p4 := RoadGraph.new()
	var s_p4w: RoadSegment = _add_straight(g_p4, Vector3(-40.0, 0.0, 0.0), Vector3(0.0, 0.0, 0.0), "BBFF")
	_add_straight(g_p4, Vector3(0.0, 0.0, 0.0), Vector3(40.0, 0.0, 0.0), "BBFF")
	_add_straight(g_p4, Vector3(0.0, 0.0, 0.0), Vector3(0.0, 0.0, -40.0), "BBFF")
	_add_straight(g_p4, Vector3(0.0, 0.0, 0.0), Vector3(0.0, 0.0, 40.0), "BBFF")
	var pure_4: JunctionNode = g_p4.nodes[(g_p4.ports[s_p4w.end_port_id] as ConnectionPort).node_id]
	pure_4.lights_enabled = true
	pure_4.reset_signals_to_default_preset()

	# Pure 3-way BBFF
	var g_p3 := RoadGraph.new()
	var s_p3w: RoadSegment = _add_straight(g_p3, Vector3(-40.0, 0.0, 0.0), Vector3(0.0, 0.0, 0.0), "BBFF")
	_add_straight(g_p3, Vector3(0.0, 0.0, 0.0), Vector3(40.0, 0.0, 0.0), "BBFF")
	_add_straight(g_p3, Vector3(0.0, 0.0, 0.0), Vector3(0.0, 0.0, -40.0), "BBFF")
	var pure_3: JunctionNode = g_p3.nodes[(g_p3.ports[s_p3w.end_port_id] as ConnectionPort).node_id]

	# Fused 4-way compound (two staggered T-junctions)
	var g_f4 := RoadGraph.new()
	_add_straight(g_f4, Vector3(-40.0, 0.0, 0.0), Vector3(0.0, 0.0, 0.0), "BBFF")
	var s_mid: RoadSegment = _add_straight(g_f4, Vector3(0.0, 0.0, 0.0), Vector3(12.0, 0.0, 0.0), "BBFF")
	_add_straight(g_f4, Vector3(12.0, 0.0, 0.0), Vector3(52.0, 0.0, 0.0), "BBFF")
	_add_straight(g_f4, Vector3(0.0, 0.0, 0.0), Vector3(0.0, 0.0, -40.0), "BBFF")
	_add_straight(g_f4, Vector3(12.0, 0.0, 0.0), Vector3(12.0, 0.0, 40.0), "BBFF")
	var na: JunctionNode = g_f4.nodes[(g_f4.ports[s_mid.start_port_id] as ConnectionPort).node_id]
	var nb: JunctionNode = g_f4.nodes[(g_f4.ports[s_mid.end_port_id] as ConnectionPort).node_id]
	var fused_4: JunctionNode = na if na.is_compound_host() else nb

	var preset_p4: Dictionary = JunctionPreset.capture_from_node(pure_4, g_p4, "Pure4")
	var preset_p3: Dictionary = JunctionPreset.capture_from_node(pure_3, g_p3, "Pure3")
	var preset_f4: Dictionary = JunctionPreset.capture_from_node(fused_4, g_f4, "Fused4")

	_expect(int((preset_f4.get("layout", {}) as Dictionary).get("leg_count", 0)) == 4, "Preset captured from fused 4-way has leg_count=4")
	_expect(not JunctionPreset.find_valid_orientations(preset_p4, fused_4, g_f4).is_empty(), "Pure 4-way preset is valid on fused 4-way compound")
	_expect(JunctionPreset.find_valid_orientations(preset_p3, fused_4, g_f4).is_empty(), "Pure 3-way preset is rejected on fused 4-way compound")
	_expect(not JunctionPreset.find_valid_orientations(preset_f4, pure_4, g_p4).is_empty(), "Fused 4-way preset is valid on pure 4-way junction")
	_expect(JunctionPreset.find_valid_orientations(preset_f4, pure_3, g_p3).is_empty(), "Fused 4-way preset is rejected on pure 3-way junction")

	var apply_to_fused: Dictionary = JunctionPreset.apply_to_node(preset_p4, fused_4, g_f4, 0, false, true, true)
	_expect(bool(apply_to_fused.get("ok", false)) and fused_4.lights_enabled, "Pure 4-way preset applies cleanly onto fused 4-way compound")
	var apply_to_pure: Dictionary = JunctionPreset.apply_to_node(preset_f4, pure_4, g_p4, 0, false, true, true)
	_expect(bool(apply_to_pure.get("ok", false)), "Fused 4-way preset applies cleanly onto pure 4-way junction")

# Test 6: NetworkSerializer JSON save/load + snapshot undo/redo round-trip on a customized compound junction.
func _test_compound_save_load_and_snapshot_roundtrip() -> void:
	var g := RoadGraph.new()
	var seg_w: RoadSegment = _add_straight(g, Vector3(-40.0, 0.0, 0.0), Vector3(0.0, 0.0, 0.0), "BBFF")
	var seg_mid: RoadSegment = _add_straight(g, Vector3(0.0, 0.0, 0.0), Vector3(12.0, 0.0, 0.0), "BBFF")
	_add_straight(g, Vector3(12.0, 0.0, 0.0), Vector3(52.0, 0.0, 0.0), "BBFF")
	_add_straight(g, Vector3(0.0, 0.0, 0.0), Vector3(0.0, 0.0, -40.0), "BBFF")
	var seg_s: RoadSegment = _add_straight(g, Vector3(12.0, 0.0, 0.0), Vector3(12.0, 0.0, 40.0), "BBFF")

	var n_a: String = (g.ports[seg_mid.start_port_id] as ConnectionPort).node_id
	var n_b: String = (g.ports[seg_mid.end_port_id] as ConnectionPort).node_id
	var node_a: JunctionNode = g.nodes[n_a]
	var node_b: JunctionNode = g.nodes[n_b]
	var host: JunctionNode = node_a if node_a.is_compound_host() else node_b
	var sec: JunctionNode = node_b if host == node_a else node_a

	# Customize host: U-turns, keep-clear, signs on both host & absorbed member ports,
	# a manual lane override, and a custom signal plan.
	host.allow_u_turns = true
	host.allow_enter_blocked = true
	JunctionSolver.solve_junction(host, g)

	var host_ext_port: ConnectionPort = _find_port_for_seg(g, host.id, seg_w.id)
	var sec_ext_port: ConnectionPort = _find_port_for_seg(g, sec.id, seg_s.id)
	if host_ext_port != null:
		host.set_port_sign(host_ext_port.id, JunctionNode.SignType.YIELD)
	if sec_ext_port != null:
		host.set_port_sign(sec_ext_port.id, JunctionNode.SignType.STOP)

	var toggled_key: String = ""
	for conn in host.all_lane_connections:
		if not bool(conn.get("is_default_active", false)) and not bool(conn.get("is_u_turn", false)):
			toggled_key = LaneConnectorAlgo.make_connection_key(
				str(conn["from_port_id"]), int(conn["from_lane"]),
				str(conn["to_port_id"]), int(conn["to_lane"])
			)
			host.set_connection_override(toggled_key, true, false)
			break
	JunctionSolver.solve_junction(host, g)

	var active_keys: Array[String] = host.get_active_conn_keys()
	_expect(active_keys.size() >= 2, "Compound host has active connections for custom signal plan")
	host.lights_enabled = true
	host.has_custom_signal_plan = true
	host.always_green_conns = [active_keys[0]] as Array[String]
	host.signal_phases = [{
		"name": "CompoundCustomPhase",
		"active_conns": [active_keys[1]] as Array[String],
		"start_buffer": 1.5,
		"phase_duration": 14.5
	}]
	host.prune_control_config()

	# Save -> Load via NetworkSerializer
	var save_name: String = "tmp_test_milestone_b_compound"
	var save_res: Dictionary = NetworkSerializer.save_to_file(g, save_name)
	_expect(bool(save_res.get("ok", false)), "NetworkSerializer saved customized compound network")

	var load_res: Dictionary = NetworkSerializer.load_from_file(save_name)
	NetworkSerializer.delete_save(save_name)
	_expect(bool(load_res.get("ok", false)), "NetworkSerializer loaded customized compound network")

	var g_loaded := RoadGraph.new()
	var applied: bool = NetworkSerializer.apply_payload_to_graph(g_loaded, load_res.get("payload", {}))
	_expect(applied, "Applied loaded compound payload to fresh RoadGraph")

	var l_host: JunctionNode = g_loaded.nodes.get(host.id)
	var l_sec: JunctionNode = g_loaded.nodes.get(sec.id)
	var l_mid: RoadSegment = g_loaded.segments.get(seg_mid.id)
	_expect(l_host != null and l_host.is_compound_host() and l_sec != null and l_sec.is_compound_secondary(), "Reloaded graph preserves compound host/secondary roles")
	_expect(l_host != null and l_host.get_effective_port_ids().size() == 4, "Reloaded compound host preserves 4 effective ports")
	_expect(l_mid != null and l_mid.is_swallowed_by_junction, "Reloaded compound keeps internal stub swallowed")
	_expect(l_host != null and l_host.allow_u_turns and l_host.allow_enter_blocked, "Reloaded compound preserves U-turn & keep-clear flags")
	_expect(l_host != null and l_host.has_manual_overrides and (toggled_key.is_empty() or l_host.manual_overrides.has(toggled_key)), "Reloaded compound preserves manual lane overrides")
	if host_ext_port != null and sec_ext_port != null and l_host != null:
		_expect(
			l_host.get_port_sign(host_ext_port.id) == JunctionNode.SignType.YIELD
			and l_host.get_port_sign(sec_ext_port.id) == JunctionNode.SignType.STOP,
			"Reloaded compound preserves signs on both host and absorbed member ports"
		)
	var phase_ok: bool = (
		l_host != null
		and l_host.lights_enabled
		and l_host.has_custom_signal_plan
		and l_host.always_green_conns.size() == 1
		and l_host.signal_phases.size() == 1
		and str(l_host.signal_phases[0].get("name", "")) == "CompoundCustomPhase"
		and absf(float(l_host.signal_phases[0].get("phase_duration", 0.0)) - 14.5) < 0.01
	)
	_expect(phase_ok, "Reloaded compound preserves custom signal phases and always-green connectors")

	# Snapshot round-trip across demolish (un-fuse) -> restore (re-fuse), mirroring Undo/Redo
	var snap_fused: Dictionary = g.to_snapshot()
	g.remove_segment(seg_s.id)
	_expect(not (g.nodes[host.id] as JunctionNode).is_compound_host(), "Demolishing south leg un-fuses compound before snapshot restore")
	g.from_snapshot(snap_fused, false)
	var r_host: JunctionNode = g.nodes.get(host.id)
	_expect(r_host != null and r_host.is_compound_host() and r_host.has_custom_signal_plan and r_host.has_manual_overrides, "Snapshot undo restore cleanly re-fuses compound with all controls intact")

# Test 7: Demolishing the host's side leg on a 3-node compound triggers host re-election and re-clustering.
func _test_compound_host_reelection_and_recluster() -> void:
	var g := RoadGraph.new()
	var s_w: RoadSegment = _add_straight(g, Vector3(-40.0, 0.0, 0.0), Vector3(0.0, 0.0, 0.0), "BBFF")
	var s_01: RoadSegment = _add_straight(g, Vector3(0.0, 0.0, 0.0), Vector3(10.0, 0.0, 0.0), "BBFF")
	var s_12: RoadSegment = _add_straight(g, Vector3(10.0, 0.0, 0.0), Vector3(20.0, 0.0, 0.0), "BBFF")
	var s_23: RoadSegment = _add_straight(g, Vector3(20.0, 0.0, 0.0), Vector3(32.0, 0.0, 0.0), "BBFF")
	var s_e: RoadSegment = _add_straight(g, Vector3(32.0, 0.0, 0.0), Vector3(72.0, 0.0, 0.0), "BBFF")
	var s_n0: RoadSegment = _add_straight(g, Vector3(0.0, 0.0, 0.0), Vector3(0.0, 0.0, -40.0), "BBFF")
	_add_straight(g, Vector3(10.0, 0.0, 0.0), Vector3(10.0, 0.0, 40.0), "BBFF")
	var s_n2: RoadSegment = _add_straight(g, Vector3(20.0, 0.0, 0.0), Vector3(20.0, 0.0, -40.0), "BBFF")
	var s_s3: RoadSegment = _add_straight(g, Vector3(32.0, 0.0, 0.0), Vector3(32.0, 0.0, 40.0), "BBFF")

	var n0: JunctionNode = g.nodes[(g.ports[s_01.start_port_id] as ConnectionPort).node_id]
	var n1: JunctionNode = g.nodes[(g.ports[s_01.end_port_id] as ConnectionPort).node_id]
	var n2: JunctionNode = g.nodes[(g.ports[s_12.end_port_id] as ConnectionPort).node_id]
	var n3: JunctionNode = g.nodes[(g.ports[s_23.end_port_id] as ConnectionPort).node_id]
	_expect(n0.is_compound_host() and n3.compound_cluster_id.is_empty(), "Initial 3-node compound hosted by n0 with n3 separate")

	# Remove n0's side leg -> n0 drops to CONTINUATION; n1 must take over as host of (n1, n2, n3)
	g.remove_segment(s_n0.id)
	_expect(n0.kind == JunctionNode.NodeKind.CONTINUATION and not n0.is_compound_host() and not n0.is_compound_secondary(), "Old host n0 cleanly exits compound and becomes CONTINUATION")
	_expect(n1.is_compound_host() and n1.compound_member_ids.size() == 3, "n1 elected as new host of 3-node compound (n1, n2, n3)")
	_expect(n2.is_compound_secondary() and n3.is_compound_secondary() and n3.compound_host_id == n1.id, "Previously capped n3 joins re-clustered (n1, n2, n3) compound")
	_expect(n1.boundary_poly.size() >= 3 and not n1.is_degenerate, "Re-clustered 3-node compound has valid non-degenerate polygon")

	var cfg := TrafficConfig.new()
	var rg := RouteGraph.new()
	rg.rebuild(g, cfg)
	var n_west: String = (g.ports[s_w.start_port_id] as ConnectionPort).node_id
	var n_east: String = (g.ports[s_e.end_port_id] as ConnectionPort).node_id
	var n_n2: String = (g.ports[s_n2.end_port_id] as ConnectionPort).node_id
	var n_s3: String = (g.ports[s_s3.end_port_id] as ConnectionPort).node_id
	_expect(
		bool(RoutePathfinder.find_best_route_from_node(rg, n_west, n_east, cfg)["ok"])
		and bool(RoutePathfinder.find_best_route_from_node(rg, n_west, n_s3, cfg)["ok"])
		and bool(RoutePathfinder.find_best_route_from_node(rg, n_n2, n_east, cfg)["ok"]),
		"All primary routes succeed through re-elected compound host"
	)

# Test 8: Mixed-width one-way highway weaving compound (2-lane FF mainline + 1-lane F off/on ramps).
func _test_one_way_highway_ramp_compound() -> void:
	var g := RoadGraph.new()
	var seg_in: RoadSegment = _add_straight(g, Vector3(-50.0, 0.0, 0.0), Vector3(0.0, 0.0, 0.0), "FF")
	var seg_mid: RoadSegment = _add_straight(g, Vector3(0.0, 0.0, 0.0), Vector3(14.0, 0.0, 0.0), "FF")
	var seg_out: RoadSegment = _add_straight(g, Vector3(14.0, 0.0, 0.0), Vector3(64.0, 0.0, 0.0), "FF")
	# 1-lane off-ramp diverging SE from x=0, 1-lane on-ramp merging from NW into x=14
	var seg_off: RoadSegment = _add_straight(g, Vector3(0.0, 0.0, 0.0), Vector3(30.0, 0.0, 26.0), "F")
	var seg_on: RoadSegment = _add_straight(g, Vector3(-16.0, 0.0, -26.0), Vector3(14.0, 0.0, 0.0), "F")

	var n_a: JunctionNode = g.nodes[(g.ports[seg_mid.start_port_id] as ConnectionPort).node_id]
	var n_b: JunctionNode = g.nodes[(g.ports[seg_mid.end_port_id] as ConnectionPort).node_id]
	var host: JunctionNode = n_a if n_a.is_compound_host() else n_b
	var sec: JunctionNode = n_b if host == n_a else n_a

	_expect(host.is_compound_host() and sec.is_compound_secondary(), "Tight one-way highway off/on ramps fuse into 2-node weaving compound")
	_expect(seg_mid.is_swallowed_by_junction, "Internal one-way weaving stub swallowed")
	_expect(host.get_effective_port_ids().size() == 4, "One-way ramp compound exposes 4 external legs")
	_expect(host.boundary_poly.size() >= 3 and not host.is_degenerate, "One-way ramp compound builds valid non-degenerate polygon")
	_expect(host.orphan_entry_count == 0 and host.orphan_exit_count == 0, "One-way ramp compound has zero orphaned entry/exit lanes")

	var cfg := TrafficConfig.new()
	var rg := RouteGraph.new()
	rg.rebuild(g, cfg)
	var sig := TrafficSignalController.new()
	sig.rebuild(g)
	var res := JunctionReservationManager.new()
	res.rebuild(g)

	var n_in: String = (g.ports[seg_in.start_port_id] as ConnectionPort).node_id
	var n_out: String = (g.ports[seg_out.end_port_id] as ConnectionPort).node_id
	var n_off: String = (g.ports[seg_off.end_port_id] as ConnectionPort).node_id
	var n_on: String = (g.ports[seg_on.start_port_id] as ConnectionPort).node_id
	_expect(
		bool(RoutePathfinder.find_best_route_from_node(rg, n_in, n_out, cfg)["ok"])
		and bool(RoutePathfinder.find_best_route_from_node(rg, n_in, n_off, cfg)["ok"])
		and bool(RoutePathfinder.find_best_route_from_node(rg, n_on, n_out, cfg)["ok"]),
		"Mainline-through, mainline->off-ramp, and on-ramp->mainline routes all succeed across one-way compound"
	)
