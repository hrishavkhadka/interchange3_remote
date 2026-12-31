extends SceneTree

# Headless verification suite for Milestone A:
# Continuation spill-over, non-destructive restore, mirrored lane composition,
# multi-hop swallowing, and order-invariant Pass-1 cutbacks.
# Run from repo root via PowerShell:
#   godot --headless --script res://src/tests/test_milestone_a_spillover.gd

var _passed: int = 0
var _failed: int = 0

func _init() -> void:
	print("=== [TEST MILESTONE A] Starting Continuation Spill-Over Verification ===")
	_test_spillover_and_demolish_restore()
	_test_mirrored_reversed_spillover()
	_test_multihop_continuation_swallow()
	_test_order_invariant_cutbacks()
	print("=== [TEST MILESTONE A] Done: %d passed, %d failed ===" % [_passed, _failed])
	quit(0 if _failed == 0 else 1)

func _expect(cond: bool, label: String) -> void:
	if cond:
		_passed += 1
		print("[TEST A][PASS] %s" % label)
	else:
		_failed += 1
		push_error("[TEST A][FAIL] %s" % label)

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

func _snap_has_id(items: Array[Dictionary], target_id: String) -> bool:
	for item in items:
		if str(item.get("id", "")) == target_id:
			return true
	return false

# Test 1 & 2: Single-hop spill-over swallows stub + CONTINUATION node, routes cleanly,
#             blocks snap/split on swallowed geometry, and restores cleanly on demolish.
func _test_spillover_and_demolish_restore() -> void:
	var g := RoadGraph.new()
	var seg_ab: RoadSegment = _add_straight(g, Vector3(0.0, 0.0, 0.0), Vector3(40.0, 0.0, 0.0), "BBFF")
	var seg_bc: RoadSegment = _add_straight(g, Vector3(40.0, 0.0, 0.0), Vector3(80.0, 0.0, 0.0), "BBFF")

	var n_a: String = (g.ports[seg_ab.start_port_id] as ConnectionPort).node_id
	var n_b: String = (g.ports[seg_ab.end_port_id] as ConnectionPort).node_id
	var n_c: String = (g.ports[seg_bc.end_port_id] as ConnectionPort).node_id
	var b_node: JunctionNode = g.nodes[n_b]
	_expect(b_node.kind == JunctionNode.NodeKind.CONTINUATION, "Setup node B is CONTINUATION")

	# Split B->C at 5.0m east of B (t = 5/40 = 0.125)
	var sp: Dictionary = g.split_segment_at_t(seg_bc.id, 0.125)
	_expect(bool(sp.get("ok", false)) and bool(sp.get("did_split", false)), "Split seg_bc 5m east of B succeeded")
	var n_d: String = str(sp.get("node_id", ""))
	var seg_bd_id: String = str(sp.get("left_seg_id", ""))
	var seg_dc_id: String = str(sp.get("right_seg_id", ""))

	var seg_de: RoadSegment = _add_straight(g, Vector3(45.0, 0.0, 0.0), Vector3(45.0, 0.0, 40.0), "BBFF")
	var n_e: String = (g.ports[seg_de.end_port_id] as ConnectionPort).node_id

	var seg_bd: RoadSegment = g.segments[seg_bd_id]
	var left_port: ConnectionPort = _find_port_for_seg(g, n_d, seg_bd_id)

	_expect(seg_bd.is_swallowed_by_junction and seg_bd.swallowed_by_node_id == n_d, "5m stub seg_bd swallowed by junction D")
	_expect(b_node.is_swallowed_by_junction, "CONTINUATION node B marked swallowed")
	_expect(seg_ab.t_cut_end < 0.999, "Spill-over cutback applied onto far segment seg_ab")
	_expect(left_port != null and left_port.get_effective_segment_id() == seg_ab.id, "Junction D left port resolves to effective seg_ab")
	_expect(not _snap_has_id(g.get_snap_nodes(), n_b), "Swallowed node B hidden from get_snap_nodes()")
	_expect(not _snap_has_id(g.get_snap_segments(), seg_bd_id), "Swallowed stub seg_bd hidden from get_snap_segments()")

	var re_sp: Dictionary = g.split_segment_at_t(seg_bd_id, 0.5)
	_expect(not bool(re_sp.get("did_split", true)) and str(re_sp.get("node_id", "")) == n_d, "Splitting swallowed stub redirects to owner junction D")

	var cfg := TrafficConfig.new()
	var rg := RouteGraph.new()
	rg.rebuild(g, cfg)
	_expect(bool(RoutePathfinder.find_best_route_from_node(rg, n_a, n_c, cfg)["ok"]), "Route A->C succeeds across spill-over")
	_expect(bool(RoutePathfinder.find_best_route_from_node(rg, n_c, n_a, cfg)["ok"]), "Route C->A succeeds across spill-over")
	_expect(bool(RoutePathfinder.find_best_route_from_node(rg, n_a, n_e, cfg)["ok"]), "Route A->E turn succeeds across spill-over")
	_expect(bool(RoutePathfinder.find_best_route_from_node(rg, n_e, n_a, cfg)["ok"]), "Route E->A turn succeeds across spill-over")
	_expect(bool(RoutePathfinder.find_best_route_from_node(rg, n_c, n_e, cfg)["ok"]), "Route C->E turn succeeds")
	_expect(bool(RoutePathfinder.find_best_route_from_node(rg, n_e, n_c, cfg)["ok"]), "Route E->C turn succeeds")

	# Demolish side road -> non-destructive restore
	var removed: bool = g.remove_segment(seg_de.id)
	_expect(removed, "Removed side leg seg_de")
	_expect(not seg_bd.is_swallowed_by_junction, "Stub seg_bd un-swallowed after demolish")
	_expect(not b_node.is_swallowed_by_junction, "Node B un-swallowed after demolish")
	_expect(seg_ab.t_cut_end > 0.999 and seg_bd.t_cut_start < 0.001 and seg_bd.t_cut_end > 0.999, "Cutbacks fully cleared on seg_ab and seg_bd")
	_expect(_snap_has_id(g.get_snap_nodes(), n_b), "Restored node B visible again in get_snap_nodes()")
	_expect(_snap_has_id(g.get_snap_segments(), seg_bd_id), "Restored stub seg_bd visible again in get_snap_segments()")
	_expect(g.segments.has(seg_dc_id), "Far segment seg_dc remains intact after demolish")

	var rg2 := RouteGraph.new()
	rg2.rebuild(g, cfg)
	_expect(bool(RoutePathfinder.find_best_route_from_node(rg2, n_a, n_c, cfg)["ok"]), "Route A->C succeeds after restore")
	_expect(bool(RoutePathfinder.find_best_route_from_node(rg2, n_c, n_a, cfg)["ok"]), "Route C->A succeeds after restore")

# Test 3: Mirrored/reversed continuation (FBBBBBF + reversed BFFFFFB) composes lane indices cleanly.
func _test_mirrored_reversed_spillover() -> void:
	var g := RoadGraph.new()
	var seg_ab: RoadSegment = _add_straight(g, Vector3(0.0, 0.0, 0.0), Vector3(40.0, 0.0, 0.0), "FBBBBBF")
	var seg_cb: RoadSegment = _add_straight(g, Vector3(80.0, 0.0, 0.0), Vector3(40.0, 0.0, 0.0), "BFFFFFB")

	var n_a: String = (g.ports[seg_ab.start_port_id] as ConnectionPort).node_id
	var n_b: String = (g.ports[seg_ab.end_port_id] as ConnectionPort).node_id
	var n_c: String = (g.ports[seg_cb.start_port_id] as ConnectionPort).node_id
	_expect((g.nodes[n_b] as JunctionNode).kind == JunctionNode.NodeKind.CONTINUATION, "Mirrored reversed join B is CONTINUATION")

	# seg_cb runs (80,0)->(40,0); t=0.875 is 5m east of B at (45,0)
	var sp: Dictionary = g.split_segment_at_t(seg_cb.id, 0.875)
	_expect(bool(sp.get("ok", false)) and bool(sp.get("did_split", false)), "Split reversed seg_cb 5m east of B")
	var n_d: String = str(sp.get("node_id", ""))
	var seg_db_id: String = str(sp.get("right_seg_id", ""))
	_add_straight(g, Vector3(45.0, 0.0, 0.0), Vector3(45.0, 0.0, 40.0), "BBFF")

	var seg_db: RoadSegment = g.segments[seg_db_id]
	var west_port: ConnectionPort = _find_port_for_seg(g, n_d, seg_db_id)
	_expect(seg_db.is_swallowed_by_junction, "Reversed stub seg_db swallowed by D")
	_expect(west_port != null and west_port.get_effective_segment_id() == seg_ab.id, "Reversed spill-over lands on seg_ab")
	if west_port != null:
		_expect(int(west_port.effective_lane_map.get(0, -1)) == 6, "Mirrored lane map maps lane 0 -> 6")
		_expect(int(west_port.effective_lane_map.get(6, -1)) == 0, "Mirrored lane map maps lane 6 -> 0")

	var cfg := TrafficConfig.new()
	var rg := RouteGraph.new()
	rg.rebuild(g, cfg)
	_expect(bool(RoutePathfinder.find_best_route_from_node(rg, n_a, n_c, cfg)["ok"]), "Mirrored spill-over route A->C succeeds")
	_expect(bool(RoutePathfinder.find_best_route_from_node(rg, n_c, n_a, cfg)["ok"]), "Mirrored spill-over route C->A succeeds")

# Test 4: Multi-hop continuation chain (two consecutive 3m stubs swallowed together).
func _test_multihop_continuation_swallow() -> void:
	var g := RoadGraph.new()
	var seg_0: RoadSegment = _add_straight(g, Vector3(0.0, 0.0, 0.0), Vector3(40.0, 0.0, 0.0), "BBFF")
	var seg_1: RoadSegment = _add_straight(g, Vector3(40.0, 0.0, 0.0), Vector3(43.0, 0.0, 0.0), "BBFF")
	var seg_2: RoadSegment = _add_straight(g, Vector3(43.0, 0.0, 0.0), Vector3(46.0, 0.0, 0.0), "BBFF")
	var seg_3: RoadSegment = _add_straight(g, Vector3(46.0, 0.0, 0.0), Vector3(86.0, 0.0, 0.0), "BBFF")
	var seg_side: RoadSegment = _add_straight(g, Vector3(46.0, 0.0, 0.0), Vector3(46.0, 0.0, 40.0), "BBFF")

	var n_a: String = (g.ports[seg_0.start_port_id] as ConnectionPort).node_id
	var n_m1: String = (g.ports[seg_1.start_port_id] as ConnectionPort).node_id
	var n_m2: String = (g.ports[seg_2.start_port_id] as ConnectionPort).node_id
	var n_j: String = (g.ports[seg_3.start_port_id] as ConnectionPort).node_id
	var n_c: String = (g.ports[seg_3.end_port_id] as ConnectionPort).node_id
	var n_s: String = (g.ports[seg_side.end_port_id] as ConnectionPort).node_id

	_expect(seg_1.is_swallowed_by_junction and seg_2.is_swallowed_by_junction, "Both 3m continuation stubs swallowed")
	_expect((g.nodes[n_m1] as JunctionNode).is_swallowed_by_junction and (g.nodes[n_m2] as JunctionNode).is_swallowed_by_junction, "Both intermediate CONTINUATION nodes swallowed")

	var west_port: ConnectionPort = _find_port_for_seg(g, n_j, seg_2.id)
	_expect(west_port != null and west_port.get_effective_segment_id() == seg_0.id, "Multi-hop spill-over lands on seg_0")

	var cfg := TrafficConfig.new()
	var rg := RouteGraph.new()
	rg.rebuild(g, cfg)
	_expect(bool(RoutePathfinder.find_best_route_from_node(rg, n_a, n_c, cfg)["ok"]), "Multi-hop straight route A->C succeeds")
	_expect(bool(RoutePathfinder.find_best_route_from_node(rg, n_a, n_s, cfg)["ok"]), "Multi-hop turn route A->S succeeds")

# Test 5: Pass-1 + Pass-3 produces identical cutbacks regardless of side-leg build order.
func _test_order_invariant_cutbacks() -> void:
	var g1 := RoadGraph.new()
	_add_straight(g1, Vector3(0.0, 0.0, 0.0), Vector3(40.0, 0.0, 0.0), "BBFF")
	var mid1: RoadSegment = _add_straight(g1, Vector3(40.0, 0.0, 0.0), Vector3(58.0, 0.0, 0.0), "BBFF")
	_add_straight(g1, Vector3(58.0, 0.0, 0.0), Vector3(98.0, 0.0, 0.0), "BBFF")
	_add_straight(g1, Vector3(40.0, 0.0, 0.0), Vector3(40.0, 0.0, 40.0), "BBFF") # J1 first
	_add_straight(g1, Vector3(58.0, 0.0, 0.0), Vector3(58.0, 0.0, -40.0), "BBFF") # J2 second

	var g2 := RoadGraph.new()
	_add_straight(g2, Vector3(0.0, 0.0, 0.0), Vector3(40.0, 0.0, 0.0), "BBFF")
	var mid2: RoadSegment = _add_straight(g2, Vector3(40.0, 0.0, 0.0), Vector3(58.0, 0.0, 0.0), "BBFF")
	_add_straight(g2, Vector3(58.0, 0.0, 0.0), Vector3(98.0, 0.0, 0.0), "BBFF")
	_add_straight(g2, Vector3(58.0, 0.0, 0.0), Vector3(58.0, 0.0, -40.0), "BBFF") # J2 first
	_add_straight(g2, Vector3(40.0, 0.0, 0.0), Vector3(40.0, 0.0, 40.0), "BBFF") # J1 second

	var p1_start: ConnectionPort = g1.ports[mid1.start_port_id]
	var p1_end: ConnectionPort = g1.ports[mid1.end_port_id]
	var p2_start: ConnectionPort = g2.ports[mid2.start_port_id]
	var p2_end: ConnectionPort = g2.ports[mid2.end_port_id]

	_expect(
		absf(p1_start.cutback_dist - p2_start.cutback_dist) <= 0.05
		and absf(p1_end.cutback_dist - p2_end.cutback_dist) <= 0.05,
		"Shared-segment cutbacks match regardless of build order (g1=[%.2f,%.2f], g2=[%.2f,%.2f])"
		% [p1_start.cutback_dist, p1_end.cutback_dist, p2_start.cutback_dist, p2_end.cutback_dist]
	)
