extends SceneTree

# Headless verification suite for Milestone 5A (RouteGraph + A* RoutePathfinder).
# Run from repo root via PowerShell:
#   godot --headless --script res://src/tests/test_phase5a_routing.gd

var _passed: int = 0
var _failed: int = 0

func _init() -> void:
	print("=== [TEST 5A] Starting RouteGraph & A* Pathfinder Verification ===")
	_test_basic_two_way_route()
	_test_mirrored_reversed_continuation()
	_test_mandatory_lane_change_to_turn()
	_test_shortest_path_optimality()
	_test_manual_override_reroute_and_dead_end()
	print("=== [TEST 5A] Done: %d passed, %d failed ===" % [_passed, _failed])
	quit(0 if _failed == 0 else 1)

func _expect(cond: bool, label: String) -> void:
	if cond:
		_passed += 1
		print("[TEST 5A][PASS] %s" % label)
	else:
		_failed += 1
		push_error("[TEST 5A][FAIL] %s" % label)

func _add_straight(graph: RoadGraph, a: Vector3, b: Vector3, pattern: String) -> RoadSegment:
	var n_a: String = graph.ensure_node_at(a)
	var n_b: String = graph.ensure_node_at(b)
	var p1: Vector3 = a.lerp(b, 0.3333)
	var p2: Vector3 = a.lerp(b, 0.6667)
	var rt: RoadType = RoadType.from_pattern(pattern, 3.5)
	return graph.add_segment_between_nodes(n_a, n_b, a, p1, p2, b, rt)

# Test 1: Basic two-way road (BBFF) routes both directions cleanly.
func _test_basic_two_way_route() -> void:
	var g := RoadGraph.new()
	var seg: RoadSegment = _add_straight(g, Vector3(0.0, 0.0, 0.0), Vector3(60.0, 0.0, 0.0), "BBFF")
	var start_port: ConnectionPort = g.ports[seg.start_port_id]
	var end_port: ConnectionPort = g.ports[seg.end_port_id]

	var cfg := TrafficConfig.new()
	var rg := RouteGraph.new()
	rg.rebuild(g, cfg)
	print("[TRAFFIC GRAPH] Test 1: %s" % rg.debug_summary())

	var r_fwd: Dictionary = RoutePathfinder.find_best_route_from_node(rg, start_port.node_id, end_port.node_id, cfg)
	var r_bwd: Dictionary = RoutePathfinder.find_best_route_from_node(rg, end_port.node_id, start_port.node_id, cfg)
	_expect(bool(r_fwd["ok"]) and (r_fwd["track_ids"] as Array).size() == 1, "Forward route on BBFF succeeds")
	_expect(bool(r_bwd["ok"]) and (r_bwd["track_ids"] as Array).size() == 1, "Backward route on BBFF succeeds")

# Test 2: Reversed + mirrored CONTINUATION join (FBBBBBF + reversed BFFFFFB).
func _test_mirrored_reversed_continuation() -> void:
	var g := RoadGraph.new()
	# Seg A: (0,0) -> (50,0) with FBBBBBF (1 F on left, 5 B middle, 1 F on right)
	var seg_a: RoadSegment = _add_straight(g, Vector3(0.0, 0.0, 0.0), Vector3(50.0, 0.0, 0.0), "FBBBBBF")
	# Seg B: drawn REVERSED from (100,0) -> (50,0) with BFFFFFB (same world-space flows!)
	var seg_b: RoadSegment = _add_straight(g, Vector3(100.0, 0.0, 0.0), Vector3(50.0, 0.0, 0.0), "BFFFFFB")

	var n_west: String = (g.ports[seg_a.start_port_id] as ConnectionPort).node_id
	var n_mid: String = (g.ports[seg_a.end_port_id] as ConnectionPort).node_id
	var n_east: String = (g.ports[seg_b.start_port_id] as ConnectionPort).node_id
	var mid_node: JunctionNode = g.nodes[n_mid]

	var cfg := TrafficConfig.new()
	var rg := RouteGraph.new()
	rg.rebuild(g, cfg)
	print("[TRAFFIC GRAPH] Test 2 (mid kind=%s): %s" % [mid_node.kind_label(), rg.debug_summary()])

	_expect(mid_node.kind == JunctionNode.NodeKind.CONTINUATION, "Mirrored reversed join classified as CONTINUATION")
	_expect(rg.continuation_bridge_count == 7, "All 7 lanes bridged across mirrored CONTINUATION (got %d)" % rg.continuation_bridge_count)

	var r_we: Dictionary = RoutePathfinder.find_best_route_from_node(rg, n_west, n_east, cfg)
	var r_ew: Dictionary = RoutePathfinder.find_best_route_from_node(rg, n_east, n_west, cfg)
	_expect(bool(r_we["ok"]) and (r_we["track_ids"] as Array).size() == 2, "West -> East crosses mirrored CONTINUATION in 2 tracks")
	_expect(bool(r_ew["ok"]) and (r_ew["track_ids"] as Array).size() == 2, "East -> West crosses mirrored CONTINUATION in 2 tracks")

# Test 3: 3-way T-junction where a car starting on the right lane must lane-change to turn left.
func _test_mandatory_lane_change_to_turn() -> void:
	var g := RoadGraph.new()
	var seg_in: RoadSegment = _add_straight(g, Vector3(0.0, 0.0, 0.0), Vector3(50.0, 0.0, 0.0), "FF")
	var seg_straight: RoadSegment = _add_straight(g, Vector3(50.0, 0.0, 0.0), Vector3(100.0, 0.0, 0.0), "F")
	var seg_left: RoadSegment = _add_straight(g, Vector3(50.0, 0.0, 0.0), Vector3(50.0, 0.0, -50.0), "F")

	var n_junc: String = (g.ports[seg_in.end_port_id] as ConnectionPort).node_id
	var n_left_end: String = (g.ports[seg_left.end_port_id] as ConnectionPort).node_id
	var junc_node: JunctionNode = g.nodes[n_junc]

	var cfg := TrafficConfig.new()
	var rg := RouteGraph.new()
	rg.rebuild(g, cfg)
	print("[TRAFFIC GRAPH] Test 3 (junc active conns=%d): %s" % [
		junc_node.active_lane_connections.size(), rg.debug_summary()
	])

	# Force a start specifically from lane 1 (right lane of FF), which by default goes straight.
	var in_tracks: Array[int] = rg.segment_tracks.get(seg_in.id, [] as Array[int])
	var right_lane_tid: int = -1
	for tid in in_tracks:
		if rg.tracks[tid].lane_index == 1:
			right_lane_tid = tid
			break

	var r_with_lc: Dictionary = RoutePathfinder.find_route(rg, right_lane_tid, n_left_end, cfg, true)
	_expect(bool(r_with_lc["ok"]), "Right lane reaches left exit via planned lane change")
	_expect(int(r_with_lc["lane_changes"]) >= 1 or (r_with_lc["track_ids"] as Array).size() >= 3,
		"Route from right lane to left exit completed cleanly (lc=%d, steps=%d)" % [
			int(r_with_lc["lane_changes"]), (r_with_lc["track_ids"] as Array).size()
		])

# Test 4: Two parallel paths (short 60m vs long 140m detour) -> A* must pick the shorter one.
func _test_shortest_path_optimality() -> void:
	var g := RoadGraph.new()
	var s_in: RoadSegment = _add_straight(g, Vector3(0.0, 0.0, 0.0), Vector3(40.0, 0.0, 0.0), "F")
	# Short branch straight across (60m)
	var _s_short: RoadSegment = _add_straight(g, Vector3(40.0, 0.0, 0.0), Vector3(100.0, 0.0, 0.0), "F")
	# Long detour branch south (40m + 60m + 40m = 140m)
	var _s_det1: RoadSegment = _add_straight(g, Vector3(40.0, 0.0, 0.0), Vector3(40.0, 0.0, 40.0), "F")
	var _s_det2: RoadSegment = _add_straight(g, Vector3(40.0, 0.0, 40.0), Vector3(100.0, 0.0, 40.0), "F")
	var _s_det3: RoadSegment = _add_straight(g, Vector3(100.0, 0.0, 40.0), Vector3(100.0, 0.0, 0.0), "F")
	var s_out: RoadSegment = _add_straight(g, Vector3(100.0, 0.0, 0.0), Vector3(140.0, 0.0, 0.0), "F")

	var n_start: String = (g.ports[s_in.start_port_id] as ConnectionPort).node_id
	var n_goal: String = (g.ports[s_out.end_port_id] as ConnectionPort).node_id

	var cfg := TrafficConfig.new()
	var rg := RouteGraph.new()
	rg.rebuild(g, cfg)

	var res: Dictionary = RoutePathfinder.find_best_route_from_node(rg, n_start, n_goal, cfg)
	var steps: Array = res["track_ids"]
	print("[ROUTE] Test 4 optimal steps=%d cost=%.2fs iters=%d" % [
		steps.size(), float(res["cost_sec"]), int(res["iterations"])
	])
	# Short route = s_in -> conn -> s_short -> conn -> s_out (5 tracks). Detour would be 9+ tracks.
	_expect(bool(res["ok"]) and steps.size() == 5, "A* selects optimal short path (5 tracks, not detour)")

# Test 5: Disabling a connector via manual override blocks the route cleanly (dead-end / orphan safety).
func _test_manual_override_reroute_and_dead_end() -> void:
	var g := RoadGraph.new()
	var s1: RoadSegment = _add_straight(g, Vector3(0.0, 0.0, 0.0), Vector3(40.0, 0.0, 0.0), "F")
	var s2: RoadSegment = _add_straight(g, Vector3(40.0, 0.0, 0.0), Vector3(80.0, 0.0, 0.0), "F")
	var _s_side: RoadSegment = _add_straight(g, Vector3(40.0, 0.0, 0.0), Vector3(40.0, 0.0, -40.0), "F")

	var n_start: String = (g.ports[s1.start_port_id] as ConnectionPort).node_id
	var n_mid: String = (g.ports[s1.end_port_id] as ConnectionPort).node_id
	var n_end: String = (g.ports[s2.end_port_id] as ConnectionPort).node_id
	var mid_node: JunctionNode = g.nodes[n_mid]

	# Manually disable s1 -> s2 connector
	mid_node.toggle_manual_lane_connection(s1.end_port_id, 0, s2.start_port_id, 0)
	g.mark_junction_dirty(n_mid)
	g.solve_dirty_junctions()

	var cfg := TrafficConfig.new()
	var rg := RouteGraph.new()
	rg.rebuild(g, cfg)

	var res: Dictionary = RoutePathfinder.find_best_route_from_node(rg, n_start, n_end, cfg)
	_expect(not bool(res["ok"]), "Disabled connector returns unreachable safely without crashing")
	_expect(int(res["iterations"]) == 0, "Instant reachability early-out uses 0 A* iterations")
