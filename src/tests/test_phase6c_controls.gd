extends SceneTree

# =============================================================================
# Phase 6C Headless Verification Suite
# Tests:
#   1. Keep-Clear OFF holds outside blocked junction; ON allows box entry &
#      Case 3 deadlock guard prevents telescoping while exit blocker is held.
#   2. Keep-Clear ON still prefers open sibling exit connector before entering
#      a backed-up lane.
#   3. No-Lane-Change segment toggle removes lane-change links & forbids
#      overtakes; toggling back ON restores links and allows clean overtaking.
#   4. Segment split preserves allow_lane_changes; snapshot & Undo/Redo preserve
#      both allow_lane_changes and allow_enter_blocked.
# =============================================================================

var _passed: int = 0
var _failed: int = 0
var _seq: int = 1

func _init() -> void:
	print("=== Phase 6C Controls Verification (Keep-Clear & No-Lane-Change) ===")
	_test_keep_clear_and_case3_guard()
	_test_keep_clear_still_prefers_open_sibling()
	_test_no_lane_change_enforcement()
	_test_split_and_snapshot_undo_redo()
	print("=== Phase 6C Result: %d passed, %d failed ===" % [_passed, _failed])
	quit(0 if _failed == 0 else 1)

func _expect(cond: bool, msg: String) -> void:
	if cond:
		_passed += 1
		print("[TEST 6C][PASS] ", msg)
	else:
		_failed += 1
		push_error("[TEST 6C][FAIL] " + msg)

# =============================================================================
# Graph Helpers (Direct, Signature-Safe Construction)
# =============================================================================

func _make_node(g: RoadGraph, pos: Vector3) -> JunctionNode:
	var n := JunctionNode.new()
	n.id = "t_node_%d" % _seq
	_seq += 1
	n.anchor_pos = Vector3(pos.x, 0.05, pos.z)
	n.kind = JunctionNode.NodeKind.ORPHAN
	g.nodes[n.id] = n
	return n

func _connect_straight(g: RoadGraph, n_start: JunctionNode, n_end: JunctionNode, pattern: String) -> RoadSegment:
	var sid: String = "t_seg_%d" % _seq
	_seq += 1
	var p_start_id: String = "t_port_%d" % _seq
	_seq += 1
	var p_end_id: String = "t_port_%d" % _seq
	_seq += 1

	var ps := ConnectionPort.new()
	ps.id = p_start_id
	ps.node_id = n_start.id
	ps.segment_id = sid
	ps.is_start = true
	ps.world_pos = n_start.anchor_pos
	ps.offset_mode = ConnectionPort.OffsetMode.CENTER
	ps.local_offset_xz = Vector2.ZERO
	g.ports[ps.id] = ps
	n_start.port_ids.append(ps.id)

	var pe := ConnectionPort.new()
	pe.id = p_end_id
	pe.node_id = n_end.id
	pe.segment_id = sid
	pe.is_start = false
	pe.world_pos = n_end.anchor_pos
	pe.offset_mode = ConnectionPort.OffsetMode.CENTER
	pe.local_offset_xz = Vector2.ZERO
	g.ports[pe.id] = pe
	n_end.port_ids.append(pe.id)

	var seg := RoadSegment.new()
	seg.id = sid
	seg.road_type = RoadType.from_pattern(pattern, 3.5)
	seg.p0 = n_start.anchor_pos
	seg.p3 = n_end.anchor_pos
	seg.p1 = seg.p0.lerp(seg.p3, 1.0 / 3.0)
	seg.p2 = seg.p0.lerp(seg.p3, 2.0 / 3.0)
	seg.start_port_id = ps.id
	seg.end_port_id = pe.id
	seg.rebuild_lut()
	g.segments[seg.id] = seg
	return seg

func _finalize_graph(g: RoadGraph) -> void:
	for n_item in g.nodes.values():
		var n: JunctionNode = n_item
		var deg: int = n.port_ids.size()
		if deg == 0:
			n.kind = JunctionNode.NodeKind.ORPHAN
		elif deg == 1:
			n.kind = JunctionNode.NodeKind.ENDPOINT
		elif deg == 2:
			n.kind = JunctionNode.NodeKind.CONTINUATION
		else:
			n.kind = JunctionNode.NodeKind.JUNCTION
	g.solve_all_junctions()

func _spawn_with_cooldown(sim: TrafficSimulation, src_id: String, dst_id: String, hold_vehicles: Array[Dictionary]) -> VehicleAgent:
	var before_cnt: int = sim.vehicles.size()
	for _i in range(240):
		if sim.try_spawn_between(src_id, dst_id) and sim.vehicles.size() > before_cnt:
			return sim.vehicles[sim.vehicles.size() - 1]
		sim.step(1.0 / 60.0)
		for h in hold_vehicles:
			var hv: VehicleAgent = h["v"]
			hv.step_idx = int(h["step_idx"])
			hv.s = float(h["s"])
			hv.speed = 0.0
			hv.stuck_timer = 0.0
			hv.sync_world_pose(sim.route_graph)
	return null

# =============================================================================
# Test 1: Keep-Clear Override + Case 3 Deadlock Guard
# =============================================================================

func _test_keep_clear_and_case3_guard() -> void:
	var g := RoadGraph.new()
	var n_c: JunctionNode = _make_node(g, Vector3(0.0, 0.0, 0.0))
	var n_w: JunctionNode = _make_node(g, Vector3(-70.0, 0.0, 0.0))
	var n_e: JunctionNode = _make_node(g, Vector3(70.0, 0.0, 0.0))
	var n_n: JunctionNode = _make_node(g, Vector3(0.0, 0.0, -70.0))
	var n_s: JunctionNode = _make_node(g, Vector3(0.0, 0.0, 70.0))
	_connect_straight(g, n_w, n_c, "FB")
	_connect_straight(g, n_c, n_e, "FB")
	_connect_straight(g, n_n, n_c, "FB")
	_connect_straight(g, n_c, n_s, "FB")
	_finalize_graph(g)

	var sim := TrafficSimulation.new()
	sim.spawner.spawn_rate_per_sec = 0.0
	sim.rebuild_from_graph(g)
	sim.running = true

	var ok_b: bool = sim.try_spawn_between(n_w.id, n_e.id)
	_expect(ok_b and sim.vehicles.size() == 1, "Test 1: Spawned exit blocker vehicle")
	if not ok_b:
		return
	var v_block: VehicleAgent = sim.vehicles[0]
	_expect(v_block.route_track_ids.size() >= 3, "Test 1: Blocker route traverses junction connector + exit track")
	if v_block.route_track_ids.size() < 3:
		return

	# Park blocker right at start of East exit track so exit lane is backed up
	v_block.step_idx = 2
	v_block.s = 3.0
	v_block.speed = 0.0
	v_block.stuck_timer = 0.0
	v_block.sync_world_pose(sim.route_graph)

	var v_test: VehicleAgent = _spawn_with_cooldown(
		sim, n_w.id, n_e.id, [{"v": v_block, "step_idx": 2, "s": 3.0}]
	)
	_expect(v_test != null, "Test 1: Spawned approaching test vehicle")
	if v_test == null:
		return

	var w_tr: LaneTrack = sim.route_graph.get_track(v_test.current_track_id())
	v_test.s = maxf(0.0, w_tr.length - 18.0)
	v_test.speed = 8.0
	v_test.stuck_timer = 0.0
	v_test.sync_world_pose(sim.route_graph)

	# Part A: allow_enter_blocked == false -> must stay outside junction box
	var entered_when_off: bool = false
	for _t in range(300):
		sim.step(1.0 / 60.0)
		v_block.step_idx = 2
		v_block.s = 3.0
		v_block.speed = 0.0
		v_block.stuck_timer = 0.0
		v_block.sync_world_pose(sim.route_graph)
		var tr_now: LaneTrack = sim.route_graph.get_track(v_test.current_track_id())
		if tr_now != null and tr_now.kind == LaneTrack.TrackKind.JUNCTION_CONNECTOR:
			entered_when_off = true
	_expect(not entered_when_off, "Test 1: Keep-Clear OFF held vehicle outside blocked junction")

	# Part B: flip allow_enter_blocked == true -> enters box and Case 3 never telescopes into blocker
	n_c.allow_enter_blocked = true
	var entered_when_on: bool = false
	var min_bumper_sep: float = INF
	for _t in range(840): # 14s (> 10s deadlock_first_wait_sec)
		sim.step(1.0 / 60.0)
		v_block.step_idx = 2
		v_block.s = 3.0
		v_block.speed = 0.0
		v_block.stuck_timer = 0.0
		v_block.sync_world_pose(sim.route_graph)
		var tr_now: LaneTrack = sim.route_graph.get_track(v_test.current_track_id())
		if tr_now != null and tr_now.kind == LaneTrack.TrackKind.JUNCTION_CONNECTOR:
			entered_when_on = true
		var center_d: float = Geom2D.xz(v_test.world_pos).distance_to(Geom2D.xz(v_block.world_pos))
		var bumper_sep: float = center_d - 0.5 * (v_test.length + v_block.length)
		if bumper_sep < min_bumper_sep:
			min_bumper_sep = bumper_sep

	_expect(entered_when_on, "Test 1: Keep-Clear ON allowed vehicle to enter junction box")
	_expect(min_bumper_sep > 0.4, "Test 1: Queued box vehicle maintained safe bumper gap (min=%.2fm)" % min_bumper_sep)
	_expect(v_test.deadlock_recoveries == 0, "Test 1: Case 3 deadlock guard prevented telescoping nudge (recoveries=%d)" % v_test.deadlock_recoveries)

	# Part C: Release blocker -> both vehicles drain cleanly
	for _t in range(900):
		sim.step(1.0 / 60.0)
		if sim.vehicles.is_empty():
			break
	_expect(sim.total_cleared == 2 and sim.vehicles.is_empty(), "Test 1: Both vehicles drained cleanly once exit cleared")

# =============================================================================
# Test 2: Keep-Clear ON Still Prefers Open Sibling Exit Connector
# =============================================================================

func _test_keep_clear_still_prefers_open_sibling() -> void:
	var g := RoadGraph.new()
	var n_c: JunctionNode = _make_node(g, Vector3(0.0, 0.0, 0.0))
	var n_w: JunctionNode = _make_node(g, Vector3(-70.0, 0.0, 0.0))
	var n_e: JunctionNode = _make_node(g, Vector3(70.0, 0.0, 0.0))
	_connect_straight(g, n_w, n_c, "F")
	_connect_straight(g, n_c, n_e, "FF")
	_finalize_graph(g)
	n_c.allow_enter_blocked = true

	var sim := TrafficSimulation.new()
	sim.spawner.spawn_rate_per_sec = 0.0
	sim.rebuild_from_graph(g)
	sim.running = true

	var ok1: bool = sim.try_spawn_between(n_w.id, n_e.id)
	_expect(ok1 and sim.vehicles.size() == 1, "Test 2: Spawned blocker on F->FF transition")
	if not ok1 or sim.vehicles[0].route_track_ids.size() < 3:
		return
	var v_block: VehicleAgent = sim.vehicles[0]
	var blocked_exit_tid: int = v_block.route_track_ids[2]
	v_block.step_idx = 2
	v_block.s = 3.0
	v_block.speed = 0.0
	v_block.sync_world_pose(sim.route_graph)

	var v_test: VehicleAgent = _spawn_with_cooldown(
		sim, n_w.id, n_e.id, [{"v": v_block, "step_idx": 2, "s": 3.0}]
	)
	_expect(v_test != null, "Test 2: Spawned approaching vehicle")
	if v_test == null or v_test.route_track_ids.size() < 3:
		return

	# Ensure v_test initially targets the blocked exit lane so sibling switching is exercised
	if v_test.route_track_ids[2] != blocked_exit_tid:
		v_block.route_track_ids[2] = v_test.route_track_ids[2]
		blocked_exit_tid = v_test.route_track_ids[2]
		v_block.step_idx = 2
		v_block.s = 3.0
		v_block.sync_world_pose(sim.route_graph)

	var w_tr: LaneTrack = sim.route_graph.get_track(v_test.current_track_id())
	v_test.s = maxf(0.0, w_tr.length - 22.0)
	v_test.speed = 9.0
	v_test.sync_world_pose(sim.route_graph)

	for _t in range(900):
		sim.step(1.0 / 60.0)
		v_block.step_idx = 2
		v_block.s = 3.0
		v_block.speed = 0.0
		v_block.stuck_timer = 0.0
		v_block.sync_world_pose(sim.route_graph)
		if sim.total_cleared >= 1:
			break

	_expect(sim.total_alt_exit_switches >= 1, "Test 2: Keep-Clear ON switched to open sibling exit first (switches=%d)" % sim.total_alt_exit_switches)
	_expect(sim.total_cleared >= 1, "Test 2: Test vehicle bypassed blocked lane and cleared route")
	
	
# =============================================================================
# Test 3: No-Lane-Change Enforcement
# =============================================================================

func _test_no_lane_change_enforcement() -> void:
	var g := RoadGraph.new()
	var n_w: JunctionNode = _make_node(g, Vector3(-80.0, 0.0, 0.0))
	var n_e: JunctionNode = _make_node(g, Vector3(80.0, 0.0, 0.0))
	var seg: RoadSegment = _connect_straight(g, n_w, n_e, "FF")
	seg.allow_lane_changes = false
	_finalize_graph(g)

	var sim := TrafficSimulation.new()
	sim.spawner.spawn_rate_per_sec = 0.0
	sim.rebuild_from_graph(g)
	sim.running = true

	_expect(sim.route_graph.lane_change_link_count == 0, "Test 3: Locked FF segment produces 0 lane-change links")

	var ok1: bool = sim.try_spawn_between(n_w.id, n_e.id)
	_expect(ok1 and sim.vehicles.size() == 1, "Test 3: Spawned slow lead vehicle")
	if not ok1:
		return
	var v_slow: VehicleAgent = sim.vehicles[0]
	var lane0_tid: int = v_slow.current_track_id()
	v_slow.s = 40.0
	v_slow.speed = 2.0
	v_slow.sync_world_pose(sim.route_graph)

	var v_fast: VehicleAgent = _spawn_with_cooldown(
		sim, n_w.id, n_e.id, [{"v": v_slow, "step_idx": 0, "s": 40.0}]
	)
	_expect(v_fast != null, "Test 3: Spawned faster trailing vehicle")
	if v_fast == null:
		return

	# Place both vehicles on the exact same lane so v_fast wants to overtake v_slow
	v_fast.route_track_ids = [lane0_tid] as Array[int]
	v_fast.step_idx = 0
	v_fast.s = 12.0
	v_fast.speed = 11.0
	v_fast.sync_world_pose(sim.route_graph)

	v_slow.s = 36.0
	v_slow.speed = 2.0
	v_slow.sync_world_pose(sim.route_graph)

	for _t in range(240): # 4s locked
		sim.step(1.0 / 60.0)
		if sim.vehicles.has(v_slow):
			v_slow.speed = minf(v_slow.speed, 2.0)

	_expect(sim.total_lane_changes == 0, "Test 3: Zero lane changes occurred while segment was locked")

	# Unlock lane changes mid-run & rebuild non-destructively -> fast car should overtake
	seg.allow_lane_changes = true
	sim.rebuild_from_graph(g)
	_expect(sim.route_graph.lane_change_link_count == 2, "Test 3: Unlocking FF segment restored 2 lane-change links")

	for _t in range(480): # up to 8s unlocked
		sim.step(1.0 / 60.0)
		if sim.vehicles.has(v_slow):
			v_slow.speed = minf(v_slow.speed, 2.0)
		if sim.total_lane_changes >= 1:
			break

	_expect(sim.total_lane_changes >= 1, "Test 3: Fast vehicle cleanly overtook once segment unlocked (LC=%d)" % sim.total_lane_changes)

# =============================================================================
# Test 4: Split Preservation & Snapshot / Undo-Redo Round-Trip
# =============================================================================

func _test_split_and_snapshot_undo_redo() -> void:
	var g := RoadGraph.new()
	var n_w: JunctionNode = _make_node(g, Vector3(-60.0, 0.0, 0.0))
	var n_e: JunctionNode = _make_node(g, Vector3(60.0, 0.0, 0.0))
	var seg: RoadSegment = _connect_straight(g, n_w, n_e, "FF")
	_finalize_graph(g)

	seg.allow_lane_changes = false
	n_w.allow_enter_blocked = true

	# Snapshot round-trip
	var snap: Dictionary = g.to_snapshot()
	var g2 := RoadGraph.new()
	g2.from_snapshot(snap)
	var seg2: RoadSegment = g2.segments.get(seg.id)
	var nw2: JunctionNode = g2.nodes.get(n_w.id)
	_expect(seg2 != null and seg2.allow_lane_changes == false, "Test 4: Snapshot preserved segment allow_lane_changes=false")
	_expect(nw2 != null and nw2.allow_enter_blocked == true, "Test 4: Snapshot preserved junction allow_enter_blocked=true")

	# Undo / Redo round-trip
	g.push_undo_snapshot()
	seg.allow_lane_changes = true
	n_w.allow_enter_blocked = false
	var did_undo: bool = g.undo()
	var seg_after_undo: RoadSegment = g.segments.get(seg.id)
	var nw_after_undo: JunctionNode = g.nodes.get(n_w.id)
	_expect(did_undo and seg_after_undo.allow_lane_changes == false and nw_after_undo.allow_enter_blocked == true,
		"Test 4: Undo restored allow_lane_changes and allow_enter_blocked")

	var did_redo: bool = g.redo()
	var seg_after_redo: RoadSegment = g.segments.get(seg.id)
	var nw_after_redo: JunctionNode = g.nodes.get(n_w.id)
	_expect(did_redo and seg_after_redo.allow_lane_changes == true and nw_after_redo.allow_enter_blocked == false,
		"Test 4: Redo re-applied allow_lane_changes and allow_enter_blocked")

	# Split preservation
	seg_after_redo.allow_lane_changes = false
	var split_res: Dictionary = g.split_segment_at_t(seg_after_redo.id, 0.5)
	_expect(bool(split_res.get("ok", false)) and bool(split_res.get("did_split", false)), "Test 4: Segment split succeeded")
	var left_s: RoadSegment = g.segments.get(str(split_res.get("left_seg_id", "")))
	var right_s: RoadSegment = g.segments.get(str(split_res.get("right_seg_id", "")))
	_expect(left_s != null and right_s != null and not left_s.allow_lane_changes and not right_s.allow_lane_changes,
		"Test 4: Both split sub-segments inherited allow_lane_changes=false")
