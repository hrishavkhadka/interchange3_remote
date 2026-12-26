extends SceneTree

# Headless verification for Milestone 5C:
# Two-Stage Junction Reservations, Priority Yielding, Early Per-Conflict Release,
# Exit Spillback + Alternate Exit Switching, and Live-Edit Reservation Safety.
# Run from repo root via PowerShell:
#   godot --headless --import
#   godot --headless --script res://src/tests/test_phase5c_reservations.gd

var _passed: int = 0
var _failed: int = 0

func _init() -> void:
	print("=== [TEST 5C] Starting Junction Reservations & Anti-Gridlock Tests ===")
	_test_four_way_crossing_zero_collisions_and_drain()
	_test_priority_straight_vs_left_turn_yield()
	_test_early_per_conflict_release_inside_junction()
	_test_spillback_alternate_exit_lane_switch()
	_test_live_edit_safety_with_active_reservations()
	print("=== [TEST 5C] Done: %d passed, %d failed ===" % [_passed, _failed])
	quit(0 if _failed == 0 else 1)

func _expect(cond: bool, label: String) -> void:
	if cond:
		_passed += 1
		print("[TEST 5C][PASS] %s" % label)
	else:
		_failed += 1
		push_error("[TEST 5C][FAIL] %s" % label)

func _add_straight(graph: RoadGraph, a: Vector3, b: Vector3, pattern: String) -> RoadSegment:
	var n_a: String = graph.ensure_node_at(a)
	var n_b: String = graph.ensure_node_at(b)
	var p1: Vector3 = a.lerp(b, 0.3333)
	var p2: Vector3 = a.lerp(b, 0.6667)
	var rt: RoadType = RoadType.from_pattern(pattern, 3.5)
	return graph.add_segment_between_nodes(n_a, n_b, a, p1, p2, b, rt)

func _build_four_way_cross() -> Dictionary:
	var g := RoadGraph.new()
	var c := Vector3(50.0, 0.0, 50.0)
	var s_w: RoadSegment = _add_straight(g, Vector3(0.0, 0.0, 50.0), c, "BF")
	var s_e: RoadSegment = _add_straight(g, c, Vector3(100.0, 0.0, 50.0), "BF")
	var s_n: RoadSegment = _add_straight(g, Vector3(50.0, 0.0, 0.0), c, "BF")
	var s_s: RoadSegment = _add_straight(g, c, Vector3(50.0, 0.0, 100.0), "BF")
	var center_nid: String = (g.ports[s_w.end_port_id] as ConnectionPort).node_id
	return {"graph": g, "center": center_nid, "w": s_w, "e": s_e, "n": s_n, "s": s_s}

func _test_four_way_crossing_zero_collisions_and_drain() -> void:
	var net: Dictionary = _build_four_way_cross()
	var g: RoadGraph = net["graph"]

	var sim := TrafficSimulation.new()
	sim.spawner.spawn_rate_per_sec = 5.0
	sim.spawner.max_total_spawns = 40
	sim.rebuild_from_graph(g)
	sim.running = true

	var double_lock_seen: bool = false
	var cross_collision_seen: bool = false
	var min_cross_dist: float = INF
	var ticks_used: int = 0

	for tick in range(5400): # up to 90s simulated time for 40 cars on single-lane 4-way
		ticks_used = tick + 1
		sim.step(1.0 / 60.0)
		if sim.reservations.has_conflicting_double_lock():
			double_lock_seen = true

		# Check pairwise distance between any two vehicles simultaneously on DIFFERENT connectors
		var in_junc: Array[VehicleAgent] = []
		for v in sim.vehicles:
			var tr: LaneTrack = sim.route_graph.get_track(v.current_track_id())
			if tr != null and tr.kind == LaneTrack.TrackKind.JUNCTION_CONNECTOR:
				in_junc.append(v)
		for i in range(in_junc.size()):
			for j in range(i + 1, in_junc.size()):
				var va: VehicleAgent = in_junc[i]
				var vb: VehicleAgent = in_junc[j]
				var tra: LaneTrack = sim.route_graph.get_track(va.current_track_id())
				var trb: LaneTrack = sim.route_graph.get_track(vb.current_track_id())
				if tra.conn_key == trb.conn_key:
					continue
				var d: float = va.world_pos.distance_to(vb.world_pos)
				if d < min_cross_dist:
					min_cross_dist = d
				if d < 2.0:
					cross_collision_seen = true

		if sim.total_spawned >= 40 and sim.vehicles.is_empty():
			break

	print("[TEST 5C] Test 1 (4-way): %s granted=%d min_cross_dist=%.2fm drain_time=%.1fs" % [
		sim.debug_summary(), sim.reservations.total_reservations_granted, min_cross_dist, float(ticks_used) / 60.0
	])
	for rem_v in sim.vehicles:
		var ctr: LaneTrack = sim.route_graph.get_track(rem_v.current_track_id())
		var clen: float = ctr.length if ctr != null else 0.0
		print("  [LINGERING] id=%d tid=%d->%d s=%.2f/%.2f v=%.2f committed=%s wait=%.1f held=%d" % [
			rem_v.id, rem_v.current_track_id(), rem_v.next_track_id(), rem_v.s, clen,
			rem_v.speed, str(rem_v.is_committed_to_junction), rem_v.junction_wait_time, rem_v.held_conflict_ids.size()
		])
	_expect(not double_lock_seen, "Zero conflicting double-locks across 4-way intersection")
	_expect(not cross_collision_seen, "Zero cross-connector collisions inside junction (min=%.2fm)" % min_cross_dist)
	_expect(sim.total_cleared == 40 and sim.vehicles.is_empty(),
		"All 40 vehicles drained cleanly through 4-way without deadlock (rem=%d)" % sim.vehicles.size())
	_expect(sim.reservations.get_active_reservation_count() == 0,
		"Zero leaked reservations after all vehicles cleared")

func _test_priority_straight_vs_left_turn_yield() -> void:
	var net: Dictionary = _build_four_way_cross()
	var g: RoadGraph = net["graph"]
	var s_w: RoadSegment = net["w"]
	var s_e: RoadSegment = net["e"]
	var s_s: RoadSegment = net["s"]

	var n_west: String = (g.ports[s_w.start_port_id] as ConnectionPort).node_id
	var n_east: String = (g.ports[s_e.end_port_id] as ConnectionPort).node_id
	var n_south: String = (g.ports[s_s.end_port_id] as ConnectionPort).node_id

	var sim := TrafficSimulation.new()
	sim.spawner.spawn_rate_per_sec = 0.0
	sim.rebuild_from_graph(g)
	sim.running = true

	# Spawn Car 1: West -> East (straight PRIORITY, 0 deg turn)
	# Spawn Car 2: East -> South (left turn YIELD, 90 deg turn crossing West -> East)
	var ok1: bool = sim.try_spawn_between(n_west, n_east)
	var ok2: bool = sim.try_spawn_between(n_east, n_south)
	_expect(ok1 and ok2 and sim.vehicles.size() == 2, "Spawned straight PRIORITY and turning YIELD vehicles")

	var v_straight: VehicleAgent = sim.vehicles[0]
	var v_turn: VehicleAgent = sim.vehicles[1]
	# Position both approaching the junction simultaneously at cruising speed
	var tr_s: LaneTrack = sim.route_graph.get_track(v_straight.current_track_id())
	var tr_t: LaneTrack = sim.route_graph.get_track(v_turn.current_track_id())
	v_straight.s = maxf(0.0, tr_s.length - 18.0)
	v_straight.speed = 11.0
	v_turn.s = maxf(0.0, tr_t.length - 12.0)
	v_turn.speed = 9.0
	v_straight.sync_world_pose(sim.route_graph)
	v_turn.sync_world_pose(sim.route_graph)

	var turn_yielded: bool = false
	var first_in_junc: int = -1
	for _tick in range(900):
		sim.step(1.0 / 60.0)
		if v_turn.state == VehicleAgent.DriveState.YIELDING or v_turn.state == VehicleAgent.DriveState.APPROACHING_JUNCTION:
			turn_yielded = true
		if first_in_junc < 0:
			var ts_cur: LaneTrack = sim.route_graph.get_track(v_straight.current_track_id())
			var tt_cur: LaneTrack = sim.route_graph.get_track(v_turn.current_track_id())
			if ts_cur != null and ts_cur.kind == LaneTrack.TrackKind.JUNCTION_CONNECTOR:
				first_in_junc = v_straight.id
			elif tt_cur != null and tt_cur.kind == LaneTrack.TrackKind.JUNCTION_CONNECTOR:
				first_in_junc = v_turn.id
		if sim.vehicles.is_empty():
			break

	print("[TEST 5C] Test 2 (priority): first_in=%d (straight=%d) turn_yielded=%s cleared=%d" % [
		first_in_junc, v_straight.id, str(turn_yielded), sim.total_cleared
	])
	_expect(first_in_junc == v_straight.id and turn_yielded,
		"Straight PRIORITY vehicle entered first while turning vehicle yielded cleanly")
	_expect(sim.total_cleared == 2, "Both straight and yielding vehicles completed route cleanly")
	
func _test_early_per_conflict_release_inside_junction() -> void:
	var net: Dictionary = _build_four_way_cross()
	var g: RoadGraph = net["graph"]
	var s_w: RoadSegment = net["w"]
	var s_e: RoadSegment = net["e"]
	var n_west: String = (g.ports[s_w.start_port_id] as ConnectionPort).node_id
	var n_east: String = (g.ports[s_e.end_port_id] as ConnectionPort).node_id

	var sim := TrafficSimulation.new()
	sim.spawner.spawn_rate_per_sec = 0.0
	sim.rebuild_from_graph(g)
	sim.running = true

	sim.try_spawn_between(n_west, n_east)
	var v: VehicleAgent = sim.vehicles[0]
	var max_held: int = 0
	var released_before_exit: bool = false

	for _tick in range(720):
		sim.step(1.0 / 60.0)
		var cur_tr: LaneTrack = sim.route_graph.get_track(v.current_track_id())
		if cur_tr != null and cur_tr.kind == LaneTrack.TrackKind.JUNCTION_CONNECTOR:
			if v.held_conflict_ids.size() > max_held:
				max_held = v.held_conflict_ids.size()
			elif max_held > 0 and v.held_conflict_ids.size() < max_held and v.s < cur_tr.length - 0.1:
				released_before_exit = true
		if sim.vehicles.is_empty():
			break

	print("[TEST 5C] Test 3 (early release): max_held=%d released_early=%s" % [max_held, str(released_before_exit)])
	_expect(max_held >= 1 and released_before_exit,
		"Individual conflict locks released early after rear bumper cleared crossing")

func _test_spillback_alternate_exit_lane_switch() -> void:
	var g := RoadGraph.new()
	var s_in: RoadSegment = _add_straight(g, Vector3(0.0, 0.0, 0.0), Vector3(45.0, 0.0, 0.0), "F")
	var s_out: RoadSegment = _add_straight(g, Vector3(45.0, 0.0, 0.0), Vector3(110.0, 0.0, 0.0), "FF")
	var j_nid: String = (g.ports[s_in.end_port_id] as ConnectionPort).node_id
	var j_node: JunctionNode = g.nodes[j_nid]
	var n_start: String = (g.ports[s_in.start_port_id] as ConnectionPort).node_id
	var n_end: String = (g.ports[s_out.end_port_id] as ConnectionPort).node_id

	# Ensure incoming lane connects to BOTH exit lanes (0 and 1) so an alternate exit exists
	for conn in j_node.all_lane_connections:
		var ckey: String = LaneConnectorAlgo.make_connection_key(
			str(conn["from_port_id"]), int(conn["from_lane"]),
			str(conn["to_port_id"]), int(conn["to_lane"])
		)
		j_node.set_connection_override(ckey, true, bool(conn.get("is_default_active", false)))
	JunctionSolver.solve_junction(j_node, g)

	var sim := TrafficSimulation.new()
	sim.spawner.spawn_rate_per_sec = 0.0
	sim.rebuild_from_graph(g)
	sim.running = true

	# Spawn vehicle heading n_start -> n_end, then park a stationary blocker right at the start of its planned exit lane!
	sim.try_spawn_between(n_start, n_end)
	var v_main: VehicleAgent = sim.vehicles[0]
	var planned_exit_tid: int = v_main.route_track_ids[2]
	var blocker := VehicleAgent.new()
	blocker.id = 999
	blocker.target_node_id = n_end
	blocker.route_track_ids = [planned_exit_tid] as Array[int]
	blocker.step_idx = 0
	blocker.s = 2.5
	blocker.speed = 0.0
	blocker.sync_world_pose(sim.route_graph)
	sim.vehicles.append(blocker)

	# Freeze the blocker at s=2.5 while v_main approaches so spillback is guaranteed
	for _tick in range(720):
		blocker.s = 2.5
		blocker.speed = 0.0
		sim.step(1.0 / 60.0)
		if sim.total_cleared >= 1:
			break

	print("[TEST 5C] Test 4 (alt exit): switches=%d cleared=%d" % [sim.total_alt_exit_switches, sim.total_cleared])
	_expect(sim.total_alt_exit_switches >= 1,
		"Switched to open sibling exit connector on exit-lane spillback (%d)" % sim.total_alt_exit_switches)
	_expect(sim.total_cleared >= 1, "Bypassed spilled-back lane and completed route cleanly")

func _test_live_edit_safety_with_active_reservations() -> void:
	var net: Dictionary = _build_four_way_cross()
	var g: RoadGraph = net["graph"]
	var s_s: RoadSegment = net["s"]

	var sim := TrafficSimulation.new()
	sim.spawner.spawn_rate_per_sec = 8.0
	sim.spawner.max_total_spawns = 0
	sim.rebuild_from_graph(g)
	sim.running = true

	# Run until multiple reservations are actively held
	var saw_active_res: bool = false
	for _tick in range(420):
		sim.step(1.0 / 60.0)
		if sim.reservations.get_active_reservation_count() >= 1:
			saw_active_res = true
			break

	# Demolish south leg mid-reservation and rebuild!
	g.remove_segment(s_s.id)
	sim.rebuild_from_graph(g)
	var double_lock: bool = false
	for _tick in range(180):
		sim.step(1.0 / 60.0)
		if sim.reservations.has_conflicting_double_lock():
			double_lock = true

	print("[TEST 5C] Test 5 (live edit): saw_active=%s after=%s" % [str(saw_active_res), sim.debug_summary()])
	_expect(saw_active_res, "Observed active junction reservations prior to live edit")
	_expect(not double_lock and sim.vehicles.size() > 0,
		"Live demolish mid-reservation preserved traffic cleanly with zero double-locks")
