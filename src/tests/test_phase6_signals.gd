extends SceneTree

# Headless verification for Phase 6 (Signs + Regular Traffic Lights):
#   1. Yield / Stop sign priority + conflict-free connector bypass
#   2. All-Way STOP strict FIFO ordering + full halt dwell
#   3. Regular Traffic Lights cycling, Start Buffer, Always Green, zero STUCK on RED, full wave drain
#   4. Instant-RED dilemma grace (unable to brake) & committed non-revocation
#   5. Snapshot serialization, Undo/Redo, edit-time pruning & unassigned connector checks
#
# Run from repo root via PowerShell:
#   godot --headless --import
#   godot --headless --script res://src/tests/test_phase6_signals.gd

var _passed: int = 0
var _failed: int = 0

func _init() -> void:
	print("=== [TEST 6] Starting Signs & Regular Traffic Lights Tests ===")
	_test_stop_yield_priority_and_conflict_free_bypass()
	_test_all_way_stop_fifo()
	_test_regular_lights_cycle_buffer_always_green_and_drain()
	_test_instant_red_dilemma_grace_and_red_hold()
	_test_serialization_undo_redo_and_edit_pruning()
	print("=== [TEST 6] Done: %d passed, %d failed ===" % [_passed, _failed])
	quit(0 if _failed == 0 else 1)

func _expect(cond: bool, label: String) -> void:
	if cond:
		_passed += 1
		print("[TEST 6][PASS] %s" % label)
	else:
		_failed += 1
		push_error("[TEST 6][FAIL] %s" % label)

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

func _find_conn_key(node: JunctionNode, from_pid: String, to_pid: String) -> String:
	for conn in node.active_lane_connections:
		if str(conn["from_port_id"]) == from_pid and str(conn["to_port_id"]) == to_pid:
			return LaneConnectorAlgo.make_connection_key(
				from_pid, int(conn["from_lane"]), to_pid, int(conn["to_lane"])
			)
	return ""

func _test_stop_yield_priority_and_conflict_free_bypass() -> void:
	# Build a 4-leg merge where:
	#   West (F)  -> East (FF lane 0)   [MERGES with North -> conflicting]
	#   North (F) -> East (FF lane 0)   [MERGES with West  -> conflicting]
	#   South (F) -> East (FF lane 1)   [DEDICATED lane    -> zero blocking conflicts]
	var g := RoadGraph.new()
	var c := Vector3(50.0, 0.0, 50.0)
	var s_w: RoadSegment = _add_straight(g, Vector3(0.0, 0.0, 50.0), c, "F")
	var s_n: RoadSegment = _add_straight(g, Vector3(50.0, 0.0, 0.0), c, "F")
	var s_s: RoadSegment = _add_straight(g, Vector3(50.0, 0.0, 100.0), c, "F")
	var s_e: RoadSegment = _add_straight(g, c, Vector3(100.0, 0.0, 50.0), "FF")

	var center_nid: String = (g.ports[s_w.end_port_id] as ConnectionPort).node_id
	var center_node: JunctionNode = g.nodes[center_nid]
	var p_w: String = s_w.end_port_id
	var p_n: String = s_n.end_port_id
	var p_s: String = s_s.end_port_id
	var p_e: String = s_e.start_port_id

	# Configure exact active connectors so W->E0 & N->E0 conflict while S->E1 is conflict-free
	for conn in center_node.all_lane_connections:
		var f_pid: String = str(conn["from_port_id"])
		var f_lane: int = int(conn["from_lane"])
		var t_pid: String = str(conn["to_port_id"])
		var t_lane: int = int(conn["to_lane"])
		var ckey: String = LaneConnectorAlgo.make_connection_key(f_pid, f_lane, t_pid, t_lane)
		var is_def: bool = bool(conn.get("is_default_active", false))
		var want: bool = false
		if t_pid == p_e:
			if (f_pid == p_w or f_pid == p_n) and t_lane == 0:
				want = true
			elif f_pid == p_s and t_lane == 1:
				want = true
		center_node.set_connection_override(ckey, want, is_def)
	JunctionSolver.solve_junction(center_node, g)

	# Place STOP on West (conflicting) and STOP on South (conflict-free); North stays NONE (priority)
	center_node.set_port_sign(p_w, JunctionNode.SignType.STOP)
	center_node.set_port_sign(p_s, JunctionNode.SignType.STOP)
	center_node.set_port_sign(p_n, JunctionNode.SignType.NONE)

	var ck_w: String = _find_conn_key(center_node, p_w, p_e)
	var ck_n: String = _find_conn_key(center_node, p_n, p_e)
	var ck_s: String = _find_conn_key(center_node, p_s, p_e)

	var sim := TrafficSimulation.new()
	sim.spawner.spawn_rate_per_sec = 0.0
	sim.rebuild_from_graph(g)
	sim.running = true

	_expect(not center_node.get_connector_conflicts(ck_w, true).is_empty(),
		"West->East0 has blocking merge conflict")
	_expect(center_node.get_connector_conflicts(ck_s, true).is_empty(),
		"South->East1 has zero blocking conflicts")
	_expect(sim.reservations.get_effective_sign(ck_w) == JunctionNode.SignType.STOP,
		"Conflicting STOP connector keeps effective SignType.STOP")
	_expect(sim.reservations.get_effective_sign(ck_s) == JunctionNode.SignType.NONE,
		"Conflict-free connector ignores port STOP sign (effective SignType.NONE)")

	# Verify apply_unconflicted_always_green() selects ONLY the conflict-free South connector
	var ag_added: int = center_node.apply_unconflicted_always_green()
	_expect(ag_added == 1 and center_node.always_green_conns.has(ck_s) and not center_node.always_green_conns.has(ck_w),
		"Collective Always Green picks only unconflicted connector (added=%d)" % ag_added)
	center_node.always_green_conns.clear()

	# Spawn West (STOP) and South (STOP on conflict-free path) and North (NONE priority)
	var n_west: String = (g.ports[s_w.start_port_id] as ConnectionPort).node_id
	var n_north: String = (g.ports[s_n.start_port_id] as ConnectionPort).node_id
	var n_south: String = (g.ports[s_s.start_port_id] as ConnectionPort).node_id
	var n_east: String = (g.ports[s_e.end_port_id] as ConnectionPort).node_id

	sim.try_spawn_between(n_west, n_east)
	sim.try_spawn_between(n_north, n_east)
	sim.try_spawn_between(n_south, n_east)
	var v_w: VehicleAgent = sim.vehicles[0]
	var v_n: VehicleAgent = sim.vehicles[1]
	var v_s: VehicleAgent = sim.vehicles[2]

	var tr_w: LaneTrack = sim.route_graph.get_track(v_w.current_track_id())
	var tr_n: LaneTrack = sim.route_graph.get_track(v_n.current_track_id())
	var tr_s: LaneTrack = sim.route_graph.get_track(v_s.current_track_id())
	v_w.s = maxf(0.0, tr_w.length - 14.0)
	v_w.speed = 10.0
	v_n.s = maxf(0.0, tr_n.length - 18.0)
	v_n.speed = 10.0
	v_s.s = maxf(0.0, tr_s.length - 14.0)
	v_s.speed = 10.0
	v_w.sync_world_pose(sim.route_graph)
	v_n.sync_world_pose(sim.route_graph)
	v_s.sync_world_pose(sim.route_graph)

	var west_halted: bool = false
	var west_dwelled: bool = false
	var south_min_speed: float = INF
	var first_merge_in: int = -1

	for _tick in range(900):
		sim.step(1.0 / 60.0)
		if v_w.speed <= 0.25 and v_w.is_stop_dwelling:
			west_halted = true
			west_dwelled = true
		if sim.vehicles.has(v_s):
			var tr_sc: LaneTrack = sim.route_graph.get_track(v_s.current_track_id())
			if tr_sc != null and tr_sc.kind == LaneTrack.TrackKind.SEGMENT_LANE and tr_sc.id == tr_s.id:
				south_min_speed = minf(south_min_speed, v_s.speed)
		if first_merge_in < 0:
			var twc: LaneTrack = sim.route_graph.get_track(v_w.current_track_id())
			var tnc: LaneTrack = sim.route_graph.get_track(v_n.current_track_id())
			if tnc != null and tnc.kind == LaneTrack.TrackKind.JUNCTION_CONNECTOR:
				first_merge_in = v_n.id
			elif twc != null and twc.kind == LaneTrack.TrackKind.JUNCTION_CONNECTOR:
				first_merge_in = v_w.id
		if sim.vehicles.is_empty():
			break

	print("[TEST 6] Test 1 (signs): west_dwelled=%s first_merge=%d(north=%d) south_min_v=%.2f cleared=%d" % [
		str(west_dwelled), first_merge_in, v_n.id, south_min_speed, sim.total_cleared
	])
	_expect(west_halted and west_dwelled, "Conflicting STOP vehicle came to a full stop and dwelled")
	_expect(first_merge_in == v_n.id, "Unsigned North priority vehicle entered merge ahead of STOP-signed West")
	_expect(south_min_speed > 2.5, "Conflict-free South vehicle bypassed STOP sign without stopping (min_v=%.2f)" % south_min_speed)
	_expect(sim.total_cleared == 3, "All 3 sign-test vehicles cleared cleanly")

func _test_all_way_stop_fifo() -> void:
	var net: Dictionary = _build_four_way_cross()
	var g: RoadGraph = net["graph"]
	var center_node: JunctionNode = g.nodes[net["center"]]
	for pid in center_node.port_ids:
		center_node.set_port_sign(pid, JunctionNode.SignType.STOP)

	var s_w: RoadSegment = net["w"]
	var s_e: RoadSegment = net["e"]
	var s_n: RoadSegment = net["n"]
	var s_s: RoadSegment = net["s"]
	var n_west: String = (g.ports[s_w.start_port_id] as ConnectionPort).node_id
	var n_east: String = (g.ports[s_e.end_port_id] as ConnectionPort).node_id
	var n_north: String = (g.ports[s_n.start_port_id] as ConnectionPort).node_id
	var n_south: String = (g.ports[s_s.end_port_id] as ConnectionPort).node_id

	var sim := TrafficSimulation.new()
	sim.spawner.spawn_rate_per_sec = 0.0
	sim.rebuild_from_graph(g)
	sim.running = true

	sim.try_spawn_between(n_west, n_east)
	sim.try_spawn_between(n_north, n_south)
	var v_first: VehicleAgent = sim.vehicles[0]
	var v_second: VehicleAgent = sim.vehicles[1]

	# v_first arrives slightly earlier than v_second
	var tr1: LaneTrack = sim.route_graph.get_track(v_first.current_track_id())
	var tr2: LaneTrack = sim.route_graph.get_track(v_second.current_track_id())
	v_first.s = maxf(0.0, tr1.length - 10.0)
	v_first.speed = 6.0
	v_second.s = maxf(0.0, tr2.length - 16.0)
	v_second.speed = 6.0
	v_first.sync_world_pose(sim.route_graph)
	v_second.sync_world_pose(sim.route_graph)

	var v1_dwelled: bool = false
	var v2_dwelled: bool = false
	var enter_order: Array[int] = []
	var double_lock: bool = false

	for _tick in range(1200):
		sim.step(1.0 / 60.0)
		if sim.reservations.has_conflicting_double_lock():
			double_lock = true
		if v_first.is_stop_dwelling:
			v1_dwelled = true
		if v_second.is_stop_dwelling:
			v2_dwelled = true
		for vv in [v_first, v_second]:
			var v_cur: VehicleAgent = vv
			if not enter_order.has(v_cur.id):
				var trc: LaneTrack = sim.route_graph.get_track(v_cur.current_track_id())
				if trc != null and trc.kind == LaneTrack.TrackKind.JUNCTION_CONNECTOR:
					enter_order.append(v_cur.id)
		if sim.vehicles.is_empty():
			break

	print("[TEST 6] Test 2 (all-way STOP): dwelled=(%s,%s) order=%s cleared=%d" % [
		str(v1_dwelled), str(v2_dwelled), str(enter_order), sim.total_cleared
	])
	_expect(v1_dwelled and v2_dwelled, "Both All-Way STOP vehicles completed their mandatory halt dwell")
	_expect(enter_order.size() == 2 and enter_order[0] == v_first.id and enter_order[1] == v_second.id,
		"All-Way STOP arbitrated strictly FIFO (first arrived entered first)")
	_expect(not double_lock and sim.total_cleared == 2, "Zero double-locks and both vehicles drained cleanly")

func _test_regular_lights_cycle_buffer_always_green_and_drain() -> void:
	var net: Dictionary = _build_four_way_cross()
	var g: RoadGraph = net["graph"]
	var center_node: JunctionNode = g.nodes[net["center"]]

	# Turning lights ON defaults to Cycle Entries (4 entries <= 4 exits -> 4 phases)
	center_node.set_lights_enabled(true)
	_expect(center_node.signal_phases.size() == 4,
		"Default signal preset on 4-way created 4 Entry phases (%d)" % center_node.signal_phases.size())

	# Configure start_buffer = 1.0s and phase_duration = 4.0s on each phase
	for phase in center_node.signal_phases:
		phase["start_buffer"] = 1.0
		phase["phase_duration"] = 4.0
	center_node.has_custom_signal_plan = true

	# Mark one right-turn connector as Always Green to verify it stays GREEN during START_BUFFER
	var p_w_in: String = (net["w"] as RoadSegment).end_port_id
	var p_s_out: String = (net["s"] as RoadSegment).start_port_id
	var ag_ckey: String = _find_conn_key(center_node, p_w_in, p_s_out)
	var non_ag_ckey: String = _find_conn_key(center_node, p_w_in, (net["e"] as RoadSegment).start_port_id)
	center_node.toggle_conn_always_green(ag_ckey)

	var sim := TrafficSimulation.new()
	sim.spawner.spawn_rate_per_sec = 4.5
	sim.spawner.max_total_spawns = 24
	sim.rebuild_from_graph(g)
	sim.running = true

	# At t=0.0, Phase 0 is in START_BUFFER (0.0..1.0s): Always Green must be GREEN, regular must be RED
	var info0: Dictionary = sim.signals.get_node_runtime_info(center_node.id)
	_expect(int(info0["substate"]) == TrafficSignalController.PhaseSubstate.START_BUFFER,
		"Phase 0 starts in START_BUFFER substate")
	_expect(sim.signals.get_signal_state(ag_ckey) == TrafficSignalController.SignalState.GREEN,
		"Always Green connector stays GREEN during START_BUFFER")
	_expect(sim.signals.get_signal_state(non_ag_ckey) == TrafficSignalController.SignalState.RED,
		"Regular phase connector stays RED during START_BUFFER")

	var saw_red_hold: bool = false
	var stuck_while_red: bool = false
	var double_lock: bool = false
	var cross_collision: bool = false
	var ticks_used: int = 0

	for tick in range(7200): # up to 120s simulated for 24 cars across 4-phase signals
		ticks_used = tick + 1
		sim.step(1.0 / 60.0)
		if sim.reservations.has_conflicting_double_lock():
			double_lock = true
		for v in sim.vehicles:
			if v.is_signal_held:
				saw_red_hold = true
				if v.stuck_timer > 0.001 or v.state == VehicleAgent.DriveState.STUCK:
					stuck_while_red = true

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
				if tra.conn_key != trb.conn_key and va.world_pos.distance_to(vb.world_pos) < 2.0:
					cross_collision = true

		if sim.total_spawned >= 24 and sim.vehicles.is_empty():
			break

	print("[TEST 6] Test 3 (lights): %s saw_red=%s drain=%.1fs" % [
		sim.debug_summary(), str(saw_red_hold), float(ticks_used) / 60.0
	])
	_expect(saw_red_hold, "Observed vehicles legally holding at RED light")
	_expect(not stuck_while_red, "Zero RED-held vehicles accumulated stuck_timer or STUCK state")
	_expect(not double_lock and not cross_collision, "Zero double-locks and zero cross-collisions under traffic lights")
	_expect(sim.total_cleared == 24 and sim.vehicles.is_empty(),
		"All 24 vehicles drained cleanly through 4-phase signalized junction (rem=%d)" % sim.vehicles.size())

func _test_instant_red_dilemma_grace_and_red_hold() -> void:
	var net: Dictionary = _build_four_way_cross()
	var g: RoadGraph = net["graph"]
	var center_node: JunctionNode = g.nodes[net["center"]]
	var p_w: String = (net["w"] as RoadSegment).end_port_id
	var p_e: String = (net["e"] as RoadSegment).start_port_id
	var p_n: String = (net["n"] as RoadSegment).end_port_id
	var p_s: String = (net["s"] as RoadSegment).start_port_id
	var ck_we: String = _find_conn_key(center_node, p_w, p_e)
	var ck_ew: String = _find_conn_key(center_node, p_e, p_w)
	var ck_ns: String = _find_conn_key(center_node, p_n, p_s)

	center_node.lights_enabled = true
	center_node.has_custom_signal_plan = true
	center_node.signal_phases = [
		{"name": "EW", "active_conns": [ck_we, ck_ew] as Array[String], "start_buffer": 0.0, "phase_duration": 2.0},
		{"name": "NS", "active_conns": [ck_ns] as Array[String], "start_buffer": 0.0, "phase_duration": 4.0}
	]

	var s_w: RoadSegment = net["w"]
	var s_e: RoadSegment = net["e"]
	var n_west: String = (g.ports[s_w.start_port_id] as ConnectionPort).node_id
	var n_east: String = (g.ports[s_e.end_port_id] as ConnectionPort).node_id

	var sim := TrafficSimulation.new()
	sim.spawner.spawn_rate_per_sec = 0.0
	sim.rebuild_from_graph(g)
	sim.running = true

	# Advance clock right to 2.05s so EW flips instant-RED
	sim.signals.step(2.05)
	_expect(
		sim.signals.get_signal_state(ck_we) == TrafficSignalController.SignalState.RED
		and sim.signals.get_signal_state(ck_ew) == TrafficSignalController.SignalState.RED,
		"EW connectors flipped to instant RED at t=2.05s"
	)

	# Car 1 (West -> East): 4.5m from mouth at 12 m/s (inside braking distance -> dilemma grace)
	var ok1: bool = sim.try_spawn_between(n_west, n_east)
	_expect(ok1 and sim.vehicles.size() == 1, "Spawned fast dilemma-zone vehicle")

	# Car 2 (East -> West): 32.0m from mouth at 10 m/s (plenty of room to stop -> must hold on RED)
	var ok2: bool = sim.try_spawn_between(n_east, n_west)
	_expect(ok2 and sim.vehicles.size() == 2, "Spawned opposing RED-hold vehicle")
	if not ok1 or not ok2 or sim.vehicles.size() < 2:
		return

	var v_fast: VehicleAgent = sim.vehicles[0]
	var v_hold: VehicleAgent = sim.vehicles[1]
	var tr_fast: LaneTrack = sim.route_graph.get_track(v_fast.current_track_id())
	var tr_hold: LaneTrack = sim.route_graph.get_track(v_hold.current_track_id())
	v_fast.s = maxf(0.0, tr_fast.length - 4.5)
	v_fast.speed = 12.0
	v_fast.sync_world_pose(sim.route_graph)

	v_hold.s = maxf(0.0, tr_hold.length - 32.0)
	v_hold.speed = 10.0
	v_hold.sync_world_pose(sim.route_graph)

	var fast_entered_on_red: bool = false
	var hold_stopped_on_red: bool = false

	for _tick in range(1200):
		sim.step(1.0 / 60.0)
		var sig_we: int = sim.signals.get_signal_state(ck_we)
		var sig_ew: int = sim.signals.get_signal_state(ck_ew)
		if sim.vehicles.has(v_fast) and sig_we == TrafficSignalController.SignalState.RED:
			var tfc: LaneTrack = sim.route_graph.get_track(v_fast.current_track_id())
			if tfc != null and tfc.kind == LaneTrack.TrackKind.JUNCTION_CONNECTOR:
				fast_entered_on_red = true
		if sim.vehicles.has(v_hold) and sig_ew == TrafficSignalController.SignalState.RED:
			if v_hold.is_signal_held and v_hold.speed < 0.5:
				hold_stopped_on_red = true
		if sim.vehicles.is_empty():
			break

	print("[TEST 6] Test 4 (dilemma): fast_grace=%s hold_stopped=%s cleared=%d" % [
		str(fast_entered_on_red), str(hold_stopped_on_red), sim.total_cleared
	])
	_expect(fast_entered_on_red, "Fast car inside braking distance cleared instant-RED via dilemma grace")
	_expect(hold_stopped_on_red, "Opposing car with room to brake held cleanly at RED line")
	_expect(sim.total_cleared == 2, "Both dilemma-grace and RED-held cars completed route cleanly")

func _test_serialization_undo_redo_and_edit_pruning() -> void:
	var net: Dictionary = _build_four_way_cross()
	var g: RoadGraph = net["graph"]
	var center_nid: String = net["center"]
	var center_node: JunctionNode = g.nodes[center_nid]
	var s_s: RoadSegment = net["s"]
	var s_w: RoadSegment = net["w"]
	var p_s_in: String = s_s.start_port_id
	var p_w_in: String = s_w.end_port_id
	var p_e_out: String = (net["e"] as RoadSegment).start_port_id

	# Configure signs, lights, offset, custom phases, and editable phase name
	center_node.set_port_sign(p_s_in, JunctionNode.SignType.STOP)
	center_node.set_port_sign(p_w_in, JunctionNode.SignType.YIELD)
	center_node.lights_enabled = true
	center_node.signal_cycle_offset = 2.5
	center_node.has_custom_signal_plan = true
	var ck_we: String = _find_conn_key(center_node, p_w_in, p_e_out)
	var ck_se: String = _find_conn_key(center_node, p_s_in, p_e_out)
	center_node.always_green_conns = [ck_se] as Array[String]
	center_node.signal_phases = [
		{"name": "OnlyWE", "active_conns": [ck_we] as Array[String], "start_buffer": 1.5, "phase_duration": 6.0},
		{"name": "OnlySouth", "active_conns": [ck_se] as Array[String], "start_buffer": 0.0, "phase_duration": 5.0}
	]
	_expect(center_node.rename_signal_phase(0, "East-West Express"), "Renamed phase 0 cleanly")

	var unassigned_before: Array[String] = center_node.get_unassigned_signal_conns()
	_expect(unassigned_before.size() > 0,
		"Detected unassigned active connectors when not covered by phases (%d)" % unassigned_before.size())

	# Snapshot round-trip check
	var snap: Dictionary = g.to_snapshot()
	var g_copy := RoadGraph.new()
	g_copy.from_snapshot(snap)
	var copy_node: JunctionNode = g_copy.nodes[center_nid]
	_expect(copy_node.lights_enabled and is_equal_approx(copy_node.signal_cycle_offset, 2.5),
		"Snapshot preserved lights_enabled and signal_cycle_offset")
	_expect(copy_node.get_port_sign(p_s_in) == JunctionNode.SignType.STOP and copy_node.get_port_sign(p_w_in) == JunctionNode.SignType.YIELD,
		"Snapshot preserved port_signs")
	_expect(copy_node.signal_phases.size() == 2 and str(copy_node.signal_phases[0].get("name", "")) == "East-West Express" and copy_node.always_green_conns.has(ck_se),
		"Snapshot preserved custom signal_phases, edited name, and always_green_conns")

	# Push undo snapshot, demolish South leg -> solver prunes South sign AND resets lights to 3-way default preset
	g.push_undo_snapshot()
	g.remove_segment(s_s.id)
	var after_del: JunctionNode = g.nodes[center_nid]
	_expect(after_del.get_port_sign(p_s_in) == JunctionNode.SignType.NONE,
		"Demolishing South leg pruned South port sign immediately")
	_expect(after_del.get_port_sign(p_w_in) == JunctionNode.SignType.YIELD,
		"Surviving West port sign remained intact after South demolish")
	_expect(after_del.lights_enabled and not after_del.has_custom_signal_plan and after_del.always_green_conns.is_empty(),
		"Demolishing a leg reset signalized junction to default preset")
	_expect(after_del.signal_phases.size() == 3 and after_del.get_unassigned_signal_conns().is_empty(),
		"Recalculated 3-way default preset covers all active connectors (phases=%d)" % after_del.signal_phases.size())

	# Undo must restore custom plan, phase name, always_green_conns, and South sign identically
	var did_undo: bool = g.undo()
	var after_undo: JunctionNode = g.nodes[center_nid]
	_expect(did_undo and after_undo.get_port_sign(p_s_in) == JunctionNode.SignType.STOP \
		and after_undo.always_green_conns.has(ck_se) and after_undo.signal_phases.size() == 2 \
		and str(after_undo.signal_phases[0].get("name", "")) == "East-West Express",
		"Undo restored custom phases, renamed phase, always_green_conns, and signs identically")

	# Upgrade West road (BF -> FFBB) -> solver must recalculate & reset to default preset with all new lanes covered
	var seg_w_restored: RoadSegment = g.segments[s_w.id]
	seg_w_restored.road_type = RoadType.from_pattern("FFBB", 3.5)
	JunctionSolver.solve_junction(after_undo, g)
	_expect(after_undo.lights_enabled and not after_undo.has_custom_signal_plan and after_undo.always_green_conns.is_empty(),
		"Upgrading an attached road reset signalized junction to default preset")
	_expect(after_undo.signal_phases.size() == 4 and after_undo.get_unassigned_signal_conns().is_empty(),
		"Upgraded 4-way default preset covers all new lane connectors (phases=%d)" % after_undo.signal_phases.size())
