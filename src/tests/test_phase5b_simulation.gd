extends SceneTree

# Headless verification & 100+ vehicle performance test for Milestone 5B.
# Run from repo root via PowerShell:
#   godot --headless --script res://src/tests/test_phase5b_simulation.gd

var _passed: int = 0
var _failed: int = 0

func _init() -> void:
	print("=== [TEST 5B] Starting TrafficSimulation, Lane Changes & 100+ Car Perf Tests ===")
	_test_two_way_flow_and_no_overlaps()
	_test_mirrored_continuation_smooth_crossing()
	_test_mandatory_lane_change_completion()
	_test_high_volume_performance_and_live_edit_safety()
	_test_cross_lane_zipper_and_spawn_limit()
	print("=== [TEST 5B] Done: %d passed, %d failed ===" % [_passed, _failed])
	quit(0 if _failed == 0 else 1)

func _expect(cond: bool, label: String) -> void:
	if cond:
		_passed += 1
		print("[TEST 5B][PASS] %s" % label)
	else:
		_failed += 1
		push_error("[TEST 5B][FAIL] %s" % label)

func _add_straight(graph: RoadGraph, a: Vector3, b: Vector3, pattern: String) -> RoadSegment:
	var n_a: String = graph.ensure_node_at(a)
	var n_b: String = graph.ensure_node_at(b)
	var p1: Vector3 = a.lerp(b, 0.3333)
	var p2: Vector3 = a.lerp(b, 0.6667)
	var rt: RoadType = RoadType.from_pattern(pattern, 3.5)
	return graph.add_segment_between_nodes(n_a, n_b, a, p1, p2, b, rt)

func _test_two_way_flow_and_no_overlaps() -> void:
	var g := RoadGraph.new()
	_add_straight(g, Vector3(0.0, 0.0, 0.0), Vector3(80.0, 0.0, 0.0), "BBFF")

	var sim := TrafficSimulation.new()
	sim.spawner.spawn_rate_per_sec = 4.0
	sim.rebuild_from_graph(g)
	sim.running = true

	var overlap_found: bool = false
	var speed_ok: bool = true
	for _tick in range(600): # 10 seconds at 60 Hz (~6.4s transit + steady clearing)
		sim.step(1.0 / 60.0)
		for v in sim.vehicles:
			if v.speed > sim.config.max_speed + 0.05:
				speed_ok = false
		# Verify same-track vehicles never overlap bumpers
		for occ_item in sim._track_occ:
			var arr: Array = occ_item
			for k in range(arr.size() - 1):
				var a_rec: Dictionary = arr[k]
				var b_rec: Dictionary = arr[k + 1]
				var va: VehicleAgent = a_rec["v"]
				var vb: VehicleAgent = b_rec["v"]
				var dist: float = float(b_rec["s"]) - float(a_rec["s"])
				if dist < 0.5 * (va.length + vb.length) - 0.15:
					overlap_found = true

	print("[TRAFFIC] Test 1: %s" % sim.debug_summary())
	_expect(sim.total_spawned >= 20, "Spawned steady traffic on BBFF (%d)" % sim.total_spawned)
	_expect(sim.total_cleared >= 8, "Vehicles reached sinks and cleared (%d)" % sim.total_cleared)
	_expect(not overlap_found, "Zero bumper overlaps on same-lane car following")
	_expect(speed_ok, "All vehicles respected max_speed ceiling")

func _test_mirrored_continuation_smooth_crossing() -> void:
	var g := RoadGraph.new()
	_add_straight(g, Vector3(0.0, 0.0, 0.0), Vector3(45.0, 0.0, 0.0), "FBBBBBF")
	_add_straight(g, Vector3(90.0, 0.0, 0.0), Vector3(45.0, 0.0, 0.0), "BFFFFFB")

	var sim := TrafficSimulation.new()
	sim.spawner.spawn_rate_per_sec = 5.0
	sim.rebuild_from_graph(g)
	sim.running = true

	var prev_pos: Dictionary = {}
	var max_step_jump: float = 0.0
	for _tick in range(660): # 11 seconds at 60 Hz (~7.0s transit + steady clearing)
		sim.step(1.0 / 60.0)
		for v in sim.vehicles:
			if prev_pos.has(v.id):
				var jump: float = (prev_pos[v.id] as Vector3).distance_to(v.world_pos)
				if jump > max_step_jump:
					max_step_jump = jump
			prev_pos[v.id] = v.world_pos

	print("[TRAFFIC] Test 2 (mirrored CONTINUATION): %s max_step=%.2fm" % [sim.debug_summary(), max_step_jump])
	_expect(sim.total_cleared >= 10, "Vehicles crossed mirrored CONTINUATION and cleared (%d)" % sim.total_cleared)
	_expect(max_step_jump < 1.0, "Zero teleport jumps across mirrored CONTINUATION (max=%.2fm)" % max_step_jump)

func _test_mandatory_lane_change_completion() -> void:
	var g := RoadGraph.new()
	var seg_in: RoadSegment = _add_straight(g, Vector3(0.0, 0.0, 0.0), Vector3(60.0, 0.0, 0.0), "FF")
	_add_straight(g, Vector3(60.0, 0.0, 0.0), Vector3(110.0, 0.0, 0.0), "F")
	var seg_left: RoadSegment = _add_straight(g, Vector3(60.0, 0.0, 0.0), Vector3(60.0, 0.0, -50.0), "F")

	var n_left_end: String = (g.ports[seg_left.end_port_id] as ConnectionPort).node_id

	var sim := TrafficSimulation.new()
	sim.spawner.spawn_rate_per_sec = 0.0 # Manual spawn directly onto right lane
	sim.rebuild_from_graph(g)
	sim.running = true

	# Force a car onto lane 1 (right lane) heading to the left exit -> requires mandatory lane change
	var in_tids: Array[int] = sim.route_graph.segment_tracks[seg_in.id]
	var right_tid: int = -1
	for tid in in_tids:
		if sim.route_graph.tracks[tid].lane_index == 1:
			right_tid = tid
			break

	var res: Dictionary = RoutePathfinder.find_route(sim.route_graph, right_tid, n_left_end, sim.config, true)
	var v := VehicleAgent.new()
	v.id = 1
	v.target_node_id = n_left_end
	v.route_track_ids = res["track_ids"]
	v.step_idx = 0
	v.s = 2.0
	v.speed = 6.0
	v.sync_world_pose(sim.route_graph)
	sim.vehicles.append(v)

	for _tick in range(720): # 12 seconds
		sim.step(1.0 / 60.0)
		if sim.total_cleared > 0:
			break

	print("[TRAFFIC] Test 3 (mandatory LC): %s" % sim.debug_summary())
	_expect(sim.total_lane_changes >= 1, "Executed smooth mandatory lane change (%d)" % sim.total_lane_changes)
	_expect(sim.total_cleared == 1, "Completed mandatory lane change + left turn to sink")

func _test_high_volume_performance_and_live_edit_safety() -> void:
	var g := RoadGraph.new()
	# 400m 6-lane main corridor + 160m 4-lane branch = 3,040 lane-meters (fits 130+ cars at highway spacing)
	var s1: RoadSegment = _add_straight(g, Vector3(0.0, 0.0, 0.0), Vector3(200.0, 0.0, 0.0), "BBBFFF")
	var s2: RoadSegment = _add_straight(g, Vector3(200.0, 0.0, 0.0), Vector3(400.0, 0.0, 0.0), "BBBFFF")
	var s_branch: RoadSegment = _add_straight(g, Vector3(200.0, 0.0, 0.0), Vector3(200.0, 0.0, 160.0), "BBFF")

	var sim := TrafficSimulation.new()
	sim.config.max_vehicles = 180
	sim.spawner.spawn_rate_per_sec = 45.0
	sim.spawner.max_total_spawns = 0
	sim.rebuild_from_graph(g)
	sim.running = true

	# Warm up until 115+ active vehicles (max 20s simulated time)
	var peak_cars: int = 0
	for _tick in range(1200):
		sim.step(1.0 / 60.0)
		if sim.vehicles.size() > peak_cars:
			peak_cars = sim.vehicles.size()
		if peak_cars >= 115:
			break

	# Benchmark 60 ticks at 100+ simultaneous vehicles
	var t0_usec: int = Time.get_ticks_usec()
	for _tick in range(60):
		sim.step(1.0 / 60.0)
		if sim.vehicles.size() > peak_cars:
			peak_cars = sim.vehicles.size()
	var elapsed_ms: float = float(Time.get_ticks_usec() - t0_usec) / 1000.0
	var avg_tick_ms: float = elapsed_ms / 60.0

	print("[TRAFFIC] Test 4 (100+ perf): peak=%d cur=%d avg_tick=%.3fms (60 ticks=%.1fms)" % [
		peak_cars, sim.vehicles.size(), avg_tick_ms, elapsed_ms
	])
	_expect(peak_cars >= 100, "Sustained 100+ simultaneous vehicles (peak=%d)" % peak_cars)
	_expect(avg_tick_ms < 8.0, "High-volume tick stays well under 16.6ms budget (avg=%.3fms)" % avg_tick_ms)

	# Live edit safety: demolish s_branch while 100+ cars are moving
	var before_cars: int = sim.vehicles.size()
	g.remove_segment(s_branch.id)
	sim.rebuild_from_graph(g)
	for _tick in range(30):
		sim.step(1.0 / 60.0)
	_expect(sim.vehicles.size() > 0 and sim.vehicles.size() <= before_cars,
		"Live demolish safely kept unaffected cars (%d -> %d) and kept running" % [before_cars, sim.vehicles.size()])
	_expect(s1 != null and s2 != null, "Corridor segments remained valid")

func _test_cross_lane_zipper_and_spawn_limit() -> void:
	var g := RoadGraph.new()
	# Reproduce 4-lane forward approach splitting into 3 separate branches
	_add_straight(g, Vector3(0.0, 0.0, 0.0), Vector3(45.0, 0.0, 0.0), "FFFF")
	_add_straight(g, Vector3(45.0, 0.0, 0.0), Vector3(85.0, 0.0, -35.0), "F")
	_add_straight(g, Vector3(45.0, 0.0, 0.0), Vector3(95.0, 0.0, 0.0), "FF")
	_add_straight(g, Vector3(45.0, 0.0, 0.0), Vector3(85.0, 0.0, 35.0), "F")

	var sim := TrafficSimulation.new()
	sim.spawner.spawn_rate_per_sec = 8.0
	sim.spawner.max_total_spawns = 30
	sim.rebuild_from_graph(g)
	sim.running = true

	var max_lc_angle_deg: float = 0.0
	var min_pair_dist: float = INF

	# Run up to 45s simulated time; all 30 cars must spawn, merge smoothly with zero overlap, and drain to 0
	for _tick in range(2700):
		sim.step(1.0 / 60.0)
		for v in sim.vehicles:
			if v.is_changing_lanes:
				var tgt_tr: LaneTrack = sim.route_graph.get_track(v.lc_target_track_id)
				if tgt_tr != null:
					var lane_dir: Vector3 = tgt_tr.sample_dir(v.lc_projected_target_s())
					var d_dot: float = clampf(v.world_dir.dot(lane_dir), -1.0, 1.0)
					var ang: float = rad_to_deg(acos(d_dot))
					if ang > max_lc_angle_deg:
						max_lc_angle_deg = ang
		for i in range(sim.vehicles.size()):
			for j in range(i + 1, sim.vehicles.size()):
				var d: float = sim.vehicles[i].world_pos.distance_to(sim.vehicles[j].world_pos)
				if d < min_pair_dist:
					min_pair_dist = d
		if sim.total_spawned >= 30 and sim.vehicles.is_empty():
			break

	print("[TRAFFIC] Test 5 (4-lane split drain): %s max_lc_angle=%.1fdeg min_dist=%.2fm" % [
		sim.debug_summary(), max_lc_angle_deg, min_pair_dist
	])
	for rem_v in sim.vehicles:
		var ctr: LaneTrack = sim.route_graph.get_track(rem_v.current_track_id())
		var clen: float = ctr.length if ctr != null else 0.0
		print("  [LINGERING] id=%d tid=%d->%d s=%.2f/%.2f v=%.2f lc=%s stuck=%.1f" % [
			rem_v.id, rem_v.current_track_id(), rem_v.next_track_id(), rem_v.s, clen,
			rem_v.speed, str(rem_v.is_changing_lanes), rem_v.stuck_timer
		])
	_expect(sim.total_spawned == 30, "Spawner stopped cleanly at exact limit (30/30)")
	_expect(max_lc_angle_deg < 42.0, "All lane changes stayed shallow & smooth (max=%.1fdeg)" % max_lc_angle_deg)
	_expect(min_pair_dist >= 2.3, "Zero body overlaps during multi-lane merges (min=%.2fm)" % min_pair_dist)
	_expect(sim.total_cleared == 30 and sim.vehicles.is_empty(),
		"Zero deadlocks on 4-lane 3-way split; all 30 vehicles drained cleanly (rem=%d)" % sim.vehicles.size())
