extends SceneTree

const TEST_SAVES_DIR: String = "user://saves/_test_save_load_tmp"
const TEST_PRESETS_DIR: String = "user://presets/_test_presets_tmp"

var _pass_count: int = 0
var _fail_count: int = 0


func _init() -> void:
	print("=== Save / Load & Junction Presets Verification ===")
	_cleanup_dir(TEST_SAVES_DIR)
	_cleanup_dir(TEST_PRESETS_DIR)

	_test_map_round_trip_and_id_continuity()
	_test_missing_optional_keys_compatibility()
	_test_preset_rotation_reversed_road_and_independence()
	_test_preset_mirror_flip_t_junction()
	_test_preset_scope_isolation()

	_cleanup_dir(TEST_SAVES_DIR)
	_cleanup_dir(TEST_PRESETS_DIR)

	print("\n=== SUMMARY: %d passed, %d failed ===" % [_pass_count, _fail_count])
	quit(0 if _fail_count == 0 else 1)


func _assert_true(cond: bool, label: String, detail: String = "") -> void:
	if cond:
		_pass_count += 1
		print("  [PASS] ", label)
	else:
		_fail_count += 1
		var msg: String = "%s (%s)" % [label, detail] if not detail.is_empty() else label
		print("  [FAIL] ", msg)
		push_error("[TEST FAIL] " + msg)


func _conn_key(conn: Dictionary) -> String:
	var direct: String = str(conn.get("conn_key", ""))
	if not direct.is_empty():
		return direct
	var alt: String = str(conn.get("key", ""))
	if not alt.is_empty():
		return alt
	var fp: String = str(conn.get("from_port_id", ""))
	var tp: String = str(conn.get("to_port_id", ""))
	if not fp.is_empty() and not tp.is_empty():
		return LaneConnectorAlgo.make_connection_key(
			fp,
			int(conn.get("from_lane", 0)),
			tp,
			int(conn.get("to_lane", 0))
		)
	return ""


func _add_straight_seg(
	graph: RoadGraph,
	p0: Vector3,
	p3: Vector3,
	pattern: String,
	speed_kmh: int = 0,
	allow_lc: bool = true
) -> RoadSegment:
	var n0: String = graph.ensure_node_at(p0, 0.25)
	var n1: String = graph.ensure_node_at(p3, 0.25)
	var p1: Vector3 = p0.lerp(p3, 1.0 / 3.0)
	var p2: Vector3 = p0.lerp(p3, 2.0 / 3.0)
	var rt: RoadType = RoadType.from_pattern(pattern, 3.5)
	var seg: RoadSegment = graph.add_segment_between_nodes(n0, n1, p0, p1, p2, p3, rt)
	if seg != null:
		seg.speed_limit_kmh = speed_kmh
		seg.allow_lane_changes = allow_lc
	return seg


func _find_port_toward(graph: RoadGraph, node: JunctionNode, dir_xz: Vector2) -> String:
	var best_pid: String = ""
	var best_dot: float = -2.0
	var target: Vector2 = dir_xz.normalized()
	for pid in node.port_ids:
		var port: ConnectionPort = graph.ports.get(pid)
		if port == null:
			continue
		var d: float = port.out_dir.normalized().dot(target)
		if d > best_dot:
			best_dot = d
			best_pid = pid
	return best_pid


func _cleanup_dir(dir_path: String) -> void:
	if not DirAccess.dir_exists_absolute(dir_path):
		return
	var dir: DirAccess = DirAccess.open(dir_path)
	if dir == null:
		return
	dir.list_dir_begin()
	var fname: String = dir.get_next()
	while not fname.is_empty():
		if not dir.current_is_dir():
			DirAccess.remove_absolute("%s/%s" % [dir_path, fname])
		fname = dir.get_next()
	dir.list_dir_end()
	DirAccess.remove_absolute(dir_path)


func _test_map_round_trip_and_id_continuity() -> void:
	print("\n[TEST 1] Full Map JSON Round-Trip, ID Continuity & Sim Sanity")
	var g := RoadGraph.new()
	var c := Vector3.ZERO
	var s_e: RoadSegment = _add_straight_seg(g, c, Vector3(80.0, 0.0, 0.0), "FFBB", 130, false)
	var s_s: RoadSegment = _add_straight_seg(g, c, Vector3(0.0, 0.0, 80.0), "FB", 70, true)
	var _s_w: RoadSegment = _add_straight_seg(g, c, Vector3(-80.0, 0.0, 0.0), "FFBB", 110, true)
	var _s_n: RoadSegment = _add_straight_seg(g, c, Vector3(0.0, 0.0, -80.0), "FB", 50, true)

	var center_id: String = g.ensure_node_at(c, 0.25)
	var node: JunctionNode = g.nodes.get(center_id)
	node.allow_u_turns = true
	node.allow_enter_blocked = true
	JunctionSolver.solve_junction(node, g)

	var pid_e: String = _find_port_toward(g, node, Vector2(1.0, 0.0))
	var pid_s: String = _find_port_toward(g, node, Vector2(0.0, 1.0))
	node.set_port_sign(pid_e, JunctionNode.SignType.STOP)
	node.set_port_sign(pid_s, JunctionNode.SignType.YIELD)

	# Add one real manual override so manual_overrides is non-empty
	var toggled_key: String = ""
	var expected_toggled_active: bool = false
	for conn_item in node.all_lane_connections:
		var conn: Dictionary = conn_item
		if not bool(conn.get("is_sharp_blocked", false)):
			var ckey: String = _conn_key(conn)
			if ckey.is_empty():
				continue
			var was_def: bool = bool(conn.get("is_default_active", false))
			expected_toggled_active = not was_def
			node.set_connection_override(ckey, expected_toggled_active, was_def)
			toggled_key = ckey
			break
	JunctionSolver.solve_junction(node, g)
	_assert_true(
		not toggled_key.is_empty() and node.manual_overrides.has(toggled_key),
		"Test setup recorded a valid manual override before saving",
		"key='%s', overrides=%s" % [toggled_key, str(node.manual_overrides)]
	)

	# Turn on lights with custom plan, always-green connector, and custom timings
	node.set_lights_enabled(true)
	node.signal_cycle_offset = 3.5
	node.has_custom_signal_plan = true
	var first_active_key: String = ""
	if not node.active_lane_connections.is_empty():
		first_active_key = _conn_key(node.active_lane_connections[0] as Dictionary)
		if not first_active_key.is_empty():
			node.toggle_conn_always_green(first_active_key)
	_assert_true(
		not first_active_key.is_empty() and node.always_green_conns.has(first_active_key),
		"Test setup recorded a valid always-green connector before saving",
		"key='%s', ag=%s" % [first_active_key, str(node.always_green_conns)]
	)

	node.add_signal_phase()
	var custom_phase_count: int = node.signal_phases.size()
	var last_p: Dictionary = node.signal_phases[custom_phase_count - 1]
	last_p["name"] = "CustomExpress"
	last_p["start_buffer"] = 2.5
	last_p["phase_duration"] = 12.0

	var sim_in: Dictionary = {"spawn_rate_per_sec": 3.5, "max_total_spawns": 42, "speed_multiplier": 2.0}
	var cam_in: Dictionary = {"pivot": Vector3(12.0, 0.0, -7.5), "yaw": 1.25, "pitch": -0.75, "distance": 165.0}

	var save_res: Dictionary = NetworkSerializer.save_to_file(g, "Round Trip Test", sim_in, cam_in, "Test note", TEST_SAVES_DIR)
	_assert_true(bool(save_res.get("ok", false)), "Save JSON file succeeds", str(save_res.get("error", "")))

	var load_res: Dictionary = NetworkSerializer.load_from_path(str(save_res.get("path", "")))
	_assert_true(bool(load_res.get("ok", false)), "Load JSON file succeeds", str(load_res.get("error", "")))

	var payload: Dictionary = load_res.get("payload", {})
	var g2 := RoadGraph.new()
	_assert_true(NetworkSerializer.apply_payload_to_graph(g2, payload), "Apply payload to fresh RoadGraph")

	var s_e2: RoadSegment = g2.segments.get(s_e.id)
	var s_s2: RoadSegment = g2.segments.get(s_s.id)
	_assert_true(s_e2 != null and s_e2.speed_limit_kmh == 130 and not s_e2.allow_lane_changes, "Segment speed_limit_kmh=130 & allow_lane_changes=false round-trip")
	_assert_true(s_s2 != null and s_s2.speed_limit_kmh == 70 and s_s2.allow_lane_changes, "Second segment rules round-trip")
	_assert_true(s_e2 != null and s_e2.p3.distance_to(Vector3(80.0, 0.0, 0.0)) < 0.001, "Vector3 Bezier endpoints survive JSON encoding")

	var node2: JunctionNode = g2.nodes.get(center_id)
	_assert_true(node2 != null, "Center junction restored")
	_assert_true(node2.allow_u_turns and node2.allow_enter_blocked, "allow_u_turns and allow_enter_blocked restored")
	_assert_true(node2.get_port_sign(pid_e) == JunctionNode.SignType.STOP, "STOP sign restored on East port")
	_assert_true(node2.get_port_sign(pid_s) == JunctionNode.SignType.YIELD, "YIELD sign restored on South port")
	_assert_true(
		node2.manual_overrides.has(toggled_key),
		"manual_overrides key preserved",
		"expected='%s', got=%s" % [toggled_key, str(node2.manual_overrides)]
	)
	_assert_true(
		bool(node2.manual_overrides.get(toggled_key, not expected_toggled_active)) == expected_toggled_active,
		"manual_overrides value preserved",
		"expected=%s, got=%s" % [str(expected_toggled_active), str(node2.manual_overrides.get(toggled_key, "MISSING"))]
	)
	_assert_true(node2.lights_enabled and node2.has_custom_signal_plan, "lights_enabled & has_custom_signal_plan restored")
	_assert_true(absf(node2.signal_cycle_offset - 3.5) < 0.001, "signal_cycle_offset restored")
	_assert_true(
		node2.always_green_conns.size() == node.always_green_conns.size() and node2.always_green_conns.has(first_active_key),
		"always_green_conns restored",
		"expected=%s, got=%s" % [str(node.always_green_conns), str(node2.always_green_conns)]
	)
	_assert_true(node2.signal_phases.size() == custom_phase_count, "signal_phases count restored")
	var last_p2: Dictionary = node2.signal_phases[custom_phase_count - 1]
	_assert_true(
		str(last_p2.get("name", "")) == "CustomExpress"
		and absf(float(last_p2.get("start_buffer", 0.0)) - 2.5) < 0.001
		and absf(float(last_p2.get("phase_duration", 0.0)) - 12.0) < 0.001,
		"Custom signal phase fields restored"
	)

	var sim_out: Dictionary = payload.get("sim", {})
	var cam_out: Dictionary = payload.get("camera", {})
	_assert_true(int(sim_out.get("max_total_spawns", 0)) == 42 and absf(float(sim_out.get("speed_multiplier", 0.0)) - 2.0) < 0.001, "Sim settings restored")
	_assert_true((cam_out.get("pivot", Vector3.ZERO) as Vector3).distance_to(Vector3(12.0, 0.0, -7.5)) < 0.001, "Camera pivot restored")

	# ID counter continuity check
	var old_seg_ids: Dictionary = g2.segments.duplicate()
	var old_node_ids: Dictionary = g2.nodes.duplicate()
	var old_port_ids: Dictionary = g2.ports.duplicate()
	var new_seg: RoadSegment = _add_straight_seg(g2, Vector3(80.0, 0.0, 0.0), Vector3(140.0, 0.0, 0.0), "FB")
	_assert_true(new_seg != null and not old_seg_ids.has(new_seg.id), "New segment after load gets a unique ID")
	_assert_true(g2.nodes.size() == old_node_ids.size() + 1, "New node after load does not collide with existing IDs")
	_assert_true(g2.ports.size() == old_port_ids.size() + 2, "New ports after load do not collide with existing IDs")

	# Short traffic simulation check on loaded graph
	var sim := TrafficSimulation.new()
	sim.rebuild_from_graph(g2)
	_assert_true(not sim.spawner.valid_od_pairs.is_empty(), "Loaded graph compiles valid OD routes")
	sim.running = true
	for _i in range(40):
		sim.step(0.05)
	_assert_true(not sim.reservations.has_conflicting_double_lock(), "Loaded graph runs cleanly with zero double-locks")


func _test_missing_optional_keys_compatibility() -> void:
	print("\n[TEST 2] Stripped Legacy JSON Compatibility")
	var g := RoadGraph.new()
	var seg: RoadSegment = _add_straight_seg(g, Vector3.ZERO, Vector3(60.0, 0.0, 0.0), "FFBB")
	var raw_snap: Dictionary = NetworkSerializer.encode_graph_snapshot(g.to_snapshot())

	for s_item in raw_snap["segments"]:
		var sd: Dictionary = s_item
		sd.erase("allow_lane_changes")
		sd.erase("speed_limit_kmh")
	for n_item in raw_snap["nodes"]:
		var nd: Dictionary = n_item
		nd.erase("allow_u_turns")
		nd.erase("allow_enter_blocked")
		nd.erase("signal_phases")
		nd.erase("always_green_conns")
		nd.erase("has_custom_signal_plan")

	var path: String = "%s/legacy_minimal.json" % TEST_SAVES_DIR
	NetworkSerializer.ensure_dir(TEST_SAVES_DIR)
	var f: FileAccess = FileAccess.open(path, FileAccess.WRITE)
	f.store_string(JSON.stringify({"schema_version": 1, "graph": raw_snap}, "\t"))
	f.close()

	var loaded: Dictionary = NetworkSerializer.load_from_path(path)
	_assert_true(bool(loaded.get("ok", false)), "Legacy JSON with omitted Phase 6 fields loads cleanly")

	var g2 := RoadGraph.new()
	_assert_true(NetworkSerializer.apply_payload_to_graph(g2, loaded.get("payload", {})), "Legacy graph applies cleanly")
	var s2: RoadSegment = g2.segments.get(seg.id)
	_assert_true(s2 != null and s2.allow_lane_changes and s2.speed_limit_kmh == 0, "Missing segment rules default safely")


func _test_preset_rotation_reversed_road_and_independence() -> void:
	print("\n[TEST 3] Junction Preset: 90 deg Rotation, Reversed Road & Independence")
	# Source Junction A at (0,0) with unique clockwise signature [2/1, 1/1, 1/1, 2/2]
	var g := RoadGraph.new()
	var ca := Vector3.ZERO
	_add_straight_seg(g, ca, Vector3(70.0, 0.0, 0.0), "FBB")    # East  (2 in, 1 out)
	_add_straight_seg(g, ca, Vector3(0.0, 0.0, 70.0), "FB")     # South (1 in, 1 out)
	_add_straight_seg(g, ca, Vector3(-70.0, 0.0, 0.0), "FB")    # West  (1 in, 1 out)
	_add_straight_seg(g, ca, Vector3(0.0, 0.0, -70.0), "FFBB")  # North (2 in, 2 out)

	var aid: String = g.ensure_node_at(ca, 0.25)
	var node_a: JunctionNode = g.nodes.get(aid)
	node_a.allow_u_turns = true
	node_a.allow_enter_blocked = true
	JunctionSolver.solve_junction(node_a, g)

	var a_east: String = _find_port_toward(g, node_a, Vector2(1.0, 0.0))
	var a_west: String = _find_port_toward(g, node_a, Vector2(-1.0, 0.0))
	var a_north: String = _find_port_toward(g, node_a, Vector2(0.0, -1.0))
	node_a.set_port_sign(a_east, JunctionNode.SignType.STOP)
	node_a.set_port_sign(a_west, JunctionNode.SignType.YIELD)

	# Toggle one real East -> North connector so Junction A has a genuine custom lane override
	var chosen_key_a: String = ""
	var chosen_target_state: bool = false
	for conn_item in node_a.all_lane_connections:
		var conn: Dictionary = conn_item
		if bool(conn.get("is_sharp_blocked", false)):
			continue
		var ckey: String = _conn_key(conn)
		var parts: PackedStringArray = ckey.split("|")
		if parts.size() == 4 and parts[0] == a_east and parts[2] == a_north:
			chosen_key_a = ckey
			chosen_target_state = not bool(conn.get("is_default_active", false))
			node_a.set_connection_override(chosen_key_a, chosen_target_state, bool(conn.get("is_default_active", false)))
			break
	JunctionSolver.solve_junction(node_a, g)
	_assert_true(
		not chosen_key_a.is_empty() and node_a.manual_overrides.size() == 1,
		"Junction A has 1 real custom override before capturing preset",
		"chosen='%s', overrides=%s" % [chosen_key_a, str(node_a.manual_overrides)]
	)

	node_a.set_lights_enabled(true)
	node_a.signal_cycle_offset = 4.0
	var a_active_count: int = node_a.active_lane_connections.size()

	# Capture, save, and reload preset from disk
	var preset: Dictionary = JunctionPreset.capture_from_node(node_a, g, "Asym 4-Way")
	_assert_true(not preset.is_empty(), "Preset captured from Junction A")
	var psave: Dictionary = JunctionPreset.save_preset(preset, "Asym 4-Way", TEST_PRESETS_DIR)
	_assert_true(bool(psave.get("ok", false)), "Preset saved to disk")
	var pload: Dictionary = JunctionPreset.load_preset_from_path(str(psave.get("path", "")))
	_assert_true(bool(pload.get("ok", false)), "Preset loaded from disk")
	var preset_loaded: Dictionary = pload.get("preset", {})

	# Target Junction B far away at (250, -180), rotated 90 deg clockwise,
	# AND the 2/1 leg (now South) is drawn INWARD with "FFB" so raw lane indices are reversed!
	var cb := Vector3(250.0, 0.0, -180.0)
	_add_straight_seg(g, cb + Vector3(0.0, 0.0, 70.0), cb, "FFB")  # South INWARD (2 in, 1 out) -> matches A East
	_add_straight_seg(g, cb, cb + Vector3(-70.0, 0.0, 0.0), "FB")  # West (1 in, 1 out) -> matches A South
	_add_straight_seg(g, cb, cb + Vector3(0.0, 0.0, -70.0), "FB")  # North (1 in, 1 out) -> matches A West
	_add_straight_seg(g, cb, cb + Vector3(70.0, 0.0, 0.0), "FFBB") # East (2 in, 2 out) -> matches A North

	var bid: String = g.ensure_node_at(cb, 0.25)
	var node_b: JunctionNode = g.nodes.get(bid)
	var b_south: String = _find_port_toward(g, node_b, Vector2(0.0, 1.0))
	var b_north: String = _find_port_toward(g, node_b, Vector2(0.0, -1.0))
	var b_east: String = _find_port_toward(g, node_b, Vector2(1.0, 0.0))

	var valid: Array[Dictionary] = JunctionPreset.find_valid_orientations(preset_loaded, node_b, g)
	_assert_true(
		valid.size() == 1 and int(valid[0].get("rotation", -1)) == 1 and not bool(valid[0].get("mirrored", true)),
		"Asymmetric 90-deg target finds exact unique rotation=1 (mirrored=false)",
		"valid=%s" % str(valid)
	)

	var app_res: Dictionary = JunctionPreset.apply_to_node(preset_loaded, node_b, g, 1, false, true, true)
	_assert_true(
		bool(app_res.get("ok", false)) and int(app_res.get("skipped_signal_conns", -1)) == 0,
		"Preset applies cleanly with zero skipped signal connectors",
		str(app_res)
	)
	_assert_true(
		node_b.active_lane_connections.size() == a_active_count,
		"Rotated Junction B has same active connector count as A",
		"A=%d, B=%d" % [a_active_count, node_b.active_lane_connections.size()]
	)
	_assert_true(node_b.get_port_sign(b_south) == JunctionNode.SignType.STOP, "STOP sign rotated from A East -> B South")
	_assert_true(node_b.get_port_sign(b_north) == JunctionNode.SignType.YIELD, "YIELD sign rotated from A West -> B North")
	_assert_true(node_b.allow_u_turns and node_b.allow_enter_blocked, "U-turns and keep-clear copied to B")
	_assert_true(node_b.lights_enabled and absf(node_b.signal_cycle_offset - 4.0) < 0.001, "Signal plan and offset copied to B")

	# Verify the custom override rotated onto Junction B (South -> East)
	var b_override_on_south_east: bool = false
	for k_item in node_b.manual_overrides.keys():
		var parts: PackedStringArray = str(k_item).split("|")
		if parts.size() == 4 and parts[0] == b_south and parts[2] == b_east and bool(node_b.manual_overrides[k_item]) == chosen_target_state:
			b_override_on_south_east = true
			break
	_assert_true(
		b_override_on_south_east,
		"Rotated custom override landed on B South -> East with matching state",
		"target_state=%s, b_overrides=%s" % [str(chosen_target_state), str(node_b.manual_overrides)]
	)

	# Independence check: wipe A completely and confirm B stays intact
	node_a.reset_to_default_connections()
	node_a.set_lights_enabled(false)
	node_a.port_signs.clear()
	node_a.allow_u_turns = false
	JunctionSolver.solve_junction(node_a, g)
	_assert_true(
		node_b.lights_enabled and node_b.allow_u_turns and node_b.get_port_sign(b_south) == JunctionNode.SignType.STOP,
		"Editing original Junction A does not affect pasted Junction B"
	)


func _test_preset_mirror_flip_t_junction() -> void:
	print("\n[TEST 4] Junction Preset: Mirror / Flip on 3-Way T-Junction")
	var g := RoadGraph.new()
	# Left-branching T (North leg is 2/1, East & West are 1/1)
	var ca := Vector3.ZERO
	_add_straight_seg(g, ca, Vector3(70.0, 0.0, 0.0), "FB")
	_add_straight_seg(g, ca, Vector3(-70.0, 0.0, 0.0), "FB")
	_add_straight_seg(g, ca, Vector3(0.0, 0.0, -70.0), "FBB")
	var node_a: JunctionNode = g.nodes.get(g.ensure_node_at(ca, 0.25))
	var a_east: String = _find_port_toward(g, node_a, Vector2(1.0, 0.0))
	node_a.set_port_sign(a_east, JunctionNode.SignType.YIELD)
	var preset: Dictionary = JunctionPreset.capture_from_node(node_a, g, "T-Branch")

	# Right-branching T far away (South leg is 2/1, East & West are 1/1)
	var cb := Vector3(0.0, 0.0, 220.0)
	_add_straight_seg(g, cb, cb + Vector3(70.0, 0.0, 0.0), "FB")
	_add_straight_seg(g, cb, cb + Vector3(-70.0, 0.0, 0.0), "FB")
	_add_straight_seg(g, cb, cb + Vector3(0.0, 0.0, 70.0), "FBB")
	var node_b: JunctionNode = g.nodes.get(g.ensure_node_at(cb, 0.25))

	var valid: Array[Dictionary] = JunctionPreset.find_valid_orientations(preset, node_b, g)
	var has_mirrored: bool = false
	var mir_rot: int = 0
	for o in valid:
		if bool(o.get("mirrored", false)):
			has_mirrored = true
			mir_rot = int(o.get("rotation", 0))
			break
	_assert_true(has_mirrored, "Valid mirrored orientation found for opposite-side T-junction")
	if has_mirrored:
		var res: Dictionary = JunctionPreset.apply_to_node(preset, node_b, g, mir_rot, true, true, true)
		_assert_true(bool(res.get("ok", false)), "Mirrored T-junction preset applies cleanly")
		var yield_count: int = 0
		for pid in node_b.port_ids:
			if node_b.get_port_sign(pid) == JunctionNode.SignType.YIELD:
				yield_count += 1
		_assert_true(yield_count == 1, "Mirrored T-junction carries over YIELD sign")


func _test_preset_scope_isolation() -> void:
	print("\n[TEST 5] Preset Scope Isolation (Lanes Only vs Signals Only)")
	var g := RoadGraph.new()
	var ca := Vector3.ZERO
	_add_straight_seg(g, ca, Vector3(60.0, 0.0, 0.0), "FB")
	_add_straight_seg(g, ca, Vector3(-60.0, 0.0, 0.0), "FB")
	_add_straight_seg(g, ca, Vector3(0.0, 0.0, 60.0), "FB")
	var node_a: JunctionNode = g.nodes.get(g.ensure_node_at(ca, 0.25))
	node_a.allow_u_turns = true
	node_a.set_lights_enabled(true)
	JunctionSolver.solve_junction(node_a, g)
	var p_a: String = _find_port_toward(g, node_a, Vector2(1.0, 0.0))
	node_a.set_port_sign(p_a, JunctionNode.SignType.STOP)
	var preset: Dictionary = JunctionPreset.capture_from_node(node_a, g, "Scope Test")

	var cb := Vector3(200.0, 0.0, 0.0)
	_add_straight_seg(g, cb, cb + Vector3(60.0, 0.0, 0.0), "FB")
	_add_straight_seg(g, cb, cb + Vector3(-60.0, 0.0, 0.0), "FB")
	_add_straight_seg(g, cb, cb + Vector3(0.0, 0.0, 60.0), "FB")
	var node_b: JunctionNode = g.nodes.get(g.ensure_node_at(cb, 0.25))
	node_b.allow_u_turns = false
	node_b.set_lights_enabled(false)

	# Lanes Only: U-turns turn ON, lights & signs stay OFF
	JunctionPreset.apply_to_node(preset, node_b, g, 0, false, true, false)
	_assert_true(node_b.allow_u_turns and not node_b.lights_enabled and node_b.port_signs.is_empty(),
		"Lanes Only updates lane setup without overwriting lights or signs")

	# Signals Only on fresh C: lights & signs turn ON, U-turns stay OFF
	var cc := Vector3(400.0, 0.0, 0.0)
	_add_straight_seg(g, cc, cc + Vector3(60.0, 0.0, 0.0), "FB")
	_add_straight_seg(g, cc, cc + Vector3(-60.0, 0.0, 0.0), "FB")
	_add_straight_seg(g, cc, cc + Vector3(0.0, 0.0, 60.0), "FB")
	var node_c: JunctionNode = g.nodes.get(g.ensure_node_at(cc, 0.25))
	node_c.allow_u_turns = false
	node_c.set_lights_enabled(false)
	JunctionPreset.apply_to_node(preset, node_c, g, 0, false, false, true)
	_assert_true(not node_c.allow_u_turns and node_c.lights_enabled and not node_c.port_signs.is_empty(),
		"Signals Only updates lights/signs without overwriting U-turns")
