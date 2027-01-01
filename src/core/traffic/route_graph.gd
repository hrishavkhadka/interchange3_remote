class_name RouteGraph
extends RefCounted

# Compiled directed lane-level graph built from RoadGraph.
# Uses dense integer track IDs (0 .. tracks.size() - 1) for fast pathfinding & 100+ car sim.

var tracks: Array[LaneTrack] = []

# Fast Indexes
var segment_tracks: Dictionary = {}        # seg_id -> Array[int]
var arriving_by_port_lane: Dictionary = {} # "port_id|lane_idx" -> int (track_id)
var departing_by_port_lane: Dictionary = {} # "port_id|lane_idx" -> int (track_id)
var node_arriving_tracks: Dictionary = {}  # node_id -> Array[int] (segment tracks arriving at node)
var node_departing_tracks: Dictionary = {} # node_id -> Array[int] (segment tracks departing from node)
var node_connector_tracks: Dictionary = {} # node_id -> Array[int] (junction connector tracks at node)
var connector_by_key: Dictionary = {}      # conn_key -> int (track_id)
var node_positions: Dictionary = {}        # node_id -> Vector3 (XZ plane)

# Spawner / Sink Registries (ENDPOINT nodes)
var endpoint_node_ids: Array[String] = []
var spawner_node_ids: Array[String] = []   # ENDPOINTs with >= 1 departing track
var sink_node_ids: Array[String] = []      # ENDPOINTs with >= 1 arriving track

# Precomputed Reachability Lookup:
# target_node_id -> PackedByteArray (size == tracks.size(); 1 = track can reach target_node_id)
var _reachability_with_lc: Dictionary = {}
var _reachability_no_lc: Dictionary = {}

# Stats for [TRAFFIC GRAPH] debug logging
var continuation_bridge_count: int = 0
var junction_connector_count: int = 0
var lane_change_link_count: int = 0

func clear() -> void:
	tracks.clear()
	segment_tracks.clear()
	arriving_by_port_lane.clear()
	departing_by_port_lane.clear()
	node_arriving_tracks.clear()
	node_departing_tracks.clear()
	node_connector_tracks.clear()
	connector_by_key.clear()
	node_positions.clear()
	endpoint_node_ids.clear()
	spawner_node_ids.clear()
	sink_node_ids.clear()
	_reachability_with_lc.clear()
	_reachability_no_lc.clear()
	continuation_bridge_count = 0
	junction_connector_count = 0
	lane_change_link_count = 0

func rebuild(graph: RoadGraph, config: TrafficConfig) -> void:
	clear()
	if graph == null:
		return

	# 1. Cache node positions and endpoint lists
	for n_item in graph.nodes.values():
		var node: JunctionNode = n_item
		node_positions[node.id] = Vector3(node.anchor_pos.x, 0.0, node.anchor_pos.z)
		node_arriving_tracks[node.id] = [] as Array[int]
		node_departing_tracks[node.id] = [] as Array[int]
		node_connector_tracks[node.id] = [] as Array[int]
		if node.kind == JunctionNode.NodeKind.ENDPOINT:
			endpoint_node_ids.append(node.id)

	# 2. Build SEGMENT_LANE tracks for every visible lane on every non-swallowed RoadSegment
	for s_item in graph.segments.values():
		var seg: RoadSegment = s_item
		if seg == null or seg.road_type == null:
			continue
		if seg.is_swallowed_by_junction or seg.t_cut_end <= seg.t_cut_start + 0.001:
			continue
		var start_port: ConnectionPort = graph.ports.get(seg.start_port_id)
		var end_port: ConnectionPort = graph.ports.get(seg.end_port_id)
		if start_port == null or end_port == null:
			continue

		var speed_lim: float = clampf(
			seg.get_effective_speed_mps(config.default_speed_limit),
			1.0,
			config.max_speed
		)
		var seg_ids: Array[int] = []
		for lane in seg.road_type.lanes:
			if not lane.is_drivable():
				continue
			var tid: int = tracks.size()
			var tr: LaneTrack = LaneTrack.build_from_segment_lane(
				tid, seg, lane, start_port, end_port, speed_lim, config
			)
			tracks.append(tr)
			seg_ids.append(tid)

			var arr_key: String = _port_lane_key(tr.to_port_id, tr.lane_index)
			var dep_key: String = _port_lane_key(tr.from_port_id, tr.lane_index)
			arriving_by_port_lane[arr_key] = tid
			departing_by_port_lane[dep_key] = tid

			var arr_list: Array[int] = node_arriving_tracks.get(tr.to_node_id, [] as Array[int])
			arr_list.append(tid)
			node_arriving_tracks[tr.to_node_id] = arr_list

			var dep_list: Array[int] = node_departing_tracks.get(tr.from_node_id, [] as Array[int])
			dep_list.append(tid)
			node_departing_tracks[tr.from_node_id] = dep_list

		segment_tracks[seg.id] = seg_ids

		# 3. Link adjacent same-direction lanes only if lane changes are allowed on this segment
		if seg.allow_lane_changes:
			_build_segment_lane_change_links(seg_ids, config)

	# 4. Bridge active CONTINUATION nodes & Junction/Transition active connectors
	for n_item in graph.nodes.values():
		var node: JunctionNode = n_item
		if node.is_swallowed_by_junction or node.is_compound_secondary():
			continue
		if node.kind == JunctionNode.NodeKind.CONTINUATION:
			_bridge_continuation_node(node, config)
		elif node.kind == JunctionNode.NodeKind.JUNCTION or node.kind == JunctionNode.NodeKind.TRANSITION:
			_build_junction_connectors(node, config, graph)

	# 5. Classify spawner & sink endpoints
	for nid in endpoint_node_ids:
		var dep_arr: Array[int] = node_departing_tracks.get(nid, [] as Array[int])
		var arr_arr: Array[int] = node_arriving_tracks.get(nid, [] as Array[int])
		if not dep_arr.is_empty():
			spawner_node_ids.append(nid)
		if not arr_arr.is_empty():
			sink_node_ids.append(nid)

	# 6. Precompute instant O(1) reachability maps for every sink ENDPOINT
	for sink_id in sink_node_ids:
		_compute_reachability_for_node(sink_id)

func get_track(track_id: int) -> LaneTrack:
	if track_id < 0 or track_id >= tracks.size():
		return null
	return tracks[track_id]

func get_node_pos(node_id: String) -> Vector3:
	return node_positions.get(node_id, Vector3.ZERO)

# Instant O(1) check: can a vehicle currently on `track_id` reach `target_node_id`?
# Automatically computes and caches the table on demand if `target_node_id` wasn't a sink endpoint.
func can_reach_node(track_id: int, target_node_id: String, allow_lane_changes: bool = true) -> bool:
	if track_id < 0 or track_id >= tracks.size():
		return false
	if not node_positions.has(target_node_id):
		return false
	var cache: Dictionary = _reachability_with_lc if allow_lane_changes else _reachability_no_lc
	if not cache.has(target_node_id):
		_compute_reachability_for_node(target_node_id)
	var table: PackedByteArray = cache.get(target_node_id, PackedByteArray())
	if track_id >= table.size():
		return false
	return table[track_id] == 1

# Returns all valid (source_endpoint -> sink_endpoint) pairs that actually have a drivable route.
func get_valid_od_pairs(allow_lane_changes: bool = true) -> Array[Dictionary]:
	var pairs: Array[Dictionary] = []
	for src_id in spawner_node_ids:
		var dep_list: Array[int] = node_departing_tracks.get(src_id, [] as Array[int])
		for dst_id in sink_node_ids:
			if src_id == dst_id:
				continue
			var reachable: bool = false
			for tid in dep_list:
				if can_reach_node(tid, dst_id, allow_lane_changes):
					reachable = true
					break
			if reachable:
				pairs.append({"from_node_id": src_id, "to_node_id": dst_id})
	return pairs

# Returns all active connector track IDs leaving `from_track_id` that lead onto the same
# outgoing segment & direction as `blocked_conn_track_id` and can still reach `target_node_id`.
# Used by Milestone 5C for instant anti-gridlock alternate exit-lane switching.
func get_alternate_connectors(
	from_track_id: int,
	blocked_conn_track_id: int,
	target_node_id: String,
	allow_lane_changes: bool = true
) -> Array[int]:
	var out: Array[int] = []
	var from_tr: LaneTrack = get_track(from_track_id)
	var blocked_tr: LaneTrack = get_track(blocked_conn_track_id)
	if from_tr == null or blocked_tr == null:
		return out
	if blocked_tr.next_track_ids.is_empty():
		return out
	var blocked_exit: LaneTrack = get_track(blocked_tr.next_track_ids[0])
	if blocked_exit == null:
		return out

	for cand_conn_id in from_tr.next_track_ids:
		if cand_conn_id == blocked_conn_track_id:
			continue
		var cand_conn: LaneTrack = get_track(cand_conn_id)
		if cand_conn == null or cand_conn.kind != LaneTrack.TrackKind.JUNCTION_CONNECTOR:
			continue
		if cand_conn.next_track_ids.is_empty():
			continue
		var cand_exit_id: int = cand_conn.next_track_ids[0]
		var cand_exit: LaneTrack = get_track(cand_exit_id)
		if cand_exit == null:
			continue
		if cand_exit.segment_id != blocked_exit.segment_id:
			continue
		if cand_exit.is_forward_dir != blocked_exit.is_forward_dir:
			continue
		if can_reach_node(cand_exit_id, target_node_id, allow_lane_changes):
			out.append(cand_conn_id)
	return out

func debug_summary() -> String:
	var seg_lane_cnt: int = tracks.size() - junction_connector_count
	return "Tracks=%d (SegLanes=%d, Connectors=%d) Bridges=%d LaneChangeLinks=%d Spawners=%d Sinks=%d" % [
		tracks.size(),
		seg_lane_cnt,
		junction_connector_count,
		continuation_bridge_count,
		lane_change_link_count,
		spawner_node_ids.size(),
		sink_node_ids.size()
	]

# =============================================================================
# Internal Graph Construction
# =============================================================================

func _build_segment_lane_change_links(seg_ids: Array[int], config: TrafficConfig) -> void:
	if seg_ids.size() < 2:
		return
	for i in range(seg_ids.size()):
		var tr_a: LaneTrack = tracks[seg_ids[i]]
		if tr_a.length < config.min_segment_len_for_lane_change:
			continue
		for j in range(i + 1, seg_ids.size()):
			var tr_b: LaneTrack = tracks[seg_ids[j]]
			if tr_b.length < config.min_segment_len_for_lane_change:
				continue
			if tr_a.is_forward_dir != tr_b.is_forward_dir:
				continue
			if absi(tr_a.lane_index - tr_b.lane_index) != 1:
				continue
			tr_a.lane_change_neighbor_ids.append(tr_b.id)
			tr_b.lane_change_neighbor_ids.append(tr_a.id)
			lane_change_link_count += 2

# Bridges incoming -> outgoing tracks across a degree-2 CONTINUATION node by matching
# actual world-space XZ positions and travel headings (NEVER raw lane_index).
func _bridge_continuation_node(node: JunctionNode, config: TrafficConfig) -> void:
	var arriving: Array[int] = node_arriving_tracks.get(node.id, [] as Array[int])
	var departing: Array[int] = node_departing_tracks.get(node.id, [] as Array[int])
	if arriving.is_empty() or departing.is_empty():
		return

	var max_dist: float = config.continuation_match_radius
	var min_dot: float = config.continuation_min_dir_dot

	var candidates: Array[Dictionary] = []
	for a_id in arriving:
		var tr_a: LaneTrack = tracks[a_id]
		for b_id in departing:
			var tr_b: LaneTrack = tracks[b_id]
			if tr_a.segment_id == tr_b.segment_id:
				continue
			var dist_xz: float = Vector2(
				tr_a.end_pos.x - tr_b.start_pos.x,
				tr_a.end_pos.z - tr_b.start_pos.z
			).length()
			if dist_xz > max_dist:
				continue
			var align_dot: float = tr_a.end_dir.dot(tr_b.start_dir)
			if align_dot < min_dot:
				continue
			candidates.append({
				"a_id": a_id,
				"b_id": b_id,
				"score": dist_xz + (1.0 - align_dot) * 0.5
			})

	candidates.sort_custom(func(x: Dictionary, y: Dictionary) -> bool:
		return float(x["score"]) < float(y["score"])
	)

	var used_a: Dictionary = {}
	var used_b: Dictionary = {}
	for cand in candidates:
		var a_id: int = int(cand["a_id"])
		var b_id: int = int(cand["b_id"])
		if used_a.has(a_id) or used_b.has(b_id):
			continue
		used_a[a_id] = true
		used_b[b_id] = true
		_link_forward(a_id, b_id)
		continuation_bridge_count += 1

func _build_junction_connectors(node: JunctionNode, config: TrafficConfig, graph: RoadGraph) -> void:
	var node_conns: Array[int] = node_connector_tracks.get(node.id, [] as Array[int])
	for conn_item in node.active_lane_connections:
		var conn: Dictionary = conn_item
		var fp: String = str(conn.get("from_port_id", ""))
		var fl: int = int(conn.get("from_lane", -1))
		var tp: String = str(conn.get("to_port_id", ""))
		var tl: int = int(conn.get("to_lane", -1))
		if fp.is_empty() or tp.is_empty() or fl < 0 or tl < 0:
			continue

		var eff_fp: String = fp
		var eff_fl: int = fl
		var f_port: ConnectionPort = graph.ports.get(fp)
		if f_port != null and not f_port.effective_route_port_id.is_empty():
			eff_fp = f_port.effective_route_port_id
			if f_port.effective_lane_map.has(fl):
				eff_fl = int(f_port.effective_lane_map[fl])

		var eff_tp: String = tp
		var eff_tl: int = tl
		var t_port: ConnectionPort = graph.ports.get(tp)
		if t_port != null and not t_port.effective_route_port_id.is_empty():
			eff_tp = t_port.effective_route_port_id
			if t_port.effective_lane_map.has(tl):
				eff_tl = int(t_port.effective_lane_map[tl])

		var from_key: String = _port_lane_key(eff_fp, eff_fl)
		var to_key: String = _port_lane_key(eff_tp, eff_tl)
		if not arriving_by_port_lane.has(from_key) or not departing_by_port_lane.has(to_key):
			continue

		var from_tid: int = int(arriving_by_port_lane[from_key])
		var to_tid: int = int(departing_by_port_lane[to_key])
		var from_tr: LaneTrack = tracks[from_tid]
		var to_tr: LaneTrack = tracks[to_tid]

		var ckey: String = str(conn.get("key", ""))
		if ckey.is_empty():
			ckey = LaneConnectorAlgo.make_connection_key(fp, fl, tp, tl)

		var conn_speed: float = minf(from_tr.base_speed_limit, to_tr.base_speed_limit)
		var cid: int = tracks.size()
		var conn_tr: LaneTrack = LaneTrack.build_from_connector(
			cid, node, conn, ckey, from_tr, to_tr, conn_speed, config
		)
		tracks.append(conn_tr)
		connector_by_key[ckey] = cid
		node_conns.append(cid)
		_link_forward(from_tid, cid)
		_link_forward(cid, to_tid)
		junction_connector_count += 1

	node_connector_tracks[node.id] = node_conns

func _link_forward(from_tid: int, to_tid: int) -> void:
	var a: LaneTrack = tracks[from_tid]
	var b: LaneTrack = tracks[to_tid]
	if not a.next_track_ids.has(to_tid):
		a.next_track_ids.append(to_tid)
	if not b.prev_track_ids.has(from_tid):
		b.prev_track_ids.append(from_tid)

# Reverse BFS from all tracks arriving at `target_node_id`, producing both
# lane-change-allowed and no-lane-change instant reachability bitmasks.
func _compute_reachability_for_node(target_node_id: String) -> void:
	_reachability_with_lc[target_node_id] = _run_reverse_bfs(target_node_id, true)
	_reachability_no_lc[target_node_id] = _run_reverse_bfs(target_node_id, false)

func _run_reverse_bfs(target_node_id: String, include_lane_changes: bool) -> PackedByteArray:
	var reached: PackedByteArray = PackedByteArray()
	reached.resize(tracks.size())
	var seeds: Array[int] = node_arriving_tracks.get(target_node_id, [] as Array[int])
	if seeds.is_empty():
		return reached

	var queue: Array[int] = []
	var head: int = 0
	for tid in seeds:
		if tid >= 0 and tid < tracks.size() and reached[tid] == 0:
			reached[tid] = 1
			queue.append(tid)

	while head < queue.size():
		var cur_id: int = queue[head]
		head += 1
		var cur_tr: LaneTrack = tracks[cur_id]
		for prev_id in cur_tr.prev_track_ids:
			if reached[prev_id] == 0:
				reached[prev_id] = 1
				queue.append(prev_id)
		if include_lane_changes:
			for nb_id in cur_tr.lane_change_neighbor_ids:
				if reached[nb_id] == 0:
					reached[nb_id] = 1
					queue.append(nb_id)

	return reached

static func _port_lane_key(port_id: String, lane_index: int) -> String:
	return "%s|%d" % [port_id, lane_index]

static func _get_road_speed_limit(_rt: RoadType, config: TrafficConfig) -> float:
	# Hook for future per-RoadType speed limits (e.g. highway vs local street).
	return config.default_speed_limit
