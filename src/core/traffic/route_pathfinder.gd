class_name RoutePathfinder
extends RefCounted

# True A* lane-level pathfinder over RouteGraph.
# Returns a Dictionary:
#   {"ok": bool, "track_ids": Array[int], "cost_sec": float, "lane_changes": int, "iterations": int}
#
# How routes work:
#   - Consecutive tracks on DIFFERENT segments = driving forward (via CONTINUATION or JUNCTION_CONNECTOR).
#   - Consecutive tracks on the SAME segment = planned mandatory lane change before the next junction.

const UTURN_COST_PENALTY_SEC: float = 4.0

static func is_uturn_conn_key(conn_key: String) -> bool:
	var p1: int = conn_key.find("|")
	if p1 <= 0:
		return false
	var p2: int = conn_key.find("|", p1 + 1)
	if p2 < 0:
		return false
	var p3: int = conn_key.find("|", p2 + 1)
	if p3 < 0:
		return false
	return (p3 - p2 - 1) == p1 and conn_key.substr(0, p1) == conn_key.substr(p2 + 1, p1)

static func find_route(
	rgraph: RouteGraph,
	start_track_id: int,
	target_node_id: String,
	config: TrafficConfig,
	allow_lane_changes: bool = true
) -> Dictionary:
	var empty_tracks: Array[int] = []
	if rgraph == null or config == null:
		return {"ok": false, "track_ids": empty_tracks, "cost_sec": INF, "lane_changes": 0, "iterations": 0}

	var start_tr: LaneTrack = rgraph.get_track(start_track_id)
	if start_tr == null:
		return {"ok": false, "track_ids": empty_tracks, "cost_sec": INF, "lane_changes": 0, "iterations": 0}

	# O(1) dead-end / orphan early-out using precomputed reachability.
	if not rgraph.can_reach_node(start_track_id, target_node_id, allow_lane_changes):
		return {"ok": false, "track_ids": empty_tracks, "cost_sec": INF, "lane_changes": 0, "iterations": 0}

	# Already on a lane that finishes directly at the target node.
	if start_tr.kind == LaneTrack.TrackKind.SEGMENT_LANE and start_tr.to_node_id == target_node_id:
		var single: Array[int] = [start_track_id]
		return {
			"ok": true,
			"track_ids": single,
			"cost_sec": _track_travel_time(start_tr),
			"lane_changes": 0,
			"iterations": 1
		}

	var target_pos: Vector3 = rgraph.get_node_pos(target_node_id)
	var inv_max_speed: float = 1.0 / maxf(config.max_speed, 1.0)
	var track_count: int = rgraph.tracks.size()
	var u_turn_penalty: float = config.route_u_turn_penalty_sec if config.route_u_turn_penalty_sec > 0.0 else UTURN_COST_PENALTY_SEC

	# Dense arrays indexed by track_id (zero per-node Dictionary allocations).
	var g_cost: PackedFloat32Array = PackedFloat32Array()
	g_cost.resize(track_count)
	var came_from: PackedInt32Array = PackedInt32Array()
	came_from.resize(track_count)
	var closed: PackedByteArray = PackedByteArray()
	closed.resize(track_count)
	var seg_shifts: PackedInt32Array = PackedInt32Array()
	seg_shifts.resize(track_count)

	for i in range(track_count):
		g_cost[i] = INF
		came_from[i] = -1
		seg_shifts[i] = 0

	var start_g: float = _track_travel_time(start_tr)
	g_cost[start_track_id] = start_g
	var start_h: float = _heuristic_sec(start_tr.end_pos, target_pos, inv_max_speed)

	# Parallel arrays implementing a lightweight binary min-heap.
	var heap_ids: Array[int] = []
	var heap_f: Array[float] = []
	_heap_push(heap_ids, heap_f, start_track_id, start_g + start_h)

	var iterations: int = 0
	var max_iters: int = config.pathfinder_max_iterations
	var goal_track_id: int = -1

	while not heap_ids.is_empty() and iterations < max_iters:
		iterations += 1
		var cur_id: int = _heap_pop(heap_ids, heap_f)
		if closed[cur_id] == 1:
			continue
		closed[cur_id] = 1

		var cur_tr: LaneTrack = rgraph.tracks[cur_id]
		# Goal check happens when popping the lowest-f candidate -> guarantees optimal route!
		if cur_tr.kind == LaneTrack.TrackKind.SEGMENT_LANE and cur_tr.to_node_id == target_node_id:
			goal_track_id = cur_id
			break

		var cur_g: float = g_cost[cur_id]

		# 1. Expand forward physical edges (CONTINUATION bridges & JUNCTION_CONNECTORs)
		for next_id in cur_tr.next_track_ids:
			if closed[next_id] == 1:
				continue
			if not rgraph.can_reach_node(next_id, target_node_id, allow_lane_changes):
				continue
			var next_tr: LaneTrack = rgraph.tracks[next_id]
			var step_cost: float = _track_travel_time(next_tr)
			if next_tr.kind == LaneTrack.TrackKind.JUNCTION_CONNECTOR and is_uturn_conn_key(next_tr.conn_key):
				step_cost += u_turn_penalty
			# Tiny tiebreaker favoring matching lane indices across seamless/junction exits
			if cur_tr.kind == LaneTrack.TrackKind.SEGMENT_LANE \
					and next_tr.kind == LaneTrack.TrackKind.SEGMENT_LANE \
					and cur_tr.lane_index != next_tr.lane_index:
				step_cost += config.route_junction_shift_tiebreak

			var cand_g: float = cur_g + step_cost
			if cand_g + 0.0001 < g_cost[next_id]:
				g_cost[next_id] = cand_g
				came_from[next_id] = cur_id
				seg_shifts[next_id] = 0
				var h: float = _heuristic_sec(next_tr.end_pos, target_pos, inv_max_speed)
				_heap_push(heap_ids, heap_f, next_id, cand_g + h)

		# 2. Expand intra-segment lane-change edges (only when segment has room for another shift)
		if allow_lane_changes and cur_tr.kind == LaneTrack.TrackKind.SEGMENT_LANE:
			var next_shift_count: int = seg_shifts[cur_id] + 1
			var min_needed_len: float = float(next_shift_count) * config.lc_min_merge_length + 3.0
			if cur_tr.length >= min_needed_len:
				# Prefer shifting early on long, spacious segments rather than waiting for a
				# cramped short segment right before a downstream junction.
				var ideal_len: float = maxf(65.0, cur_tr.avg_speed_limit * 2.5) + float(next_shift_count - 1) * 28.0
				var shortness: float = clampf((ideal_len - cur_tr.length) / ideal_len, 0.0, 1.0)
				var short_seg_penalty: float = shortness * shortness * 4.5
				var late_tiebreak: float = minf(cur_g * 0.03, 0.9)
				var lc_cost: float = config.route_lane_change_penalty_sec + short_seg_penalty + late_tiebreak

				for nb_id in cur_tr.lane_change_neighbor_ids:
					if closed[nb_id] == 1:
						continue
					if not rgraph.can_reach_node(nb_id, target_node_id, allow_lane_changes):
						continue
					var nb_tr: LaneTrack = rgraph.tracks[nb_id]
					var cand_g: float = cur_g + lc_cost
					if cand_g + 0.0001 < g_cost[nb_id]:
						g_cost[nb_id] = cand_g
						came_from[nb_id] = cur_id
						seg_shifts[nb_id] = next_shift_count
						var h: float = _heuristic_sec(nb_tr.end_pos, target_pos, inv_max_speed)
						_heap_push(heap_ids, heap_f, nb_id, cand_g + h)

	if goal_track_id < 0:
		return {
			"ok": false,
			"track_ids": empty_tracks,
			"cost_sec": INF,
			"lane_changes": 0,
			"iterations": iterations
		}

	# Reconstruct route backwards
	var rev: Array[int] = []
	var walk: int = goal_track_id
	var safety: int = 0
	while walk >= 0 and safety <= track_count:
		safety += 1
		rev.append(walk)
		walk = came_from[walk]

	var route: Array[int] = []
	var lc_count: int = 0
	for i in range(rev.size() - 1, -1, -1):
		var tid: int = rev[i]
		if not route.is_empty():
			var prev_tr: LaneTrack = rgraph.tracks[route[route.size() - 1]]
			var this_tr: LaneTrack = rgraph.tracks[tid]
			if prev_tr.kind == LaneTrack.TrackKind.SEGMENT_LANE \
					and this_tr.kind == LaneTrack.TrackKind.SEGMENT_LANE \
					and prev_tr.segment_id == this_tr.segment_id:
				lc_count += 1
		route.append(tid)

	return {
		"ok": true,
		"track_ids": route,
		"cost_sec": float(g_cost[goal_track_id]),
		"lane_changes": lc_count,
		"iterations": iterations
	}

# Finds the best route departing from an ENDPOINT node (picking the best reachable starting lane,
# optionally preferring lanes with fewer cars via `lane_counts: Dictionary` {track_id -> int}).
static func find_best_route_from_node(
	rgraph: RouteGraph,
	start_node_id: String,
	target_node_id: String,
	config: TrafficConfig,
	lane_counts: Dictionary = {},
	allow_lane_changes: bool = true
) -> Dictionary:
	var dep_tracks: Array[int] = rgraph.node_departing_tracks.get(start_node_id, [] as Array[int])
	var best_res: Dictionary = {
		"ok": false,
		"track_ids": [] as Array[int],
		"cost_sec": INF,
		"lane_changes": 0,
		"iterations": 0
	}
	var best_score: float = INF

	for start_tid in dep_tracks:
		if not rgraph.can_reach_node(start_tid, target_node_id, allow_lane_changes):
			continue
		var res: Dictionary = find_route(rgraph, start_tid, target_node_id, config, allow_lane_changes)
		if not bool(res.get("ok", false)):
			continue
		var count_here: int = int(lane_counts.get(start_tid, 0))
		# Balance spawns across lanes while still preferring genuinely faster/cleaner routes.
		var score: float = float(res.get("cost_sec", INF)) + float(count_here) * 1.5
		if score < best_score:
			best_score = score
			best_res = res

	return best_res

static func _track_travel_time(tr: LaneTrack) -> float:
	if tr.length <= 0.001:
		return 0.01
	return tr.length / maxf(tr.avg_speed_limit, 1.0)

static func _heuristic_sec(from_pos: Vector3, to_pos: Vector3, inv_max_speed: float) -> float:
	var dx: float = to_pos.x - from_pos.x
	var dz: float = to_pos.z - from_pos.z
	return sqrt(dx * dx + dz * dz) * inv_max_speed

# =============================================================================
# Lightweight Binary Min-Heap Helpers
# =============================================================================

static func _heap_push(ids: Array[int], costs: Array[float], tid: int, f_val: float) -> void:
	ids.append(tid)
	costs.append(f_val)
	var idx: int = ids.size() - 1
	while idx > 0:
		var parent: int = (idx - 1) >> 1
		if costs[idx] < costs[parent]:
			var tmp_id: int = ids[idx]
			var tmp_f: float = costs[idx]
			ids[idx] = ids[parent]
			costs[idx] = costs[parent]
			ids[parent] = tmp_id
			costs[parent] = tmp_f
			idx = parent
		else:
			break

static func _heap_pop(ids: Array[int], costs: Array[float]) -> int:
	var top: int = ids[0]
	var last_idx: int = ids.size() - 1
	if last_idx == 0:
		ids.pop_back()
		costs.pop_back()
		return top

	ids[0] = ids[last_idx]
	costs[0] = costs[last_idx]
	ids.pop_back()
	costs.pop_back()

	var n: int = ids.size()
	var idx: int = 0
	while true:
		var left: int = (idx << 1) + 1
		var right: int = left + 1
		var smallest: int = idx
		if left < n and costs[left] < costs[smallest]:
			smallest = left
		if right < n and costs[right] < costs[smallest]:
			smallest = right
		if smallest != idx:
			var tmp_id: int = ids[idx]
			var tmp_f: float = costs[idx]
			ids[idx] = ids[smallest]
			costs[idx] = costs[smallest]
			ids[smallest] = tmp_id
			costs[smallest] = tmp_f
			idx = smallest
		else:
			break
	return top
