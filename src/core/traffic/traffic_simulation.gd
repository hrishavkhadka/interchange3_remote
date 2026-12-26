class_name TrafficSimulation
extends RefCounted

# =============================================================================
# Core 1D Arc-Length Traffic Simulation Coordinator (Pure RefCounted).
# Completely decoupled from RoadGraph.to_snapshot() and Godot scene nodes.
# Designed for 100-250+ simultaneous vehicles at 60 FPS using dense per-track occupancy.
# =============================================================================

var config: TrafficConfig = TrafficConfig.new()
var route_graph: RouteGraph = RouteGraph.new()
var driver: VehicleDriver = VehicleDriver.new()
var spawner: TrafficSpawner = TrafficSpawner.new()

var vehicles: Array[VehicleAgent] = []
var running: bool = false
var speed_multiplier: float = 1.0

var total_spawned: int = 0
var total_cleared: int = 0
var total_lane_changes: int = 0
var total_rerouted_on_edit: int = 0

var _next_vehicle_id: int = 1
var _color_seed: int = 0

# Dense occupancy array indexed by track_id -> Array[Dictionary] of {"v": VehicleAgent, "s": float}
var _track_occ: Array = []

func rebuild_from_graph(graph: RoadGraph) -> void:
	# Snapshot each living vehicle's semantic location BEFORE rebuilding track IDs
	var saved_locs: Array[Dictionary] = []
	for v in vehicles:
		var cur_tr: LaneTrack = route_graph.get_track(v.current_track_id())
		if cur_tr == null:
			saved_locs.append({"valid": false})
			continue
		saved_locs.append({
			"valid": true,
			"kind": cur_tr.kind,
			"segment_id": cur_tr.segment_id,
			"lane_index": cur_tr.lane_index,
			"conn_key": cur_tr.conn_key,
			"world_pos": v.world_pos
		})

	route_graph.rebuild(graph, config)
	spawner.refresh_valid_pairs(route_graph, config.enable_lane_changes)

	# Keep unaffected vehicles alive and cleanly despawn only those whose road vanished or broke
	var kept: Array[VehicleAgent] = []
	var despawned_count: int = 0
	var rerouted_count: int = 0

	for i in range(vehicles.size()):
		var v: VehicleAgent = vehicles[i]
		var loc: Dictionary = saved_locs[i]
		if not bool(loc.get("valid", false)):
			despawned_count += 1
			continue

		var new_tid: int = _match_track_after_rebuild(loc)
		if new_tid < 0:
			despawned_count += 1
			continue

		var new_route_res: Dictionary = RoutePathfinder.find_route(
			route_graph, new_tid, v.target_node_id, config, config.enable_lane_changes
		)
		if not bool(new_route_res.get("ok", false)):
			despawned_count += 1
			continue

		var new_tr: LaneTrack = route_graph.get_track(new_tid)
		v.finish_lane_change()
		v.route_track_ids = new_route_res["track_ids"]
		v.step_idx = 0
		v.s = new_tr.project_point_xz(loc["world_pos"])
		v.avoid_track_id = -1
		v.avoid_timer = 0.0
		v.reserved_node_id = ""
		v.reserved_conn_key = ""
		v.is_committed_to_junction = false
		v.sync_world_pose(route_graph)
		kept.append(v)
		rerouted_count += 1

	vehicles = kept
	total_rerouted_on_edit += rerouted_count
	_rebuild_occupancy()

	print("[TRAFFIC GRAPH] Rebuilt: %s | ValidOD=%d | Kept=%d Dropped=%d" % [
		route_graph.debug_summary(),
		spawner.valid_od_pairs.size(),
		kept.size(),
		despawned_count
	])

func clear_vehicles() -> void:
	vehicles.clear()
	total_spawned = 0
	total_cleared = 0
	total_lane_changes = 0
	_next_vehicle_id = 1
	_color_seed = 0
	spawner.reset()
	_rebuild_occupancy()

func step(dt: float) -> void:
	if not running or dt <= 0.0:
		return
	var scaled_dt: float = dt * maxf(speed_multiplier, 0.0)
	if scaled_dt <= 0.0:
		return

	# Subdivide high speed-multiplier ticks so cars never tunnel past leaders or stop lines
	var max_substep: float = 0.05
	var substeps: int = maxi(1, int(ceilf(scaled_dt / max_substep)))
	var sub_dt: float = scaled_dt / float(substeps)

	for _sub in range(substeps):
		_step_single(sub_dt)

# Attempts to spawn one vehicle from `src_node_id` to `dst_node_id` on the best clear lane.
func try_spawn_between(src_node_id: String, dst_node_id: String) -> bool:
	if vehicles.size() >= config.max_vehicles:
		return false
	if src_node_id == dst_node_id:
		return false

	var dep_tracks: Array[int] = route_graph.node_departing_tracks.get(src_node_id, [] as Array[int])
	if dep_tracks.is_empty():
		return false

	# Build quick per-lane counts for balanced lane selection
	var lane_counts: Dictionary = {}
	for tid in dep_tracks:
		if tid >= 0 and tid < _track_occ.size():
			var occ_arr: Array = _track_occ[tid]
			lane_counts[tid] = occ_arr.size()
		else:
			lane_counts[tid] = 0

	# Prefer direct lanes first (avoid unnecessary cross-weaving), balancing evenly among equal lanes
	var best_res: Dictionary = {}
	var best_score: float = INF
	for tid in dep_tracks:
		if not route_graph.can_reach_node(tid, dst_node_id, config.enable_lane_changes):
			continue
		if not _is_lane_entrance_clear(tid, config.spawn_clear_distance):
			continue
		var res: Dictionary = RoutePathfinder.find_route(
			route_graph, tid, dst_node_id, config, config.enable_lane_changes
		)
		if not bool(res.get("ok", false)):
			continue
		var score: float = float(res["cost_sec"]) + float(int(lane_counts.get(tid, 0))) * 0.45
		if score < best_score:
			best_score = score
			best_res = res

	if best_res.is_empty():
		return false

	var track_ids: Array[int] = best_res["track_ids"]
	var start_tr: LaneTrack = route_graph.get_track(track_ids[0])
	if start_tr == null:
		return false

	var v := VehicleAgent.new()
	v.id = _next_vehicle_id
	_next_vehicle_id += 1
	v.color_seed = _color_seed
	_color_seed += 1
	v.length = config.vehicle_length
	v.width = config.vehicle_width
	v.target_node_id = dst_node_id
	v.route_track_ids = track_ids
	v.step_idx = 0
	v.s = minf(1.0, start_tr.length * 0.25)
	v.speed = minf(start_tr.sample_speed_limit(v.s) * 0.35, 5.0)
	v.sync_world_pose(route_graph)

	vehicles.append(v)
	total_spawned += 1

	# Immediately register in occupancy so another spawn in the same tick sees this car
	if track_ids[0] >= 0 and track_ids[0] < _track_occ.size():
		var occ_list: Array = _track_occ[track_ids[0]]
		occ_list.append({"v": v, "s": v.s})
		occ_list.sort_custom(_sort_occ_by_s)
	return true

func debug_summary() -> String:
	return "Cars=%d/%d Spawned=%d Cleared=%d LC=%d OD=%d" % [
		vehicles.size(),
		config.max_vehicles,
		total_spawned,
		total_cleared,
		total_lane_changes,
		spawner.valid_od_pairs.size()
	]

# =============================================================================
# Single Fixed-Timestep Update
# =============================================================================

func _step_single(dt: float) -> void:
	_rebuild_occupancy()
	spawner.step(dt, self)

	var despawn_ids: Dictionary = {}

	for v in vehicles:
		# Update per-car timers
		if v.lc_cooldown > 0.0:
			v.lc_cooldown = maxf(0.0, v.lc_cooldown - dt)
		if v.avoid_timer > 0.0:
			v.avoid_timer = maxf(0.0, v.avoid_timer - dt)
			if v.avoid_timer <= 0.0:
				v.avoid_track_id = -1

		var cur_tid: int = v.current_track_id()
		var cur_tr: LaneTrack = route_graph.get_track(cur_tid)
		if cur_tr == null:
			despawn_ids[v.id] = true
			continue

		# Sense local car ahead
		var leader_info: Dictionary = _find_leader(v)
		var has_leader: bool = bool(leader_info.get("has_leader", false))
		var leader_gap: float = float(leader_info.get("gap", INF))
		var leader_speed: float = float(leader_info.get("speed", 0.0))

		# Evaluate mandatory or optional lane changes (only when not already mid-merge)
		var mandatory_lc: bool = (not v.is_changing_lanes) and v.is_next_step_same_segment(route_graph)
		if not v.is_changing_lanes and cur_tr.kind == LaneTrack.TrackKind.SEGMENT_LANE:
			if mandatory_lc:
				_try_mandatory_lane_change(v, cur_tr)
				mandatory_lc = (not v.is_changing_lanes) and v.is_next_step_same_segment(route_graph)
			elif config.enable_lane_changes and v.lc_cooldown <= 0.0:
				var track_lim_chk: float = cur_tr.sample_speed_limit(v.s)
				if driver.should_attempt_overtake(v, has_leader, leader_gap, leader_speed, track_lim_chk, config):
					_try_overtake_lane_change(v, cur_tr, leader_gap)

		# Local speed limit (respects road bends + upcoming junction curve entry speed)
		var track_limit: float = _sample_effective_speed_limit(v, cur_tr)

		# Stop-line distance: reserve enough room before the junction mouth for all remaining
		# mandatory lane shifts on this segment so the car never overshoots past its merge zone.
		var stop_dist: float = INF
		if mandatory_lc:
			var pending_lcs: int = _count_consecutive_mandatory_lcs(v)
			var reserve: float = minf(cur_tr.length * 0.65, 5.5 + float(maxi(0, pending_lcs - 1)) * 4.5)
			var deadline_s: float = maxf(cur_tr.length - reserve, 0.5)
			if v.s >= deadline_s - 20.0:
				stop_dist = maxf(deadline_s - v.s, 0.0)

		# Milestone 5C hook: junction reservation caution cap & stop line plug in right here
		var junction_speed_cap: float = INF

		# Independent per-vehicle driving decision
		var cmd: Dictionary = driver.compute_drive_command(
			v, track_limit, has_leader, leader_gap, leader_speed, stop_dist, junction_speed_cap, config
		)
		v.accel = float(cmd["accel"])
		v.state = cmd["state"] as VehicleAgent.DriveState

		if not v.is_changing_lanes and cur_tr.kind == LaneTrack.TrackKind.JUNCTION_CONNECTOR:
			v.state = VehicleAgent.DriveState.IN_JUNCTION

		# Stuck-car timer & watchdog fallback
		if v.speed < config.stuck_speed_threshold:
			v.stuck_timer += dt
			if v.stuck_timer >= config.stuck_nudge_time:
				v.state = VehicleAgent.DriveState.STUCK
				if (not has_leader or leader_gap > config.min_bumper_gap + 2.5) and stop_dist > 3.0:
					v.speed = maxf(v.speed, config.stuck_nudge_speed)
					v.stuck_timer = 0.0
		else:
			v.stuck_timer = 0.0

		# Integrate 1D speed and distance
		v.speed = clampf(v.speed + v.accel * dt, 0.0, config.max_speed)
		var move_dist: float = v.speed * dt
		if _advance_vehicle(v, move_dist):
			despawn_ids[v.id] = true
		else:
			v.sync_world_pose(route_graph)

	# Compact cleared/despawned vehicles
	if not despawn_ids.is_empty():
		var alive: Array[VehicleAgent] = []
		for v in vehicles:
			if not despawn_ids.has(v.id):
				alive.append(v)
		vehicles = alive

# Returns true if vehicle reached its sink and should be despawned.
func _advance_vehicle(v: VehicleAgent, move_dist: float) -> bool:
	var rem_move: float = move_dist
	var safety: int = 0
	while rem_move > 0.00001 and safety < 8:
		safety += 1
		if v.is_changing_lanes:
			var rem_lc: float = v.lc_length - v.lc_dist
			if rem_move < rem_lc:
				v.lc_dist += rem_move
				return false
			rem_move -= rem_lc
			var target_tid: int = v.lc_target_track_id
			var target_s: float = v.lc_target_end_s
			v.finish_lane_change()
			if v.step_idx + 1 < v.route_track_ids.size() and v.route_track_ids[v.step_idx + 1] == target_tid:
				v.step_idx += 1
			v.s = target_s
			continue

		var cur_tr: LaneTrack = route_graph.get_track(v.current_track_id())
		if cur_tr == null:
			return true
		var rem_track: float = cur_tr.length - v.s
		if rem_move < rem_track:
			v.s += rem_move
			return false

		# Guard: never silently jump sideways onto a same-segment lane if mandatory merge hasn't happened
		if v.is_next_step_same_segment(route_graph):
			v.s = maxf(cur_tr.length - 0.1, 0.0)
			v.speed = 0.0
			return false

		rem_move -= rem_track
		v.step_idx += 1
		if v.step_idx >= v.route_track_ids.size():
			total_cleared += 1
			return true
		v.s = 0.0

	return false

# =============================================================================
# Local Sensing: Dense Occupancy Index & Multi-Step Leader Scan
# =============================================================================

func _rebuild_occupancy() -> void:
	var n_tracks: int = route_graph.tracks.size()
	if _track_occ.size() != n_tracks:
		_track_occ.resize(n_tracks)
		for i in range(n_tracks):
			_track_occ[i] = []
	else:
		for i in range(n_tracks):
			(_track_occ[i] as Array).clear()

	for v in vehicles:
		if v.is_changing_lanes:
			if v.lc_target_track_id >= 0 and v.lc_target_track_id < n_tracks:
				var tgt_arr: Array = _track_occ[v.lc_target_track_id]
				tgt_arr.append({"v": v, "s": v.lc_projected_target_s()})
			# Hold rear-tail protection at departure point until halfway out of the old lane
			if v.lc_progress() < 0.45 and v.lc_from_track_id >= 0 and v.lc_from_track_id < n_tracks:
				var from_arr: Array = _track_occ[v.lc_from_track_id]
				from_arr.append({"v": v, "s": v.lc_from_start_s})
		else:
			var tid: int = v.current_track_id()
			if tid >= 0 and tid < n_tracks:
				var arr: Array = _track_occ[tid]
				arr.append({"v": v, "s": v.s})

	for i in range(n_tracks):
		var arr: Array = _track_occ[i]
		if arr.size() > 1:
			arr.sort_custom(_sort_occ_by_s)

static func _sort_occ_by_s(a: Dictionary, b: Dictionary) -> bool:
	return float(a["s"]) < float(b["s"])

func _is_lane_entrance_clear(track_id: int, clear_dist: float) -> bool:
	if track_id < 0 or track_id >= _track_occ.size():
		return false
	var arr: Array = _track_occ[track_id]
	for item in arr:
		var rec: Dictionary = item
		if float(rec["s"]) < clear_dist:
			return false
	return true

func _find_leader(v: VehicleAgent) -> Dictionary:
	var scan_tid: int = v.lc_target_track_id if v.is_changing_lanes else v.current_track_id()
	var scan_s: float = v.lc_projected_target_s() if v.is_changing_lanes else v.s
	var scan_step_idx: int = (v.step_idx + 1) if v.is_changing_lanes else v.step_idx

	# 1. Check current (or merge-target) track
	var hit_cur: Dictionary = _find_next_on_track(scan_tid, scan_s, v)
	if bool(hit_cur.get("found", false)):
		return {"has_leader": true, "gap": float(hit_cur["gap"]), "speed": float(hit_cur["speed"])}

	# 2. Walk forward along upcoming route tracks (across CONTINUATION seams & junction connectors)
	var cur_tr: LaneTrack = route_graph.get_track(scan_tid)
	if cur_tr == null:
		return {"has_leader": false, "gap": INF, "speed": 0.0}

	var accum: float = maxf(cur_tr.length - scan_s, 0.0)
	var max_step: int = mini(scan_step_idx + config.follow_lookahead_steps, v.route_track_ids.size())
	var prev_tr: LaneTrack = cur_tr

	for idx in range(scan_step_idx + 1, max_step):
		var nxt_tid: int = v.route_track_ids[idx]
		var nxt_tr: LaneTrack = route_graph.get_track(nxt_tid)
		if nxt_tr == null:
			break
		if prev_tr.kind == LaneTrack.TrackKind.SEGMENT_LANE \
				and nxt_tr.kind == LaneTrack.TrackKind.SEGMENT_LANE \
				and prev_tr.segment_id == nxt_tr.segment_id:
			break

		var nxt_hit: Dictionary = _find_first_on_track(nxt_tid, v, accum)
		if bool(nxt_hit.get("found", false)):
			return {"has_leader": true, "gap": float(nxt_hit["gap"]), "speed": float(nxt_hit["speed"])}

		accum += nxt_tr.length
		prev_tr = nxt_tr
		if accum > 55.0:
			break

	return {"has_leader": false, "gap": INF, "speed": 0.0}

func _find_next_on_track(track_id: int, from_s: float, self_v: VehicleAgent) -> Dictionary:
	if track_id < 0 or track_id >= _track_occ.size():
		return {"found": false}
	var arr: Array = _track_occ[track_id]
	var n: int = arr.size()
	if n == 0:
		return {"found": false}

	var lo: int = 0
	var hi: int = n
	while lo < hi:
		var mid: int = (lo + hi) >> 1
		if float((arr[mid] as Dictionary)["s"]) <= from_s:
			lo = mid + 1
		else:
			hi = mid

	for k in range(lo, n):
		var rec: Dictionary = arr[k]
		var other: VehicleAgent = rec["v"]
		if other == self_v:
			continue
		var d: float = float(rec["s"])
		var gap: float = maxf(0.0, (d - from_s) - 0.5 * (self_v.length + other.length))
		return {"found": true, "gap": gap, "speed": other.speed, "s": d, "v": other}
	return {"found": false}

func _find_first_on_track(track_id: int, self_v: VehicleAgent, dist_to_track_start: float) -> Dictionary:
	if track_id < 0 or track_id >= _track_occ.size():
		return {"found": false}
	var arr: Array = _track_occ[track_id]
	for item in arr:
		var rec: Dictionary = item
		var other: VehicleAgent = rec["v"]
		if other == self_v:
			continue
		var d: float = float(rec["s"])
		var gap: float = maxf(0.0, dist_to_track_start + d - 0.5 * (self_v.length + other.length))
		return {"found": true, "gap": gap, "speed": other.speed}
	return {"found": false}

func _find_prev_on_track(track_id: int, from_s: float, self_v: VehicleAgent) -> Dictionary:
	if track_id < 0 or track_id >= _track_occ.size():
		return {"found": false}
	var arr: Array = _track_occ[track_id]
	var best_s: float = -INF
	var best_v: VehicleAgent = null
	for item in arr:
		var rec: Dictionary = item
		var other: VehicleAgent = rec["v"]
		if other == self_v:
			continue
		var d: float = float(rec["s"])
		if d <= from_s and d > best_s:
			best_s = d
			best_v = other
	if best_v == null:
		return {"found": false}
	var gap: float = maxf(0.0, (from_s - best_s) - 0.5 * (self_v.length + best_v.length))
	return {"found": true, "gap": gap, "speed": best_v.speed, "s": best_s, "v": best_v}

func _sample_effective_speed_limit(v: VehicleAgent, cur_tr: LaneTrack) -> float:
	var lim: float = cur_tr.sample_speed_limit(v.s)
	if v.is_changing_lanes:
		var tgt_tr: LaneTrack = route_graph.get_track(v.lc_target_track_id)
		if tgt_tr != null:
			lim = minf(lim, tgt_tr.sample_speed_limit(v.lc_projected_target_s()))
		return lim

	var rem: float = maxf(cur_tr.length - v.s, 0.0)
	if rem < 28.0 and not v.is_next_step_same_segment(route_graph):
		var nxt_tr: LaneTrack = route_graph.get_track(v.next_track_id())
		if nxt_tr != null:
			var nxt_entry_v: float = nxt_tr.sample_speed_limit(0.0)
			var pre_brake_v: float = sqrt(nxt_entry_v * nxt_entry_v + 2.0 * config.comfort_decel * rem)
			if pre_brake_v < lim:
				lim = pre_brake_v
	return lim

# =============================================================================
# Lane Changing (Mandatory Planned Shifts + Zipper Deadlock Breaker + Overtaking)
# =============================================================================

func _count_consecutive_mandatory_lcs(v: VehicleAgent) -> int:
	var cur_tr: LaneTrack = route_graph.get_track(v.current_track_id())
	if cur_tr == null or cur_tr.kind != LaneTrack.TrackKind.SEGMENT_LANE:
		return 0
	var count: int = 0
	var idx: int = v.step_idx + 1
	while idx < v.route_track_ids.size():
		var tr: LaneTrack = route_graph.get_track(v.route_track_ids[idx])
		if tr == null or tr.kind != LaneTrack.TrackKind.SEGMENT_LANE or tr.segment_id != cur_tr.segment_id:
			break
		count += 1
		idx += 1
	return count

func _try_mandatory_lane_change(v: VehicleAgent, cur_tr: LaneTrack) -> void:
	var nxt_tid: int = v.next_track_id()
	var tgt_tr: LaneTrack = route_graph.get_track(nxt_tid)
	if tgt_tr == null:
		return

	var proj_s: float = tgt_tr.project_point_xz(v.world_pos)
	var rem_room: float = tgt_tr.length - proj_s - 0.35
	var room_urgency: float = clampf(1.0 - (rem_room / 22.0), 0.0, 1.0)
	var wait_urgency: float = clampf(v.stuck_timer / 2.0, 0.0, 1.0)
	var urgency: float = maxf(room_urgency, wait_urgency)

	var merge_len: float = maxf(config.lc_min_merge_length, v.speed * config.lc_merge_time)
	var min_merge_allowed: float = lerpf(4.5, 1.5, urgency)
	if merge_len > rem_room:
		merge_len = rem_room
	if merge_len < min_merge_allowed:
		# If already slowed near the mouth (e.g. very short segment), allow a tight low-speed slide
		if v.speed > 2.5 and rem_room >= 0.4:
			return
		merge_len = maxf(rem_room, 0.5)

	var start_s: float = proj_s
	var end_s: float = minf(tgt_tr.length - 0.1, proj_s + merge_len)
	if end_s <= start_s + 0.25:
		start_s = maxf(0.0, end_s - 0.35)

	var gap_scale: float = lerpf(1.0, 0.45, urgency)
	if _is_lane_change_gap_safe(v, tgt_tr.id, start_s, gap_scale):
		v.begin_smooth_lane_change(cur_tr.id, tgt_tr, start_s, end_s, true, config)
		total_lane_changes += 1
		return

	# Zipper deadlock breaker: if stopped and waiting beside another stopped car wanting to cross,
	# let the front-most (or lower-ID) car pull cleanly into the target lane ahead of it.
	if v.stuck_timer >= 1.2 and v.speed < 1.5:
		var zip: Dictionary = _check_zipper_merge_override(v, tgt_tr, start_s, end_s)
		if bool(zip.get("ok", false)):
			var z_start: float = float(zip["start_s"])
			var z_end: float = float(zip["end_s"])
			v.begin_smooth_lane_change(cur_tr.id, tgt_tr, z_start, z_end, true, config)
			v.speed = maxf(v.speed, 2.2)
			total_lane_changes += 1

func _check_zipper_merge_override(
	v: VehicleAgent,
	tgt_tr: LaneTrack,
	start_s: float,
	end_s: float
) -> Dictionary:
	if tgt_tr.id < 0 or tgt_tr.id >= _track_occ.size():
		return {"ok": false}
	var arr: Array = _track_occ[tgt_tr.id]
	var max_side_s: float = start_s

	for item in arr:
		var rec: Dictionary = item
		var other: VehicleAgent = rec["v"]
		if other == v:
			continue
		var os: float = float(rec["s"])
		var diff: float = os - start_s

		# Never cut in front of fast-approaching traffic from behind
		if diff < -0.5 and diff > -10.0 and other.speed > 2.2:
			return {"ok": false}

		# Don't merge into a car parked directly on our landing spot ahead
		if diff > 0.7 and diff < (v.length + 0.8):
			return {"ok": false}

		# Side-by-side car right next to us
		if absf(diff) <= 0.7:
			if other.speed > 1.5 or other.is_changing_lanes:
				return {"ok": false}
			# Deterministic tie-break: further forward goes first, then lower ID, then long-wait fallback
			var i_have_priority: bool = (start_s > os + 0.15) \
				or (absf(start_s - os) <= 0.15 and v.id < other.id) \
				or (v.stuck_timer >= 3.0)
			if not i_have_priority:
				return {"ok": false}
			if os > max_side_s:
				max_side_s = os

	var z_start: float = maxf(start_s, max_side_s + 0.25)
	var z_end: float = minf(tgt_tr.length - 0.1, maxf(end_s, z_start + 1.8))
	if z_end <= z_start + 0.25:
		z_start = maxf(0.0, z_end - 0.35)
	return {"ok": true, "start_s": z_start, "end_s": z_end}

func _try_overtake_lane_change(v: VehicleAgent, cur_tr: LaneTrack, cur_leader_gap: float) -> void:
	var rem_on_seg: float = cur_tr.length - v.s
	if rem_on_seg < config.lc_min_merge_length + 6.0:
		return
	if cur_tr.lane_change_neighbor_ids.is_empty():
		return

	for nb_tid in cur_tr.lane_change_neighbor_ids:
		if nb_tid == v.avoid_track_id:
			continue
		if not route_graph.can_reach_node(nb_tid, v.target_node_id, config.enable_lane_changes):
			continue
		var tgt_tr: LaneTrack = route_graph.get_track(nb_tid)
		if tgt_tr == null:
			continue

		var proj_s: float = tgt_tr.project_point_xz(v.world_pos)
		var merge_len: float = maxf(config.lc_min_merge_length, v.speed * config.lc_merge_time)
		var max_end_s: float = tgt_tr.length - 3.0
		if proj_s + merge_len > max_end_s:
			continue

		var tgt_lead: Dictionary = _find_next_on_track(nb_tid, proj_s, v)
		if bool(tgt_lead.get("found", false)):
			var tgt_gap: float = float(tgt_lead["gap"])
			if tgt_gap < cur_leader_gap + 6.0:
				continue

		if not _is_lane_change_gap_safe(v, nb_tid, proj_s, 1.0):
			continue

		var new_res: Dictionary = RoutePathfinder.find_route(
			route_graph, nb_tid, v.target_node_id, config, config.enable_lane_changes
		)
		if not bool(new_res.get("ok", false)):
			continue
		var tail_tracks: Array[int] = new_res["track_ids"]
		if tail_tracks.is_empty():
			continue

		var new_route: Array[int] = []
		for k in range(v.step_idx + 1):
			new_route.append(v.route_track_ids[k])
		for tid in tail_tracks:
			new_route.append(tid)
		v.route_track_ids = new_route

		v.begin_smooth_lane_change(cur_tr.id, tgt_tr, proj_s, proj_s + merge_len, false, config)
		total_lane_changes += 1
		return

func _is_lane_change_gap_safe(v: VehicleAgent, target_tid: int, proj_s: float, scale: float) -> bool:
	var lead: Dictionary = _find_next_on_track(target_tid, proj_s, v)
	if bool(lead.get("found", false)):
		var lead_v: float = float(lead["speed"])
		var req_fwd: float = (maxf(v.speed, lead_v) * config.lc_front_gap_time + config.lc_front_gap_min) * scale
		if float(lead["gap"]) < req_fwd:
			return false

	var fol: Dictionary = _find_prev_on_track(target_tid, proj_s, v)
	if bool(fol.get("found", false)):
		var fol_v: float = float(fol["speed"])
		var closing: float = maxf(0.0, fol_v - v.speed)
		var req_back: float = (closing * config.lc_rear_gap_time + config.lc_rear_gap_min) * scale
		if float(fol["gap"]) < req_back:
			return false

	return true

func _match_track_after_rebuild(loc: Dictionary) -> int:
	var kind: int = int(loc.get("kind", -1))
	if kind == LaneTrack.TrackKind.JUNCTION_CONNECTOR:
		var ck: String = str(loc.get("conn_key", ""))
		if route_graph.connector_by_key.has(ck):
			return int(route_graph.connector_by_key[ck])
		return -1

	var seg_id: String = str(loc.get("segment_id", ""))
	var lane_idx: int = int(loc.get("lane_index", -1))
	if not route_graph.segment_tracks.has(seg_id):
		return -1
	var seg_tids: Array[int] = route_graph.segment_tracks[seg_id]
	for tid in seg_tids:
		var tr: LaneTrack = route_graph.get_track(tid)
		if tr != null and tr.lane_index == lane_idx:
			return tid
	return -1
