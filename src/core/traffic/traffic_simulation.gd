class_name TrafficSimulation
extends RefCounted

# =============================================================================
# Core 1D Arc-Length Traffic Simulation Coordinator (Pure RefCounted).
# Completely decoupled from RoadGraph.to_snapshot() and Godot scene nodes.
# Designed for 100-250+ simultaneous vehicles at 60 FPS using dense per-track occupancy
# and Two-Stage Dynamic Lookahead Junction Reservations.
# =============================================================================

var config: TrafficConfig = TrafficConfig.new()
var route_graph: RouteGraph = RouteGraph.new()
var driver: VehicleDriver = VehicleDriver.new()
var spawner: TrafficSpawner = TrafficSpawner.new()
var reservations: JunctionReservationManager = JunctionReservationManager.new()
var signals: TrafficSignalController = TrafficSignalController.new()

# --- Tuning Constants (safe to tweak directly for traffic feel) ---
var early_lc_seek_dist: float = 65.0           # Distance (m) before merge deadline to begin speed-matching for early merges
var early_lc_seek_speed_ratio: float = 0.65    # Max fraction of speed limit when easing off to find an early merge gap
var max_spawn_lane_change_offset: int = 0      # 0 = spawn only on direct destination-reaching lanes (defers if busy)
var mandatory_min_smooth_len: float = 6.5      # Minimum horizontal merge length (m) (6.5m caps peak angle <= 35.7 deg)
var mandatory_reserve_base: float = 10.0       # Stop-line setback (m) before junction for 1 mandatory shift
var mandatory_reserve_per_extra: float = 8.0   # Extra setback (m) per additional consecutive mandatory shift

var stuck_display_sec: float = 7.0             # Seconds stopped before a stalled car highlights bright red (STUCK)
var deadlock_first_wait_sec: float = 10.0      # First-strike wait (s) before anti-deadlock queue-head recovery fires
var deadlock_repeat_wait_sec: float = 3.5      # Shorter wait (s) for repeat recoveries on the same stalled vehicle
var deadlock_mid_merge_wait_sec: float = 5.5   # Wait (s) before a car frozen mid-merge crawls clear to unlock both lanes
var deadlock_crawl_speed: float = 2.6          # Gentle crawl speed (m/s) used during deadlock recovery
var stop_sign_dwell_sec: float = 0.55          # Required near-halt dwell (s) at STOP-signed conflicting connectors

var vehicles: Array[VehicleAgent] = []
var running: bool = false
var speed_multiplier: float = 1.0

var total_spawned: int = 0
var total_cleared: int = 0
var total_lane_changes: int = 0
var total_rerouted_on_edit: int = 0
var total_alt_exit_switches: int = 0
var total_deadlock_recoveries: int = 0

var _next_vehicle_id: int = 1
var _color_seed: int = 0
var _last_spawn_track_by_node: Dictionary = {}

# Dense occupancy & per-tick/per-rebuild caches (keeps 120+ car ticks well under budget)
var _track_occ: Array = []
var _active_mergers: Array[VehicleAgent] = []
var _committed_exit_len: Dictionary = {} # exit_tid: int -> float
var _od_spawn_cache: Dictionary = {}     # cache_key: String -> Array[Dictionary]

func _init() -> void:
	reservations.signal_controller = signals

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
	signals.rebuild(graph)
	reservations.signal_controller = signals
	reservations.rebuild(graph)
	spawner.refresh_valid_pairs(route_graph, config.enable_lane_changes)
	_last_spawn_track_by_node.clear()
	_od_spawn_cache.clear()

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
		v.deadlock_recoveries = 0
		v.reserved_node_id = ""
		v.reserved_conn_key = ""
		v.is_committed_to_junction = false
		v.held_conflict_ids.clear()
		v.arrival_ticket = 0
		v.junction_wait_time = 0.0
		v.is_signal_held = false
		v.is_stop_dwelling = false
		v.stop_dwell_timer = 0.0
		v.stopped_at_node_id = ""
		v.sync_world_pose(route_graph)

		# Re-lock conflict points immediately for any car already inside a junction connector
		if new_tr.kind == LaneTrack.TrackKind.JUNCTION_CONNECTOR:
			reservations.try_claim_reservation(v, new_tr.conn_key, 0.0, config)
			reservations.release_cleared_conflicts(v, v.s)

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
	reservations.clear_all()
	signals.clear_all()
	_last_spawn_track_by_node.clear()
	total_spawned = 0
	total_cleared = 0
	total_lane_changes = 0
	total_alt_exit_switches = 0
	total_deadlock_recoveries = 0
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

# Attempts to spawn one vehicle from `src_node_id` to `dst_node_id` on the best clear direct lane.
# Uses per-rebuild OD route caching so high-volume spawning does zero repeated A* searches.
func try_spawn_between(src_node_id: String, dst_node_id: String) -> bool:
	if vehicles.size() >= config.max_vehicles:
		return false
	if src_node_id == dst_node_id:
		return false

	var dep_tracks: Array[int] = route_graph.node_departing_tracks.get(src_node_id, [] as Array[int])
	if dep_tracks.is_empty():
		return false

	# Fast bailout if every departing lane entrance is currently occupied
	var any_clear: bool = false
	for tid in dep_tracks:
		if _is_lane_entrance_clear(tid, config.spawn_clear_distance):
			any_clear = true
			break
	if not any_clear:
		return false

	var allowed_candidates: Array = _get_cached_spawn_candidates(src_node_id, dst_node_id, dep_tracks)
	if allowed_candidates.is_empty():
		return false

	var last_tid: int = int(_last_spawn_track_by_node.get(src_node_id, -1))
	var best_cand: Dictionary = {}
	var best_score: float = INF
	for item in allowed_candidates:
		var c: Dictionary = item
		var tid: int = int(c["tid"])
		if not _is_lane_entrance_clear(tid, config.spawn_clear_distance):
			continue
		var occ_count: int = (_track_occ[tid] as Array).size() if (tid >= 0 and tid < _track_occ.size()) else 0
		var rr_tie: float = 0.08 if tid == last_tid else 0.0
		var score: float = float(c["cost_sec"]) + float(occ_count) * 0.20 + rr_tie
		if score < best_score:
			best_score = score
			best_cand = c

	if best_cand.is_empty():
		return false

	var track_ids: Array[int] = (best_cand["track_ids"] as Array[int]).duplicate()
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
	_last_spawn_track_by_node[src_node_id] = int(best_cand["tid"])

	if track_ids[0] >= 0 and track_ids[0] < _track_occ.size():
		var occ_list: Array = _track_occ[track_ids[0]]
		occ_list.append({"v": v, "s": v.s})
		occ_list.sort_custom(_sort_occ_by_s)
	return true

func _get_cached_spawn_candidates(
	src_node_id: String,
	dst_node_id: String,
	dep_tracks: Array[int]
) -> Array:
	var cache_key: String = "%s->%s|%s|%d" % [
		src_node_id, dst_node_id, str(config.enable_lane_changes), max_spawn_lane_change_offset
	]
	if _od_spawn_cache.has(cache_key):
		return _od_spawn_cache[cache_key]

	var raw: Array[Dictionary] = []
	var min_possible_lcs: int = 999
	for tid in dep_tracks:
		if not route_graph.can_reach_node(tid, dst_node_id, config.enable_lane_changes):
			continue
		var res: Dictionary = RoutePathfinder.find_route(
			route_graph, tid, dst_node_id, config, config.enable_lane_changes
		)
		if not bool(res.get("ok", false)):
			continue
		var tids: Array[int] = res["track_ids"]
		var total_lcs: int = int(res.get("lane_changes", _count_route_initial_lcs(tids)))
		if total_lcs < min_possible_lcs:
			min_possible_lcs = total_lcs
		raw.append({
			"tid": tid,
			"track_ids": tids,
			"cost_sec": float(res["cost_sec"]),
			"total_lcs": total_lcs
		})

	var max_allowed_lcs: int = min_possible_lcs + maxi(0, max_spawn_lane_change_offset)
	var filtered: Array = []
	for c in raw:
		if int(c["total_lcs"]) <= max_allowed_lcs:
			filtered.append(c)

	_od_spawn_cache[cache_key] = filtered
	return filtered

func debug_summary() -> String:
	return "Cars=%d/%d Spawned=%d Cleared=%d LC=%d Res=%d AltExit=%d DL=%d OD=%d" % [
		vehicles.size(),
		config.max_vehicles,
		total_spawned,
		total_cleared,
		total_lane_changes,
		reservations.get_active_reservation_count(),
		total_alt_exit_switches,
		total_deadlock_recoveries,
		spawner.valid_od_pairs.size()
	]

# =============================================================================
# Single Fixed-Timestep Update
# =============================================================================

func _step_single(dt: float) -> void:
	_rebuild_occupancy()
	spawner.step(dt, self)
	signals.step(dt)
	_prepare_junction_approaches()

	var despawn_ids: Dictionary = {}

	for v in vehicles:
		if v.lc_cooldown > 0.0:
			v.lc_cooldown = maxf(0.0, v.lc_cooldown - dt)
		if v.avoid_timer > 0.0:
			v.avoid_timer = maxf(0.0, v.avoid_timer - dt)
			if v.avoid_timer <= 0.0:
				v.avoid_track_id = -1

		var cur_tid: int = v.current_track_id()
		var cur_tr: LaneTrack = route_graph.get_track(cur_tid)
		if cur_tr == null:
			reservations.release_vehicle(v)
			despawn_ids[v.id] = true
			continue

		# Early per-conflict release while driving through a junction connector
		if cur_tr.kind == LaneTrack.TrackKind.JUNCTION_CONNECTOR and v.is_committed_to_junction:
			reservations.release_cleared_conflicts(v, v.s)

		# Sense local car ahead
		var leader_info: Dictionary = _find_leader(v)
		var has_leader: bool = bool(leader_info.get("has_leader", false))
		var leader_gap: float = float(leader_info.get("gap", INF))
		var leader_speed: float = float(leader_info.get("speed", 0.0))

		# Evaluate mandatory or optional lane changes (only when not mid-merge & not committed to junction)
		var mandatory_lc: bool = (not v.is_changing_lanes) and v.is_next_step_same_segment(route_graph)
		if not v.is_changing_lanes and not v.is_committed_to_junction and cur_tr.kind == LaneTrack.TrackKind.SEGMENT_LANE:
			if mandatory_lc:
				_try_mandatory_lane_change(v, cur_tr)
				mandatory_lc = (not v.is_changing_lanes) and v.is_next_step_same_segment(route_graph)
			elif config.enable_lane_changes and v.lc_cooldown <= 0.0:
				var track_lim_chk: float = cur_tr.sample_speed_limit(v.s)
				if driver.should_attempt_overtake(v, has_leader, leader_gap, leader_speed, track_lim_chk, config):
					_try_overtake_lane_change(v, cur_tr, leader_gap, leader_speed)

		# Local speed limit (respects road bends + upcoming junction curve entry speed)
		var track_limit: float = _sample_effective_speed_limit(v, cur_tr)

		# Stop-line distance & Two-Stage Junction Reservation / Signal / Sign check
		var stop_dist: float = INF
		var junction_speed_cap: float = INF

		if mandatory_lc:
			var pending_lcs: int = _count_consecutive_mandatory_lcs(v)
			var deadline_s: float = _compute_mandatory_deadline(cur_tr, pending_lcs)
			var brake_lookahead: float = maxf(35.0, (v.speed * v.speed) / (2.0 * config.comfort_decel) + 8.0)
			if v.s >= deadline_s - brake_lookahead:
				stop_dist = maxf(deadline_s - v.s, 0.0)
			var seek_cap: float = _compute_early_lc_speed_cap(v, cur_tr, deadline_s, track_limit)
			if seek_cap < track_limit:
				track_limit = seek_cap
		elif v.is_changing_lanes:
			var future_lcs: int = _count_consecutive_mandatory_lcs_from(v, v.step_idx + 1)
			if future_lcs >= 1:
				var tgt_tr: LaneTrack = route_graph.get_track(v.lc_target_track_id)
				if tgt_tr != null:
					var next_dl: float = _compute_mandatory_deadline(tgt_tr, future_lcs)
					var cur_proj: float = v.lc_projected_target_s()
					var brake_la: float = maxf(35.0, (v.speed * v.speed) / (2.0 * config.comfort_decel) + 8.0)
					if cur_proj >= next_dl - brake_la:
						stop_dist = maxf(next_dl - cur_proj, 0.0)
		elif cur_tr.kind == LaneTrack.TrackKind.SEGMENT_LANE:
			var j_res: Dictionary = _evaluate_junction_reservation(v, cur_tr, dt)
			stop_dist = minf(stop_dist, float(j_res["stop_dist"]))
			junction_speed_cap = minf(junction_speed_cap, float(j_res["speed_cap"]))
			
		# Multi-junction & mid-merge RED/STOP lookahead (sees past upstream exit ramps,
		# split segments, and active lane changes so 130 km/h traffic brakes smoothly)
		var sight_dists: Dictionary = _compute_approach_distances(v.speed)
		var far_stop: float = _find_upcoming_red_or_stop_dist(v, cur_tr, float(sight_dists["stop_sight"]))
		if far_stop < stop_dist:
			stop_dist = far_stop
			
		# Independent per-vehicle driving decision
		var cmd: Dictionary = driver.compute_drive_command(
			v, track_limit, has_leader, leader_gap, leader_speed, stop_dist, junction_speed_cap, config
		)
		v.accel = float(cmd["accel"])
		v.state = cmd["state"] as VehicleAgent.DriveState

		if v.is_changing_lanes and v.lc_force_crawl:
			v.speed = maxf(v.speed, deadlock_crawl_speed)
			v.accel = 0.0
			v.state = VehicleAgent.DriveState.LANE_CHANGING
		elif v.is_changing_lanes and (not has_leader or leader_gap > 2.2) and stop_dist > 2.0:
			if v.speed < 2.2:
				v.accel = maxf(v.accel, 2.5)
			v.state = VehicleAgent.DriveState.LANE_CHANGING
		elif not v.is_changing_lanes and cur_tr.kind == LaneTrack.TrackKind.JUNCTION_CONNECTOR:
			v.state = VehicleAgent.DriveState.IN_JUNCTION

		# Reset repeat-recovery escalation once vehicle flows freely again
		if v.speed >= 4.0:
			v.deadlock_recoveries = 0

		# Stuck timer, accurate STUCK color marking, and targeted queue-head deadlock recovery
		# (Paused strictly during legal RED-light holds and active STOP-sign dwelling)
		if v.speed < config.stuck_speed_threshold:
			if v.is_signal_held or v.is_stop_dwelling:
				v.stuck_timer = 0.0
			else:
				v.stuck_timer += dt
				var is_queue_head: bool = (not has_leader) or (leader_gap > config.min_bumper_gap + 1.5) or v.is_changing_lanes or (stop_dist <= 2.5)
				if v.stuck_timer >= stuck_display_sec and (is_queue_head or v.stuck_timer >= deadlock_first_wait_sec):
					v.state = VehicleAgent.DriveState.STUCK
				_try_deadlock_recovery(v, cur_tr, mandatory_lc, stop_dist, has_leader, leader_gap)
		else:
			v.stuck_timer = 0.0

		# Integrate 1D speed and distance
		v.speed = clampf(v.speed + v.accel * dt, 0.0, config.max_speed)
		var move_dist: float = v.speed * dt
		if _advance_vehicle(v, move_dist):
			reservations.release_vehicle(v)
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

# Progressive anti-deadlock fallback: targets ONLY genuine long-term queue-head deadlocks
# (10s first strike, 3.5s repeat strikes). Never prematurely forces normal yielding traffic.
func _try_deadlock_recovery(
	v: VehicleAgent,
	cur_tr: LaneTrack,
	mandatory_lc: bool,
	stop_dist: float,
	has_leader: bool,
	leader_gap: float
) -> void:
	# Never run deadlock recovery on cars legally held by a RED light or dwelling at a STOP sign
	if v.is_signal_held or v.is_stop_dwelling:
		return

	var wait_thresh: float = deadlock_first_wait_sec if v.deadlock_recoveries == 0 else deadlock_repeat_wait_sec

	# Case 1: Vehicle frozen midway along a smooth lane-change curve -> crawl smoothly clear
	if v.is_changing_lanes:
		var merge_thresh: float = deadlock_mid_merge_wait_sec if v.deadlock_recoveries == 0 else deadlock_repeat_wait_sec
		if v.stuck_timer >= merge_thresh:
			v.lc_force_crawl = true
			v.speed = maxf(v.speed, deadlock_crawl_speed)
			v.accel = 0.0
			v.stuck_timer = 0.0
			v.deadlock_recoveries += 1
			total_deadlock_recoveries += 1
			v.state = VehicleAgent.DriveState.LANE_CHANGING
			print("[DEADLOCK RECOVERY] id=%d mid-merge force-crawl (strike=%d)" % [v.id, v.deadlock_recoveries])
		return

	# Case 2: True prolonged deadlock at mandatory lane-change stop line (or overshot to segment end)
	if mandatory_lc and (stop_dist <= 2.5 or cur_tr.length - v.s <= 3.0):
		if v.stuck_timer < wait_thresh:
			return
		var tgt_tr: LaneTrack = route_graph.get_track(v.next_track_id())
		if tgt_tr == null:
			return
		var start_s: float = tgt_tr.project_point_xz(v.world_pos)
		var max_end_s: float = maxf(0.5, tgt_tr.length - 0.8)
		var min_len: float = mandatory_min_smooth_len if tgt_tr.length >= 16.0 \
			else minf(mandatory_min_smooth_len, maxf(4.5, tgt_tr.length * 0.42))

		var hard_override: bool = v.stuck_timer >= wait_thresh + 3.0

		var fol: Dictionary = _find_prev_on_track(tgt_tr.id, start_s, v)
		if not hard_override and bool(fol.get("found", false)) and float(fol["speed"]) > 2.0 and float(fol["gap"]) < 12.0:
			return
		var lead_t: Dictionary = _find_next_on_track(tgt_tr.id, start_s - 2.0, v)
		if not hard_override and bool(lead_t.get("found", false)):
			var other_v: VehicleAgent = lead_t["v"]
			var os: float = float(lead_t["s"])
			if other_v.speed > 1.2 or other_v.is_changing_lanes:
				return
			if os > start_s + 0.5 and other_v.stuck_timer >= wait_thresh * 0.8:
				return

		if max_end_s - start_s >= min_len:
			var end_s: float = minf(max_end_s, start_s + maxf(min_len, 8.0))
			v.begin_smooth_lane_change(cur_tr.id, tgt_tr, start_s, end_s, true, config)
			v.lc_force_crawl = true
			v.speed = maxf(v.speed, deadlock_crawl_speed)
			v.accel = 0.0
			v.deadlock_recoveries += 1
			total_deadlock_recoveries += 1
			total_lane_changes += 1
			_register_merge_occupancy(v, tgt_tr.id)
			print("[DEADLOCK RECOVERY] id=%d stalled-merge recovery (strike=%d)" % [v.id, v.deadlock_recoveries])
		else:
			# Overshoot fallback: vehicle slid past mandatory deadline toward segment mouth.
			var rem_tgt: float = tgt_tr.length - 0.25 - start_s
			if rem_tgt >= 2.2:
				var short_end: float = minf(tgt_tr.length - 0.25, start_s + minf(rem_tgt, min_len))
				v.begin_smooth_lane_change(cur_tr.id, tgt_tr, start_s, short_end, true, config)
				v.lc_force_crawl = true
				v.speed = maxf(v.speed, deadlock_crawl_speed)
				v.accel = 0.0
				v.deadlock_recoveries += 1
				total_deadlock_recoveries += 1
				total_lane_changes += 1
				_register_merge_occupancy(v, tgt_tr.id)
				print("[DEADLOCK RECOVERY] id=%d short-overshoot merge recovery (strike=%d)" % [v.id, v.deadlock_recoveries])
			else:
				v.step_idx += 1
				v.s = clampf(start_s, 0.0, maxf(tgt_tr.length - 0.35, 0.0))
				v.speed = maxf(v.speed, deadlock_crawl_speed * 0.5)
				v.accel = 0.0
				v.stuck_timer = 0.0
				v.deadlock_recoveries += 1
				total_deadlock_recoveries += 1
				total_lane_changes += 1
				v.sync_world_pose(route_graph)
				print("[DEADLOCK RECOVERY] id=%d mouth-overshoot lane step (strike=%d)" % [v.id, v.deadlock_recoveries])
		return

	# Case 3: Vehicle stalled inside a junction connector -> gentle quarter-length nudge ONLY if no close leader ahead
	if cur_tr.kind == LaneTrack.TrackKind.JUNCTION_CONNECTOR:
		if v.stuck_timer >= wait_thresh and (not has_leader or leader_gap > config.min_bumper_gap + 1.5):
			v.s = minf(cur_tr.length - 0.05, v.s + v.length * 0.25)
			v.speed = maxf(v.speed, deadlock_crawl_speed)
			v.accel = 0.0
			v.stuck_timer = 0.0
			v.deadlock_recoveries += 1
			total_deadlock_recoveries += 1
			print("[DEADLOCK RECOVERY] id=%d in-junction nudge (strike=%d)" % [v.id, v.deadlock_recoveries])
		return

	# Case 4: Queue head completely stalled at an inactive junction mouth
	if stop_dist <= 2.5 and cur_tr.kind == LaneTrack.TrackKind.SEGMENT_LANE:
		var nxt_tr: LaneTrack = route_graph.get_track(v.next_track_id())
		if nxt_tr == null or nxt_tr.kind != LaneTrack.TrackKind.JUNCTION_CONNECTOR:
			return
		var nid: String = reservations.get_node_id_for_connector(nxt_tr.conn_key)
		if reservations.connector_requires_stop_sign(nxt_tr.conn_key) and v.stopped_at_node_id != nid:
			return
		if v.stuck_timer >= wait_thresh:
			if not _has_moving_vehicle_in_junction(nid) and not reservations.has_approaching_priority_conflict(v, nxt_tr.conn_key):
				v.s = minf(cur_tr.length - 0.05, v.s + v.length * 0.25)
				v.speed = maxf(v.speed, deadlock_crawl_speed)
				v.accel = 0.0
				v.stuck_timer = 0.0
				v.junction_wait_time = 0.0
				v.deadlock_recoveries += 1
				total_deadlock_recoveries += 1
				if reservations.try_claim_reservation(v, nxt_tr.conn_key, 0.0, config):
					_record_committed_exit(v)
				print("[DEADLOCK RECOVERY] id=%d stalled-junction nudge (strike=%d)" % [v.id, v.deadlock_recoveries])
		return

	# Case 5: Mid-lane STUCK queue head (no close leader blocking it) -> gentle quarter-length nudge
	if v.stuck_timer >= wait_thresh and stop_dist > 2.5 and (not has_leader or leader_gap > config.min_bumper_gap + 1.5):
		v.s = minf(cur_tr.length - 0.1, v.s + v.length * 0.25)
		v.speed = maxf(v.speed, deadlock_crawl_speed)
		v.accel = 0.0
		v.stuck_timer = 0.0
		v.deadlock_recoveries += 1
		total_deadlock_recoveries += 1
		print("[DEADLOCK RECOVERY] id=%d queue-head nudge (strike=%d)" % [v.id, v.deadlock_recoveries])

func _has_moving_vehicle_in_junction(node_id: String) -> bool:
	if node_id.is_empty():
		return false
	for other in vehicles:
		if other.speed <= 0.8:
			continue
		if other.is_committed_to_junction and other.reserved_node_id == node_id:
			return true
		var otr: LaneTrack = route_graph.get_track(other.current_track_id())
		if otr != null and otr.kind == LaneTrack.TrackKind.JUNCTION_CONNECTOR:
			if reservations.get_node_id_for_connector(otr.conn_key) == node_id:
				return true
	return false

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

		# Guard: never cross into a JUNCTION_CONNECTOR without a valid reservation
		var nxt_tr: LaneTrack = route_graph.get_track(v.next_track_id())
		if cur_tr.kind == LaneTrack.TrackKind.SEGMENT_LANE \
				and nxt_tr != null \
				and nxt_tr.kind == LaneTrack.TrackKind.JUNCTION_CONNECTOR \
				and (not v.is_committed_to_junction or v.reserved_conn_key != nxt_tr.conn_key):
			v.s = maxf(cur_tr.length - 0.15, 0.0)
			v.speed = 0.0
			return false

		# Leaving a junction connector -> release all remaining reservation locks cleanly
		# and clear stopped_at_node_id so a later U-turn return still obeys STOP signs
		if cur_tr.kind == LaneTrack.TrackKind.JUNCTION_CONNECTOR:
			reservations.release_vehicle(v)
			v.stopped_at_node_id = ""

		rem_move -= rem_track
		v.step_idx += 1
		if v.step_idx >= v.route_track_ids.size():
			total_cleared += 1
			return true
		v.s = 0.0

	return false
	
# =============================================================================
# Milestone 5C: Two-Stage Dynamic Junction Reservations & Spillback Protection
# =============================================================================

func _compute_approach_distances(speed: float) -> Dictionary:
	var v_cur: float = maxf(speed, 0.0)
	var safe_decel: float = maxf(config.comfort_decel, 0.5)
	var comfort_brake_dist: float = (v_cur * v_cur) / (2.0 * safe_decel)

	# Decoupled lookaheads:
	# - stop_sight: full comfortable braking horizon for RED lights, STOP signs & Stage 1 soft caution
	# - approach: priority/ETA registration horizon (~2.5s at highway speed, preserving 50 km/h baseline)
	# - commit: compact hard-lock window so fast traffic doesn't lock unsignalized conflicts 100m early
	var d_stop_sight: float = clampf(comfort_brake_dist + 10.0, 14.0, 185.0)
	var d_approach_max: float = maxf(config.approach_lookahead_max, v_cur * 2.5 + 8.0)
	var d_approach: float = clampf(comfort_brake_dist + 8.0, 12.0, d_approach_max)
	var d_commit_max: float = maxf(config.commit_max_dist, 16.0)
	var d_commit: float = clampf(
		(v_cur * v_cur) / (2.0 * (safe_decel * 1.35)) + 2.8,
		maxf(config.commit_min_dist, 5.0),
		d_commit_max
	)
	return {
		"stop_sight": d_stop_sight,
		"approach": d_approach,
		"commit": d_commit
	}

func _can_participate_in_junction_claim(v: VehicleAgent, cur_tr: LaneTrack, _next_conn_key: String) -> bool:
	var ahead: Dictionary = _find_next_on_track(cur_tr.id, v.s, v)
	if not bool(ahead.get("found", false)):
		return true
	var lead_v: VehicleAgent = ahead["v"]
	return lead_v.is_committed_to_junction and lead_v.speed > 0.35

func _prepare_junction_approaches() -> void:
	reservations.begin_tick_approaches()
	_committed_exit_len.clear()
	var approaching_tids: Dictionary = {}

	for v in vehicles:
		v.is_signal_held = false
		v.is_stop_dwelling = false
		if v.is_committed_to_junction:
			_record_committed_exit(v)
			continue
		if v.is_changing_lanes:
			continue
		var cur_tr: LaneTrack = route_graph.get_track(v.current_track_id())
		if cur_tr == null or cur_tr.kind != LaneTrack.TrackKind.SEGMENT_LANE:
			continue

		var dists: Dictionary = _compute_approach_distances(v.speed)
		var d_stop_sight: float = float(dists["stop_sight"])
		var d_approach: float = float(dists["approach"])
		var d_commit: float = float(dists["commit"])

		var junc_info: Dictionary = _find_upcoming_junction_connector(v, cur_tr, d_stop_sight)
		if not bool(junc_info.get("found", false)):
			continue

		var nxt_tr: LaneTrack = junc_info["track"]
		var dist_to_entry: float = float(junc_info["dist"])
		var is_immediate: bool = bool(junc_info["is_immediate"])
		var intermediate_clear: bool = bool(junc_info["intermediate_clear"])

		if is_immediate:
			approaching_tids[cur_tr.id] = true

		var sig_state: int = signals.get_signal_state(nxt_tr.conn_key)
		var can_stop: bool = (v.speed < 1.0) or (dist_to_entry >= (v.speed * v.speed) / (2.0 * config.max_decel) + 0.6)
		# RED-held vehicles do NOT register as competing reservation waiters
		if sig_state == TrafficSignalController.SignalState.RED and can_stop:
			if not v.is_next_step_same_segment(route_graph) and (dist_to_entry <= d_approach or v.speed < 2.5):
				v.is_signal_held = true
				v.junction_wait_time = 0.0
			continue

		# Un-dwelled STOP-sign vehicles do NOT claim arrival tickets before completing their halt
		var nid: String = reservations.get_node_id_for_connector(nxt_tr.conn_key)
		if sig_state != TrafficSignalController.SignalState.RED \
				and reservations.connector_requires_stop_sign(nxt_tr.conn_key) \
				and v.stopped_at_node_id != nid:
			v.junction_wait_time = 0.0
			continue

		if dist_to_entry > d_approach:
			continue

		if is_immediate:
			if not _can_participate_in_junction_claim(v, cur_tr, nxt_tr.conn_key):
				continue
		else:
			if v.is_next_step_same_segment(route_graph) or not intermediate_clear:
				continue
			if not _can_participate_in_junction_claim(v, cur_tr, nxt_tr.conn_key):
				continue

		var est_v: float = maxf(v.speed, 3.0)
		var eta: float = dist_to_entry / est_v
		reservations.register_approach(v, nxt_tr.conn_key, dist_to_entry, eta, d_commit)

	# Propagate `is_signal_held` backwards to followers queued directly behind a RED-held leader
	# (handles shared lanes with split phases cleanly, e.g., Straight GREEN stuck behind Left RED).
	for tid_item in approaching_tids.keys():
		var tid: int = int(tid_item)
		if tid < 0 or tid >= _track_occ.size():
			continue
		var arr: Array = _track_occ[tid]
		var blocked_by_red_ahead: bool = false
		var ahead_rear_s: float = INF
		for k in range(arr.size() - 1, -1, -1):
			var rec: Dictionary = arr[k]
			var other_v: VehicleAgent = rec["v"]
			if other_v.is_changing_lanes:
				continue
			var cur_s: float = float(rec["s"])
			var cur_front_s: float = cur_s + other_v.length * 0.5
			if other_v.is_committed_to_junction:
				blocked_by_red_ahead = false
				ahead_rear_s = cur_s - other_v.length * 0.5
				continue
			if other_v.is_signal_held:
				blocked_by_red_ahead = true
				ahead_rear_s = cur_s - other_v.length * 0.5
				continue
			if blocked_by_red_ahead \
					and (ahead_rear_s - cur_front_s) <= 12.0 \
					and not other_v.is_next_step_same_segment(route_graph):
				other_v.is_signal_held = true
				other_v.junction_wait_time = 0.0
				ahead_rear_s = cur_s - other_v.length * 0.5
			else:
				blocked_by_red_ahead = false
				ahead_rear_s = cur_s - other_v.length * 0.5
				
func _record_committed_exit(v: VehicleAgent) -> void:
	var cur_t: LaneTrack = route_graph.get_track(v.current_track_id())
	if cur_t == null:
		return
	var exit_step: int = (v.step_idx + 1) if cur_t.kind == LaneTrack.TrackKind.JUNCTION_CONNECTOR else (v.step_idx + 2)
	if exit_step < v.route_track_ids.size():
		var exit_tid: int = v.route_track_ids[exit_step]
		_committed_exit_len[exit_tid] = float(_committed_exit_len.get(exit_tid, 0.0)) + v.length + config.min_bumper_gap

func _evaluate_junction_reservation(v: VehicleAgent, cur_tr: LaneTrack, dt: float) -> Dictionary:
	var dists: Dictionary = _compute_approach_distances(v.speed)
	var d_stop_sight: float = float(dists["stop_sight"])
	var d_approach: float = float(dists["approach"])
	var d_commit: float = float(dists["commit"])

	var junc_info: Dictionary = _find_upcoming_junction_connector(v, cur_tr, d_stop_sight)
	if not bool(junc_info.get("found", false)):
		return {"stop_dist": INF, "speed_cap": INF}

	var nxt_tr: LaneTrack = junc_info["track"]
	var conn_step_idx: int = int(junc_info["step_idx"])
	var dist_to_entry: float = float(junc_info["dist"])
	var is_immediate: bool = bool(junc_info["is_immediate"])

	if v.is_committed_to_junction and v.reserved_conn_key == nxt_tr.conn_key:
		return {"stop_dist": INF, "speed_cap": INF}

	# Check traffic signal first (never revoke already-committed reservations;
	# instant-RED dilemma grace lets cars unable to brake at max_decel proceed through conflict locks)
	var sig_state: int = signals.get_signal_state(nxt_tr.conn_key)
	var can_stop: bool = (v.speed < 1.0) or (dist_to_entry >= (v.speed * v.speed) / (2.0 * config.max_decel) + 0.6)
	if sig_state == TrafficSignalController.SignalState.RED and can_stop:
		if not v.is_next_step_same_segment(route_graph) and (dist_to_entry <= d_approach or v.speed < 2.5):
			v.is_signal_held = true
			v.junction_wait_time = 0.0
		return {"stop_dist": maxf(dist_to_entry - 0.5, 0.0), "speed_cap": INF}

	# Multi-track upstream pre-braking (before reaching the immediate approach track)
	if not is_immediate:
		if sig_state != TrafficSignalController.SignalState.RED:
			var up_nid: String = reservations.get_node_id_for_connector(nxt_tr.conn_key)
			if reservations.connector_requires_stop_sign(nxt_tr.conn_key) and v.stopped_at_node_id != up_nid:
				return {"stop_dist": maxf(dist_to_entry - 0.5, 0.0), "speed_cap": INF}

		var up_allow_blocked: bool = reservations.is_enter_blocked_allowed(nxt_tr.conn_key)
		var up_exit_clear: bool = _is_connector_exit_clear(v, conn_step_idx + 1)
		var up_soft: Dictionary = reservations.query_soft_lookahead(v, nxt_tr.conn_key)
		if bool(up_soft.get("blocked", false)) or (not up_exit_clear and not up_allow_blocked):
			var up_caution_v: float = sqrt(2.0 * config.comfort_decel * maxf(dist_to_entry - 1.5, 0.5))
			return {"stop_dist": INF, "speed_cap": maxf(up_caution_v, 3.5)}
		return {"stop_dist": INF, "speed_cap": INF}

	if not _can_participate_in_junction_claim(v, cur_tr, nxt_tr.conn_key):
		return {"stop_dist": INF, "speed_cap": INF}

	# Check STOP sign dwell (applies only to connectors with blocking conflicts; skipped on dilemma grace)
	if sig_state != TrafficSignalController.SignalState.RED:
		var nid: String = reservations.get_node_id_for_connector(nxt_tr.conn_key)
		if reservations.connector_requires_stop_sign(nxt_tr.conn_key) and v.stopped_at_node_id != nid:
			v.junction_wait_time = 0.0
			if dist_to_entry <= 3.0 and v.speed <= 0.25:
				v.is_stop_dwelling = true
				v.stop_dwell_timer += dt
				if v.stop_dwell_timer >= stop_sign_dwell_sec:
					v.stopped_at_node_id = nid
					v.stop_dwell_timer = 0.0
					v.is_stop_dwelling = false
			else:
				v.stop_dwell_timer = 0.0
				v.is_stop_dwelling = false
			return {"stop_dist": maxf(dist_to_entry - 0.5, 0.0), "speed_cap": INF}

	var allow_blocked: bool = reservations.is_enter_blocked_allowed(nxt_tr.conn_key)

	# Stage 1: Soft Lookahead (between d_commit and d_stop_sight)
	if dist_to_entry > d_commit:
		var exit_clear_soft: bool = _is_connector_exit_clear(v, conn_step_idx + 1)
		if not exit_clear_soft and dist_to_entry <= d_approach and _try_switch_to_open_exit_connector(v, nxt_tr.conn_key):
			nxt_tr = route_graph.get_track(v.next_track_id())
			exit_clear_soft = _is_connector_exit_clear(v, conn_step_idx + 1)
		var soft: Dictionary = reservations.query_soft_lookahead(v, nxt_tr.conn_key)
		if bool(soft.get("blocked", false)) or (not exit_clear_soft and not allow_blocked):
			var caution_v: float = sqrt(2.0 * config.comfort_decel * maxf(dist_to_entry - 1.5, 0.5))
			return {"stop_dist": INF, "speed_cap": maxf(caution_v, 3.5)}
		return {"stop_dist": INF, "speed_cap": INF}

	# Stage 2: Hard Commit Zone (dist_to_entry <= d_commit)
	if not _is_connector_exit_clear(v, conn_step_idx + 1):
		if _try_switch_to_open_exit_connector(v, nxt_tr.conn_key):
			nxt_tr = route_graph.get_track(v.next_track_id())
		elif not allow_blocked:
			if dist_to_entry <= 6.0 and v.speed < 2.5:
				v.junction_wait_time += dt
			return {"stop_dist": maxf(dist_to_entry - 0.5, 0.0), "speed_cap": INF}

	if reservations.try_claim_reservation(v, nxt_tr.conn_key, dist_to_entry, config):
		_record_committed_exit(v)
		return {"stop_dist": INF, "speed_cap": INF}

	if dist_to_entry <= 6.5 and v.speed < 2.5:
		v.junction_wait_time += dt
	return {"stop_dist": maxf(dist_to_entry - 0.5, 0.0), "speed_cap": INF}

func _is_connector_exit_clear(v: VehicleAgent, exit_step_idx: int) -> bool:
	if exit_step_idx >= v.route_track_ids.size():
		return true
	var exit_tid: int = v.route_track_ids[exit_step_idx]
	var exit_tr: LaneTrack = route_graph.get_track(exit_tid)
	if exit_tr == null or exit_tr.kind != LaneTrack.TrackKind.SEGMENT_LANE:
		return true

	var incoming_reserved_len: float = _committed_length_targeting_exit(exit_tid, v)

	var first_hit: Dictionary = _find_first_on_track(exit_tid, v, 0.0)
	if not bool(first_hit.get("found", false)):
		return exit_tr.length >= incoming_reserved_len + minf(exit_tr.length * 0.72, v.length + 1.0)

	var first_gap: float = float(first_hit["gap"])
	var first_speed: float = float(first_hit["speed"])
	var free_rear_s: float = first_gap + 0.5 * v.length - incoming_reserved_len

	if first_speed >= 3.0 and free_rear_s >= v.length * 0.65:
		return true

	var req_room: float = minf(exit_tr.length * 0.72, v.length + config.min_bumper_gap)
	if v.junction_wait_time >= 4.5:
		req_room = minf(exit_tr.length * 0.55, v.length + 0.8)
	return free_rear_s >= req_room

func _committed_length_targeting_exit(exit_tid: int, self_v: VehicleAgent) -> float:
	var used: float = float(_committed_exit_len.get(exit_tid, 0.0))
	if self_v.is_committed_to_junction:
		var cur_t: LaneTrack = route_graph.get_track(self_v.current_track_id())
		if cur_t != null:
			var self_exit_step: int = (self_v.step_idx + 1) if cur_t.kind == LaneTrack.TrackKind.JUNCTION_CONNECTOR else (self_v.step_idx + 2)
			if self_exit_step < self_v.route_track_ids.size() and self_v.route_track_ids[self_exit_step] == exit_tid:
				used = maxf(0.0, used - (self_v.length + config.min_bumper_gap))
	return used

func _try_switch_to_open_exit_connector(v: VehicleAgent, cur_conn_key: String) -> bool:
	var siblings: Array[String] = reservations.get_sibling_connectors(cur_conn_key)
	if siblings.is_empty():
		return false

	var cur_is_uturn: bool = RoutePathfinder.is_uturn_conn_key(cur_conn_key)
	var cur_requires_stop: bool = reservations.connector_requires_stop_sign(cur_conn_key)
	var cur_nid: String = reservations.get_node_id_for_connector(cur_conn_key)

	# Count mandatory lane changes the current route already performs on its exit segment.
	var cur_exit_lcs: int = 0
	var cur_exit_idx: int = v.step_idx + 2
	if cur_exit_idx < v.route_track_ids.size():
		var cur_exit_tr: LaneTrack = route_graph.get_track(v.route_track_ids[cur_exit_idx])
		if cur_exit_tr != null and cur_exit_tr.kind == LaneTrack.TrackKind.SEGMENT_LANE:
			for k in range(cur_exit_idx + 1, v.route_track_ids.size()):
				var tk: LaneTrack = route_graph.get_track(v.route_track_ids[k])
				if tk == null or tk.kind != LaneTrack.TrackKind.SEGMENT_LANE or tk.segment_id != cur_exit_tr.segment_id:
					break
				cur_exit_lcs += 1

	for alt_ckey in siblings:
		# Never divert a normal movement onto a U-turn connector for spillback avoidance
		if RoutePathfinder.is_uturn_conn_key(alt_ckey) and not cur_is_uturn:
			continue
		# Never divert onto a sibling connector whose signal is RED
		if signals.get_signal_state(alt_ckey) == TrafficSignalController.SignalState.RED:
			continue
		# Avoid jumping from a conflict-free connector onto one that forces an unexpected STOP
		if not cur_requires_stop \
				and reservations.connector_requires_stop_sign(alt_ckey) \
				and v.stopped_at_node_id != cur_nid:
			continue
		if not route_graph.connector_by_key.has(alt_ckey):
			continue
		var alt_tid: int = int(route_graph.connector_by_key[alt_ckey])
		var alt_tr: LaneTrack = route_graph.get_track(alt_tid)
		if alt_tr == null:
			continue
		if v.speed > alt_tr.sample_speed_limit(0.0) + 3.0:
			continue
		if not route_graph.can_reach_node(alt_tid, v.target_node_id, config.enable_lane_changes):
			continue

		var res: Dictionary = RoutePathfinder.find_route(
			route_graph, alt_tid, v.target_node_id, config, config.enable_lane_changes
		)
		if not bool(res.get("ok", false)):
			continue
		var tail: Array[int] = res["track_ids"]
		if tail.size() < 2:
			continue

		var alt_exit_tid: int = tail[1]
		var alt_exit_tr: LaneTrack = route_graph.get_track(alt_exit_tid)
		if alt_exit_tr == null:
			continue

		# Never jump into an open adjacent exit lane if it forces extra mandatory merges
		# back across on that exit segment (prevents wrong-lane queue-jumper bottlenecks).
		var alt_exit_lcs: int = 0
		if alt_exit_tr.kind == LaneTrack.TrackKind.SEGMENT_LANE:
			for k in range(2, tail.size()):
				var tk: LaneTrack = route_graph.get_track(tail[k])
				if tk == null or tk.kind != LaneTrack.TrackKind.SEGMENT_LANE or tk.segment_id != alt_exit_tr.segment_id:
					break
				alt_exit_lcs += 1
		if alt_exit_lcs > cur_exit_lcs:
			continue

		var first_hit: Dictionary = _find_first_on_track(alt_exit_tid, v, 0.0)
		var incoming_len: float = _committed_length_targeting_exit(alt_exit_tid, v)
		var req_room: float = minf(alt_exit_tr.length * 0.72, v.length + config.min_bumper_gap)
		var is_open: bool = true
		if bool(first_hit.get("found", false)):
			var free_rear_s: float = float(first_hit["gap"]) + 0.5 * v.length - incoming_len
			if free_rear_s < req_room and float(first_hit["speed"]) < 4.5:
				is_open = false
		if not is_open:
			continue

		var new_route: Array[int] = []
		for k in range(v.step_idx + 1):
			new_route.append(v.route_track_ids[k])
		for tid in tail:
			new_route.append(tid)
		v.route_track_ids = new_route
		total_alt_exit_switches += 1
		return true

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

	_active_mergers.clear()

	for v in vehicles:
		if v.is_changing_lanes:
			_active_mergers.append(v)
			var prog: float = v.lc_progress()
			if v.lc_target_track_id >= 0 and v.lc_target_track_id < n_tracks:
				var tgt_arr: Array = _track_occ[v.lc_target_track_id]
				tgt_arr.append({"v": v, "s": v.lc_projected_target_s()})
			# Full-duration dual-lane protection: stay visible in the departed lane until rear bumper clears (85%)
			if prog < 0.85 and not v.lc_force_crawl and v.lc_from_track_id >= 0 and v.lc_from_track_id < n_tracks:
				var from_arr: Array = _track_occ[v.lc_from_track_id]
				var from_s: float = v.lc_from_start_s + (v.lc_target_end_s - v.lc_target_start_s) * prog
				from_arr.append({"v": v, "s": from_s})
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
	if v.is_changing_lanes and v.lc_force_crawl:
		return {"has_leader": false, "gap": INF, "speed": 0.0}

	var scan_tid: int = v.lc_target_track_id if v.is_changing_lanes else v.current_track_id()
	var scan_s: float = maxf(v.lc_projected_target_s(), v.lc_target_start_s) if v.is_changing_lanes else v.s
	var scan_step_idx: int = (v.step_idx + 1) if v.is_changing_lanes else v.step_idx

	var hit_cur: Dictionary = _find_next_on_track(scan_tid, scan_s, v)
	if bool(hit_cur.get("found", false)):
		return {"has_leader": true, "gap": float(hit_cur["gap"]), "speed": float(hit_cur["speed"])}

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

func _find_upcoming_junction_connector(v: VehicleAgent, cur_tr: LaneTrack, max_dist: float) -> Dictionary:
	if v.is_changing_lanes:
		var imm_tr: LaneTrack = route_graph.get_track(v.next_track_id())
		if imm_tr != null and imm_tr.kind == LaneTrack.TrackKind.JUNCTION_CONNECTOR:
			var imm_dist: float = maxf(cur_tr.length - v.s, 0.0)
			if imm_dist <= max_dist:
				return {
					"found": true,
					"track": imm_tr,
					"step_idx": v.step_idx + 1,
					"dist": imm_dist,
					"is_immediate": true,
					"intermediate_clear": true
				}
		return {"found": false}

	var accum_dist: float = maxf(cur_tr.length - v.s, 0.0)
	var prev_tr: LaneTrack = cur_tr
	var steps_checked: int = 0
	var idx: int = v.step_idx + 1
	var intermediate_clear: bool = true

	while accum_dist <= max_dist and idx < v.route_track_ids.size() and steps_checked < 8:
		var nxt_tr: LaneTrack = route_graph.get_track(v.route_track_ids[idx])
		if nxt_tr == null:
			break

		if nxt_tr.kind == LaneTrack.TrackKind.JUNCTION_CONNECTOR:
			return {
				"found": true,
				"track": nxt_tr,
				"step_idx": idx,
				"dist": accum_dist,
				"is_immediate": (idx == v.step_idx + 1),
				"intermediate_clear": intermediate_clear
			}

		# Same-segment lane-change step overlaps current track rather than adding distance ahead.
		if (
			nxt_tr.kind == LaneTrack.TrackKind.SEGMENT_LANE
			and prev_tr.kind == LaneTrack.TrackKind.SEGMENT_LANE
			and nxt_tr.segment_id == prev_tr.segment_id
		):
			prev_tr = nxt_tr
			idx += 1
			continue

		if nxt_tr.id >= 0 and nxt_tr.id < _track_occ.size():
			var occ_arr: Array = _track_occ[nxt_tr.id]
			if not occ_arr.is_empty():
				intermediate_clear = false

		accum_dist += nxt_tr.length
		prev_tr = nxt_tr
		idx += 1
		steps_checked += 1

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

	var check_v: float = maxf(v.speed, lim)
	var safe_decel: float = maxf(config.comfort_decel, 0.5)
	var max_lookahead: float = maxf((check_v * check_v) / (2.0 * safe_decel) + 8.0, 28.0)

	var accum_dist: float = maxf(cur_tr.length - v.s, 0.0)
	var prev_tr: LaneTrack = cur_tr
	var steps_checked: int = 0
	var idx: int = v.step_idx + 1

	while accum_dist < max_lookahead and idx < v.route_track_ids.size() and steps_checked < 12:
		var cur_idx: int = idx
		var nxt_tr: LaneTrack = route_graph.get_track(v.route_track_ids[cur_idx])
		idx += 1
		if nxt_tr == null:
			break

		# Same-segment lane-change step overlaps current track rather than adding distance ahead.
		if (
			nxt_tr.kind == LaneTrack.TrackKind.SEGMENT_LANE
			and prev_tr.kind == LaneTrack.TrackKind.SEGMENT_LANE
			and nxt_tr.segment_id == prev_tr.segment_id
		):
			prev_tr = nxt_tr
			continue

		var nxt_entry_v: float = nxt_tr.sample_speed_limit(0.0)
		var pre_brake_v: float = sqrt(nxt_entry_v * nxt_entry_v + 2.0 * safe_decel * accum_dist)
		if pre_brake_v < lim:
			lim = pre_brake_v

		# Pre-brake for an upcoming mandatory lane-change deadline on a downstream segment
		# so 130 km/h traffic never overshoots into a short post-ramp segment's stop line.
		if nxt_tr.kind == LaneTrack.TrackKind.SEGMENT_LANE and idx < v.route_track_ids.size():
			var after_tr: LaneTrack = route_graph.get_track(v.route_track_ids[idx])
			if after_tr != null and after_tr.kind == LaneTrack.TrackKind.SEGMENT_LANE and after_tr.segment_id == nxt_tr.segment_id:
				var down_lcs: int = _count_consecutive_mandatory_lcs_from(v, cur_idx)
				var down_dl: float = _compute_mandatory_deadline(nxt_tr, down_lcs)
				var dist_to_dl: float = accum_dist + down_dl
				if dist_to_dl < max_lookahead:
					var dl_brake_v: float = sqrt(2.0 * safe_decel * maxf(dist_to_dl - 1.5, 0.0))
					if dl_brake_v < lim:
						lim = dl_brake_v

		accum_dist += nxt_tr.length
		prev_tr = nxt_tr
		steps_checked += 1

	return lim

func _find_upcoming_red_or_stop_dist(v: VehicleAgent, cur_tr: LaneTrack, max_dist: float) -> float:
	var accum_dist: float = 0.0
	var prev_tr: LaneTrack = cur_tr
	var idx: int = v.step_idx + 1

	if v.is_changing_lanes:
		var tgt_tr: LaneTrack = route_graph.get_track(v.lc_target_track_id)
		if tgt_tr == null:
			return INF
		accum_dist = maxf(tgt_tr.length - v.lc_projected_target_s(), 0.0)
		prev_tr = tgt_tr
		if idx < v.route_track_ids.size() and v.route_track_ids[idx] == tgt_tr.id:
			idx += 1
	else:
		accum_dist = maxf(cur_tr.length - v.s, 0.0)

	var steps_checked: int = 0
	var emerg_stop_dist: float = (v.speed * v.speed) / (2.0 * config.max_decel) + 0.6

	while accum_dist <= max_dist and idx < v.route_track_ids.size() and steps_checked < 12:
		var nxt_tr: LaneTrack = route_graph.get_track(v.route_track_ids[idx])
		idx += 1
		if nxt_tr == null:
			break

		if (
			nxt_tr.kind == LaneTrack.TrackKind.SEGMENT_LANE
			and prev_tr.kind == LaneTrack.TrackKind.SEGMENT_LANE
			and nxt_tr.segment_id == prev_tr.segment_id
		):
			prev_tr = nxt_tr
			continue

		if nxt_tr.kind == LaneTrack.TrackKind.JUNCTION_CONNECTOR:
			if not (v.is_committed_to_junction and v.reserved_conn_key == nxt_tr.conn_key):
				var can_stop: bool = (v.speed < 1.0) or (accum_dist >= emerg_stop_dist)
				if can_stop:
					var sig_state: int = signals.get_signal_state(nxt_tr.conn_key)
					if sig_state == TrafficSignalController.SignalState.RED:
						return maxf(accum_dist - 0.5, 0.0)
					var nid: String = reservations.get_node_id_for_connector(nxt_tr.conn_key)
					if reservations.connector_requires_stop_sign(nxt_tr.conn_key) and v.stopped_at_node_id != nid:
						return maxf(accum_dist - 0.5, 0.0)

		accum_dist += nxt_tr.length
		prev_tr = nxt_tr
		steps_checked += 1

	return INF

# =============================================================================
# Lane Changing (Rigorous Swept-Corridor Entry + Early Seek + Eligible Overtake)
# =============================================================================

func _count_route_initial_lcs(track_ids: Array[int]) -> int:
	if track_ids.size() < 2:
		return 0
	var first_tr: LaneTrack = route_graph.get_track(track_ids[0])
	if first_tr == null or first_tr.kind != LaneTrack.TrackKind.SEGMENT_LANE:
		return 0
	var count: int = 0
	for i in range(1, track_ids.size()):
		var tr: LaneTrack = route_graph.get_track(track_ids[i])
		if tr == null or tr.kind != LaneTrack.TrackKind.SEGMENT_LANE or tr.segment_id != first_tr.segment_id:
			break
		count += 1
	return count

func _count_consecutive_mandatory_lcs(v: VehicleAgent) -> int:
	return _count_consecutive_mandatory_lcs_from(v, v.step_idx)

func _count_consecutive_mandatory_lcs_from(v: VehicleAgent, from_step_idx: int) -> int:
	if from_step_idx < 0 or from_step_idx >= v.route_track_ids.size():
		return 0
	var cur_tr: LaneTrack = route_graph.get_track(v.route_track_ids[from_step_idx])
	if cur_tr == null or cur_tr.kind != LaneTrack.TrackKind.SEGMENT_LANE:
		return 0
	var count: int = 0
	var idx: int = from_step_idx + 1
	while idx < v.route_track_ids.size():
		var tr: LaneTrack = route_graph.get_track(v.route_track_ids[idx])
		if tr == null or tr.kind != LaneTrack.TrackKind.SEGMENT_LANE or tr.segment_id != cur_tr.segment_id:
			break
		count += 1
		idx += 1
	return count

func _compute_mandatory_deadline(cur_tr: LaneTrack, pending_lcs: int) -> float:
	var count: int = maxi(1, pending_lcs)
	var max_ratio: float = minf(0.50 + float(count - 1) * 0.16, 0.84)
	var raw_reserve: float = mandatory_reserve_base + float(count - 1) * mandatory_reserve_per_extra
	var reserve: float = minf(cur_tr.length * max_ratio, raw_reserve)
	return maxf(cur_tr.length - reserve, 0.5)

func _compute_early_lc_speed_cap(
	v: VehicleAgent,
	cur_tr: LaneTrack,
	deadline_s: float,
	track_limit: float
) -> float:
	var rem_to_dl: float = deadline_s - v.s
	if rem_to_dl > early_lc_seek_dist or rem_to_dl <= 2.5:
		return INF
	var tgt_tr: LaneTrack = route_graph.get_track(v.next_track_id())
	if tgt_tr == null:
		return INF
	var proj_s: float = tgt_tr.project_point_xz(v.world_pos)
	var lead: Dictionary = _find_next_on_track(tgt_tr.id, proj_s, v)
	if bool(lead.get("found", false)):
		var lead_v: float = float(lead["speed"])
		var req_fwd: float = maxf(v.speed, lead_v) * config.lc_front_gap_time + config.lc_front_gap_min + 2.0
		if float(lead["gap"]) < req_fwd:
			return minf(track_limit * early_lc_seek_speed_ratio, maxf(lead_v - 2.0, 3.0))
	return INF

func _try_mandatory_lane_change(v: VehicleAgent, cur_tr: LaneTrack) -> void:
	var nxt_tid: int = v.next_track_id()
	var tgt_tr: LaneTrack = route_graph.get_track(nxt_tid)
	if tgt_tr == null:
		return

	var start_s: float = tgt_tr.project_point_xz(v.world_pos)
	var pending_lcs: int = maxi(1, _count_consecutive_mandatory_lcs(v))
	var mouth_margin: float = 0.8 if tgt_tr.length >= 16.0 else 0.35
	var max_end_s: float = maxf(0.5, tgt_tr.length - mouth_margin)

	var min_smooth_len: float = mandatory_min_smooth_len if tgt_tr.length >= 16.0 \
		else minf(mandatory_min_smooth_len, maxf(4.5, tgt_tr.length * 0.42))

	if pending_lcs >= 2:
		var next_dl: float = _compute_mandatory_deadline(tgt_tr, pending_lcs - 1)
		if next_dl - start_s >= min_smooth_len + 0.4:
			max_end_s = minf(max_end_s, next_dl - 0.4)

	var rem_room: float = max_end_s - start_s
	if rem_room < min_smooth_len:
		return

	var room_urgency: float = clampf(1.0 - (rem_room / 24.0), 0.0, 1.0)
	var wait_urgency: float = clampf(v.stuck_timer / 2.0, 0.0, 1.0)
	var urgency: float = maxf(room_urgency, wait_urgency)

	var desired_len: float = maxf(config.lc_min_merge_length, v.speed * config.lc_merge_time)
	if pending_lcs >= 2:
		var per_lc_budget: float = maxf(min_smooth_len, rem_room / float(pending_lcs))
		desired_len = minf(desired_len, per_lc_budget)

	var merge_len: float = clampf(desired_len, min_smooth_len, rem_room)
	var end_s: float = minf(max_end_s, start_s + merge_len)

	var lead: Dictionary = _find_next_on_track(tgt_tr.id, start_s, v)
	if bool(lead.get("found", false)):
		var lead_v: VehicleAgent = lead["v"]
		var lead_s: float = float(lead["s"])
		var safe_end_s: float = lead_s - 0.5 * (v.length + lead_v.length) - maxf(config.min_bumper_gap, 1.6)
		if end_s > safe_end_s:
			end_s = safe_end_s

	if _has_conflicting_active_merge(v, tgt_tr.id, start_s, end_s):
		return

	var gap_scale: float = lerpf(1.0, 0.72, urgency)
	if (end_s - start_s) >= min_smooth_len and _is_swept_corridor_safe(v, tgt_tr.id, start_s, end_s, gap_scale, true):
		v.begin_smooth_lane_change(cur_tr.id, tgt_tr, start_s, end_s, true, config)
		_register_merge_occupancy(v, tgt_tr.id)
		total_lane_changes += 1
		return

	if v.stuck_timer >= 0.9 and v.speed < 1.2:
		var zip: Dictionary = _check_zipper_merge_override(v, tgt_tr, start_s, max_end_s, min_smooth_len)
		if bool(zip.get("ok", false)):
			var z_start: float = float(zip["start_s"])
			var z_end: float = float(zip["end_s"])
			if not _has_conflicting_active_merge(v, tgt_tr.id, z_start, z_end):
				v.begin_smooth_lane_change(cur_tr.id, tgt_tr, z_start, z_end, true, config)
				_register_merge_occupancy(v, tgt_tr.id)
				v.speed = maxf(v.speed, 2.4)
				total_lane_changes += 1

func _check_zipper_merge_override(
	v: VehicleAgent,
	tgt_tr: LaneTrack,
	start_s: float,
	max_end_s: float,
	min_smooth_len: float
) -> Dictionary:
	if tgt_tr.id < 0 or tgt_tr.id >= _track_occ.size():
		return {"ok": false}
	var arr: Array = _track_occ[tgt_tr.id]
	var has_partner: bool = false
	var max_partner_s: float = start_s
	var min_clear_ahead_of_partner: float = start_s + min_smooth_len
	var nearest_ahead_limit: float = max_end_s

	for item in arr:
		var rec: Dictionary = item
		var other: VehicleAgent = rec["v"]
		if other == v:
			continue
		var os: float = float(rec["s"])
		var diff: float = os - start_s
		var combined_half: float = 0.5 * (v.length + other.length)

		if diff < -0.5 and diff > -14.0 and other.speed > 2.0:
			return {"ok": false}

		if diff >= -(combined_half + 1.8) and diff <= combined_half * 0.85:
			if other.speed > 1.2 or other.is_changing_lanes:
				return {"ok": false}
			if os > start_s + 0.15:
				return {"ok": false}
			if absf(start_s - os) <= 0.15 and v.id > other.id:
				return {"ok": false}
			has_partner = true
			if os > max_partner_s:
				max_partner_s = os
			var midpoint_req_end: float = 2.0 * (os + combined_half + 0.5) - start_s
			min_clear_ahead_of_partner = maxf(min_clear_ahead_of_partner, maxf(os + combined_half + 1.6, midpoint_req_end))
		elif diff > combined_half * 0.85:
			var limit_s: float = os - combined_half - 1.6
			if limit_s < nearest_ahead_limit:
				nearest_ahead_limit = limit_s

	if not has_partner:
		return {"ok": false}

	var z_start: float = maxf(start_s, max_partner_s + 0.05)
	var req_end: float = maxf(z_start + min_smooth_len, min_clear_ahead_of_partner)
	if req_end > nearest_ahead_limit:
		return {"ok": false}

	var z_end: float = minf(nearest_ahead_limit, maxf(req_end, z_start + maxf(min_smooth_len, 8.0)))
	return {"ok": true, "start_s": z_start, "end_s": z_end}

func _try_overtake_lane_change(
	v: VehicleAgent,
	cur_tr: LaneTrack,
	cur_leader_gap: float,
	cur_leader_speed: float
) -> void:
	var rem_on_seg: float = cur_tr.length - v.s
	if rem_on_seg < config.lc_min_merge_length + 20.0:
		return
	if cur_tr.lane_change_neighbor_ids.is_empty():
		return

	var cur_cost: float = -1.0 # Computed lazily ONLY if a neighbor passes all cheap gap & politeness checks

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
		var end_s: float = proj_s + merge_len
		var max_end_s: float = tgt_tr.length - 14.0
		if end_s > max_end_s:
			continue

		if _has_conflicting_active_merge(v, nb_tid, proj_s, end_s):
			continue

		var tgt_lead: Dictionary = _find_next_on_track(nb_tid, proj_s, v)
		if bool(tgt_lead.get("found", false)):
			var tgt_gap: float = float(tgt_lead["gap"])
			var tgt_lead_v: float = float(tgt_lead["speed"])
			if tgt_gap < cur_leader_gap + 12.0:
				continue
			if tgt_lead_v < cur_leader_speed + 2.5 and tgt_gap < 30.0:
				continue

		if not _is_overtake_polite_and_safe(v, nb_tid, proj_s, end_s):
			continue

		var new_res: Dictionary = RoutePathfinder.find_route(
			route_graph, nb_tid, v.target_node_id, config, config.enable_lane_changes
		)
		if not bool(new_res.get("ok", false)):
			continue
		var tail_tracks: Array[int] = new_res["track_ids"]
		if tail_tracks.is_empty():
			continue

		if _count_route_initial_lcs(tail_tracks) > 0:
			continue

		if cur_cost < 0.0:
			var cur_res: Dictionary = RoutePathfinder.find_route(
				route_graph, cur_tr.id, v.target_node_id, config, config.enable_lane_changes
			)
			cur_cost = float(cur_res.get("cost_sec", INF)) if bool(cur_res.get("ok", false)) else INF
		if float(new_res["cost_sec"]) > cur_cost + 0.5:
			continue

		var new_route: Array[int] = []
		for k in range(v.step_idx + 1):
			new_route.append(v.route_track_ids[k])
		for tid in tail_tracks:
			new_route.append(tid)
		v.route_track_ids = new_route

		v.begin_smooth_lane_change(cur_tr.id, tgt_tr, proj_s, end_s, false, config)
		_register_merge_occupancy(v, nb_tid)
		total_lane_changes += 1
		return

func _is_swept_corridor_safe(
	v: VehicleAgent,
	target_tid: int,
	start_s: float,
	end_s: float,
	scale: float,
	is_mandatory: bool
) -> bool:
	if target_tid < 0 or target_tid >= _track_occ.size():
		return false
	var arr: Array = _track_occ[target_tid]
	var s_clamped: float = maxf(scale, 0.70)
	var t_lc: float = maxf(end_s - start_s, 1.0) / maxf(v.speed, 3.0)

	for item in arr:
		var rec: Dictionary = item
		var other: VehicleAgent = rec["v"]
		if other == v:
			continue
		var os: float = float(rec["s"])
		var half: float = 0.5 * (v.length + other.length)

		if os >= start_s:
			var gap_start: float = (os - start_s) - half
			var req_start: float = maxf(1.6, config.lc_front_gap_min * s_clamped) if is_mandatory \
				else (maxf(v.speed, other.speed) * config.lc_front_gap_time + config.lc_front_gap_min) * s_clamped
			if gap_start < req_start:
				return false

			var pred_os: float = os + other.speed * t_lc * 0.75
			var gap_end: float = (pred_os - end_s) - half
			var req_end: float = (maxf(v.speed - other.speed, 0.0) * config.lc_front_gap_time + maxf(1.6, config.min_bumper_gap)) * s_clamped \
				if is_mandatory else (maxf(v.speed, other.speed) * config.lc_front_gap_time + config.lc_front_gap_min) * s_clamped
			if gap_end < req_end:
				return false
		else:
			var rear_gap: float = (start_s - os) - half
			if is_mandatory and other.speed <= 1.0:
				if rear_gap < 1.6:
					return false
			else:
				var closing: float = maxf(0.0, other.speed - v.speed)
				var req_back: float = (closing * config.lc_rear_gap_time + maxf(config.lc_rear_gap_min * s_clamped, 2.2))
				if rear_gap < req_back:
					return false

	return true

func _is_overtake_polite_and_safe(v: VehicleAgent, target_tid: int, start_s: float, end_s: float) -> bool:
	if not _is_swept_corridor_safe(v, target_tid, start_s, end_s, 1.15, false):
		return false

	var fol: Dictionary = _find_prev_on_track(target_tid, start_s, v)
	if bool(fol.get("found", false)):
		var fol_v: float = float(fol["speed"])
		var fol_gap: float = float(fol["gap"])
		if fol_gap < 12.0:
			return false
		var polite_headway: float = maxf(14.0, fol_v * 2.2)
		if fol_gap < polite_headway:
			return false
		var closing: float = fol_v - v.speed
		if closing > 0.5:
			var induced_decel: float = (closing * closing) / maxf(2.0 * (fol_gap - config.min_bumper_gap), 1.0)
			if induced_decel > 0.8:
				return false

	return true

func _has_conflicting_active_merge(
	self_v: VehicleAgent,
	target_tid: int,
	start_s: float,
	end_s: float
) -> bool:
	var pad: float = self_v.length + config.min_bumper_gap
	for other in _active_mergers:
		if other == self_v:
			continue
		if other.lc_target_track_id != target_tid:
			continue
		if other.lc_target_end_s + pad >= start_s and other.lc_target_start_s - pad <= end_s:
			return true
	return false

func _register_merge_occupancy(v: VehicleAgent, target_tid: int) -> void:
	_active_mergers.append(v)
	if target_tid < 0 or target_tid >= _track_occ.size():
		return
	var arr: Array = _track_occ[target_tid]
	arr.append({"v": v, "s": v.lc_target_start_s})
	arr.sort_custom(_sort_occ_by_s)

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
