class_name JunctionReservationManager
extends RefCounted

# =============================================================================
# Two-Stage Dynamic Lookahead Junction Reservation Manager (Phase 5C + Phase 6).
# Reads precomputed ConflictDetector tables from JunctionNode.connector_conflicts
# and tracks per-conflict-point locks with early rear-bumper release, priority
# & Stop/Yield sign arbitration, signal-aware platooning, and optional fairness.
# =============================================================================

const PRIORITY_ETA_WINDOW: float = 2.2
const REAR_CLEAR_MARGIN: float = 0.35
const MAX_PLATOON_SIZE: int = 7 # Caps concurrent followers on unsignalized connectors

# Optional anti-starvation fairness timer (0.0 = disabled by default per Phase 6 design)
var fairness_wait_sec: float = 0.0
# Optional runtime signal controller (wired by TrafficSimulation)
var signal_controller: TrafficSignalController = null

# Graph-derived caches (rebuilt on RoadGraph edits)
var _nodes: Dictionary = {}             # node_id -> JunctionNode
var _conn_to_node: Dictionary = {}      # conn_key -> node_id
var _conn_conflicts: Dictionary = {}    # conn_key -> Array[Dictionary] (blocking only)
var _conn_has_conflicts: Dictionary = {} # conn_key -> bool
var _conn_port_sign: Dictionary = {}    # conn_key -> JunctionNode.SignType (int)
var _conn_siblings: Dictionary = {}     # conn_key -> Array[String] (same from_port + from_lane)
var _conflict_points: Dictionary = {}   # node_id -> Dictionary(conflict_id -> Vector2)

# Runtime reservation state
# _conflict_holders[node_id][conflict_id] = Array[Dictionary] of {"vid": int, "conn_key": String}
var _conflict_holders: Dictionary = {}
# _waiting_by_node[node_id] = Array[Dictionary] of approaching/waiting records (rebuilt each tick)
var _waiting_by_node: Dictionary = {}
# Active committed vehicles per conn_key (used for debug overlay & stats)
var _committed_by_conn: Dictionary = {} # conn_key -> Array[int] (vehicle ids)

var _next_arrival_ticket: int = 1
var total_reservations_granted: int = 0

func rebuild(graph: RoadGraph) -> void:
	_nodes.clear()
	_conn_to_node.clear()
	_conn_conflicts.clear()
	_conn_has_conflicts.clear()
	_conn_port_sign.clear()
	_conn_siblings.clear()
	_conflict_points.clear()
	clear_all()

	if graph == null:
		return

	for n_item in graph.nodes.values():
		var node: JunctionNode = n_item
		if node == null or node.active_lane_connections.is_empty():
			continue
		node.prune_control_config()
		_nodes[node.id] = node
		_conflict_holders[node.id] = {}
		var pts_map: Dictionary = {}
		for crec in node.lane_conflicts:
			pts_map[int(crec.get("id", -1))] = crec.get("point", Vector2.ZERO)
		_conflict_points[node.id] = pts_map

		# Group active connectors by (from_port_id, from_lane) for alternate exit-lane switching
		var by_origin: Dictionary = {} # "port|lane" -> Array[String]
		for conn in node.active_lane_connections:
			var f_pid: String = str(conn.get("from_port_id", ""))
			var f_lane: int = int(conn.get("from_lane", 0))
			var t_pid: String = str(conn.get("to_port_id", ""))
			var t_lane: int = int(conn.get("to_lane", 0))
			var ckey: String = LaneConnectorAlgo.make_connection_key(f_pid, f_lane, t_pid, t_lane)
			var blocking_list: Array[Dictionary] = node.get_connector_conflicts(ckey, true)
			_conn_to_node[ckey] = node.id
			_conn_conflicts[ckey] = blocking_list
			_conn_has_conflicts[ckey] = not blocking_list.is_empty()
			_conn_port_sign[ckey] = node.get_port_sign(f_pid)

			var okey: String = "%s|%d" % [f_pid, f_lane]
			if not by_origin.has(okey):
				by_origin[okey] = [] as Array[String]
			(by_origin[okey] as Array[String]).append(ckey)

		for okey_item in by_origin.keys():
			var group: Array[String] = by_origin[okey_item]
			for ckey in group:
				var sibs: Array[String] = []
				for other_ckey in group:
					if other_ckey != ckey:
						sibs.append(other_ckey)
				_conn_siblings[ckey] = sibs

func clear_all() -> void:
	_conflict_holders.clear()
	for nid in _nodes.keys():
		_conflict_holders[nid] = {}
	_waiting_by_node.clear()
	_committed_by_conn.clear()
	_next_arrival_ticket = 1
	total_reservations_granted = 0

func get_node_id_for_connector(conn_key: String) -> String:
	return str(_conn_to_node.get(conn_key, ""))

func is_enter_blocked_allowed(conn_key: String) -> bool:
	var nid: String = str(_conn_to_node.get(conn_key, ""))
	if nid.is_empty():
		return false
	var node: JunctionNode = _nodes.get(nid)
	if node == null:
		return false
	return node.allow_enter_blocked

func get_sibling_connectors(conn_key: String) -> Array[String]:
	return _conn_siblings.get(conn_key, [] as Array[String])

# Effective sign for `conn_key`: returns NONE if the connector has zero blocking conflicts.
func get_effective_sign(conn_key: String) -> int:
	if not bool(_conn_has_conflicts.get(conn_key, false)):
		return JunctionNode.SignType.NONE
	return int(_conn_port_sign.get(conn_key, JunctionNode.SignType.NONE))

func connector_requires_stop_sign(conn_key: String) -> bool:
	return get_effective_sign(conn_key) == JunctionNode.SignType.STOP

func begin_tick_approaches() -> void:
	_waiting_by_node.clear()

func register_approach(
	v: VehicleAgent,
	conn_key: String,
	dist_to_entry: float,
	eta: float,
	d_commit: float
) -> void:
	var nid: String = get_node_id_for_connector(conn_key)
	if nid.is_empty():
		return
	if v.arrival_ticket <= 0:
		v.arrival_ticket = _next_arrival_ticket
		_next_arrival_ticket += 1
	if not _waiting_by_node.has(nid):
		_waiting_by_node[nid] = []
	(_waiting_by_node[nid] as Array).append({
		"v": v,
		"conn_key": conn_key,
		"dist": dist_to_entry,
		"eta": eta,
		"d_commit": d_commit,
		"ticket": v.arrival_ticket,
		"wait": v.junction_wait_time
	})

# Used by Deadlock Recovery Case 4 so yielding/stopped cars never jump into approaching priority traffic.
func has_approaching_priority_conflict(v: VehicleAgent, conn_key: String) -> bool:
	var nid: String = get_node_id_for_connector(conn_key)
	if nid.is_empty():
		return false
	var conflicts: Array[Dictionary] = _conn_conflicts.get(conn_key, [] as Array[Dictionary])
	if conflicts.is_empty():
		return false
	var waiters: Array = _waiting_by_node.get(nid, [])
	if waiters.is_empty():
		return false
	var other_role_map: Dictionary = _build_other_role_map(conn_key, conflicts)
	for w_item in waiters:
		var w: Dictionary = w_item
		var other_v: VehicleAgent = w["v"]
		if other_v == v:
			continue
		if other_v.speed < 0.5 and other_v.stuck_timer >= 5.0:
			continue
		var ok: String = str(w["conn_key"])
		if not other_role_map.has(ok):
			continue
		if int(other_role_map[ok]) == ConflictDetector.PriorityRole.YIELD:
			if float(w["eta"]) <= PRIORITY_ETA_WINDOW + 1.0 or float(w["dist"]) <= float(w["d_commit"]) + 2.0:
				return true
	return false

# Stage 1 Soft Lookahead: returns whether a conflicting path is currently held or approaching with priority.
func query_soft_lookahead(v: VehicleAgent, conn_key: String) -> Dictionary:
	var nid: String = get_node_id_for_connector(conn_key)
	if nid.is_empty():
		return {"blocked": false, "yield_priority": false}

	var conflicts: Array[Dictionary] = _conn_conflicts.get(conn_key, [] as Array[Dictionary])
	if conflicts.is_empty():
		return {"blocked": false, "yield_priority": false}

	var holders_map: Dictionary = _conflict_holders.get(nid, {})
	for crec in conflicts:
		var cid: int = int(crec.get("conflict_id", -1))
		if _is_conflict_held_by_other(holders_map, cid, conn_key):
			return {"blocked": true, "yield_priority": true}

	var waiters: Array = _waiting_by_node.get(nid, [])
	if waiters.is_empty():
		return {"blocked": false, "yield_priority": false}

	var other_role_map: Dictionary = _build_other_role_map(conn_key, conflicts)
	var starved_conflict_waiting: bool = _has_starved_conflicting_waiter(v, waiters, other_role_map)
	if starved_conflict_waiting:
		return {"blocked": true, "yield_priority": true}

	var is_green: bool = _is_conn_signal_green(conn_key)
	var eff_sign: int = get_effective_sign(conn_key)
	# Let a follower stay tucked smoothly behind an active same-connector leader
	# (unless gated by a STOP sign or a YIELD sign facing oncoming priority traffic).
	if _can_join_active_stream(v, conn_key, holders_map, conflicts, starved_conflict_waiting, is_green, eff_sign, waiters, other_role_map):
		return {"blocked": false, "yield_priority": false}

	# Check if a higher-priority vehicle is approaching a conflicting connector within the lookahead window
	for w_item in waiters:
		var w: Dictionary = w_item
		var other_v: VehicleAgent = w["v"]
		if other_v == v:
			continue
		var other_key: String = str(w["conn_key"])
		if not other_role_map.has(other_key):
			continue
		var my_role: int = int(other_role_map[other_key])
		if my_role == ConflictDetector.PriorityRole.YIELD and float(w["eta"]) <= PRIORITY_ETA_WINDOW + 0.8:
			return {"blocked": true, "yield_priority": true}

	return {"blocked": false, "yield_priority": false}

# Stage 2 Hard Commit: attempts to lock all blocking conflicts along `conn_key`.
func try_claim_reservation(
	v: VehicleAgent,
	conn_key: String,
	dist_to_entry: float,
	config: TrafficConfig
) -> bool:
	if v.is_committed_to_junction and v.reserved_conn_key == conn_key:
		return true

	var nid: String = get_node_id_for_connector(conn_key)
	if nid.is_empty():
		v.reserved_node_id = ""
		v.reserved_conn_key = conn_key
		v.is_committed_to_junction = true
		v.held_conflict_ids.clear()
		v.junction_wait_time = 0.0
		return true

	var conflicts: Array[Dictionary] = _conn_conflicts.get(conn_key, [] as Array[Dictionary])
	var holders_map: Dictionary = _conflict_holders.get(nid, {})
	var waiters: Array = _waiting_by_node.get(nid, [])
	var other_role_map: Dictionary = _build_other_role_map(conn_key, conflicts)

	# 1. Check whether any blocking conflict is currently locked by a DIFFERENT connector
	#    (or by same connector while optional fairness timer has triggered).
	var starved_conflict_waiting: bool = _has_starved_conflicting_waiter(v, waiters, other_role_map)
	for crec in conflicts:
		var cid: int = int(crec.get("conflict_id", -1))
		if _is_conflict_held_by_other(holders_map, cid, conn_key):
			return false
		if starved_conflict_waiting and _is_conflict_held_by_any(holders_map, cid):
			return false

	# 2. Same-connector active-stream platooning (bypasses MAX_PLATOON_SIZE on GREEN signals,
	#    disabled on STOP signs, and checks oncoming priority on YIELD signs).
	var is_green: bool = _is_conn_signal_green(conn_key)
	var eff_sign: int = get_effective_sign(conn_key)
	var can_join_stream: bool = _can_join_active_stream(
		v, conn_key, holders_map, conflicts, starved_conflict_waiting, is_green, eff_sign, waiters, other_role_map
	)

	# 3. Arbitrate fresh entries against competing uncommitted vehicles on conflicting connectors
	var can_stop: bool = (v.speed < 1.0) or (dist_to_entry >= (v.speed * v.speed) / (2.0 * config.max_decel) + 0.6)
	if can_stop and not can_join_stream and not waiters.is_empty():
		for w_item in waiters:
			var w: Dictionary = w_item
			var other_v: VehicleAgent = w["v"]
			if other_v == v or other_v.is_committed_to_junction:
				continue
			var other_key: String = str(w["conn_key"])
			if not other_role_map.has(other_key):
				continue

			var my_role: int = int(other_role_map[other_key])
			var other_wait: float = float(w["wait"])
			var other_eta: float = float(w["eta"])
			var other_dist: float = float(w["dist"])
			var other_d_commit: float = float(w["d_commit"])
			var other_ticket: int = int(w["ticket"])

			# Optional anti-starvation fairness (disabled when fairness_wait_sec <= 0.0)
			if fairness_wait_sec > 0.0:
				if other_wait >= fairness_wait_sec and v.junction_wait_time < fairness_wait_sec:
					return false
				if v.junction_wait_time >= fairness_wait_sec and other_wait < fairness_wait_sec:
					continue

			# Higher sign rank / straight-over-turn priority beats yielding approaches
			if my_role == ConflictDetector.PriorityRole.YIELD:
				if other_eta <= PRIORITY_ETA_WINDOW or other_dist <= other_d_commit:
					return false
			elif my_role == ConflictDetector.PriorityRole.EQUAL:
				if other_dist <= other_d_commit + 0.5:
					if other_ticket < v.arrival_ticket or (other_ticket == v.arrival_ticket and other_v.id < v.id):
						return false

	# 4. Grant reservation and lock every blocking conflict_id along this connector
	v.reserved_node_id = nid
	v.reserved_conn_key = conn_key
	v.is_committed_to_junction = true
	v.held_conflict_ids.clear()
	v.junction_wait_time = 0.0

	for crec in conflicts:
		var cid: int = int(crec.get("conflict_id", -1))
		if cid < 0:
			continue
		if not holders_map.has(cid):
			holders_map[cid] = []
		(holders_map[cid] as Array).append({"vid": v.id, "conn_key": conn_key})
		v.held_conflict_ids.append(cid)

	if not _committed_by_conn.has(conn_key):
		_committed_by_conn[conn_key] = []
	var c_list: Array = _committed_by_conn[conn_key]
	if not c_list.has(v.id):
		c_list.append(v.id)

	total_reservations_granted += 1
	return true

# Releases individual conflict points as soon as the vehicle's rear bumper clears `my_s_exit`.
func release_cleared_conflicts(v: VehicleAgent, cur_s: float) -> void:
	if not v.is_committed_to_junction or v.held_conflict_ids.is_empty():
		return
	var nid: String = v.reserved_node_id
	if nid.is_empty() or not _conflict_holders.has(nid):
		return

	var rear_s: float = cur_s - v.length * 0.5
	var conflicts: Array[Dictionary] = _conn_conflicts.get(v.reserved_conn_key, [] as Array[Dictionary])
	if conflicts.is_empty():
		return

	var exit_by_cid: Dictionary = {}
	for crec in conflicts:
		exit_by_cid[int(crec.get("conflict_id", -1))] = float(crec.get("my_s_exit", INF))

	var holders_map: Dictionary = _conflict_holders[nid]
	var remaining: Array[int] = []
	for cid in v.held_conflict_ids:
		var s_exit: float = float(exit_by_cid.get(cid, INF))
		if rear_s > s_exit + REAR_CLEAR_MARGIN:
			_remove_holder(holders_map, cid, v.id)
		else:
			remaining.append(cid)
	v.held_conflict_ids = remaining

func release_vehicle(v: VehicleAgent) -> void:
	if not v.is_committed_to_junction and v.reserved_node_id.is_empty() and v.reserved_conn_key.is_empty():
		return

	var nid: String = v.reserved_node_id
	if not nid.is_empty() and _conflict_holders.has(nid):
		var holders_map: Dictionary = _conflict_holders[nid]
		for cid in v.held_conflict_ids:
			_remove_holder(holders_map, cid, v.id)

	if not v.reserved_conn_key.is_empty() and _committed_by_conn.has(v.reserved_conn_key):
		var c_list: Array = _committed_by_conn[v.reserved_conn_key]
		c_list.erase(v.id)
		if c_list.is_empty():
			_committed_by_conn.erase(v.reserved_conn_key)

	v.reserved_node_id = ""
	v.reserved_conn_key = ""
	v.is_committed_to_junction = false
	v.held_conflict_ids.clear()
	v.arrival_ticket = 0
	v.junction_wait_time = 0.0
	v.stopped_at_node_id = ""
	v.stop_dwell_timer = 0.0
	v.is_stop_dwelling = false
	v.is_signal_held = false

func get_active_reservation_count() -> int:
	var total: int = 0
	for c_list_item in _committed_by_conn.values():
		var c_list: Array = c_list_item
		total += c_list.size()
	return total

func get_reserved_conn_keys() -> Dictionary:
	return _committed_by_conn

func get_reserved_conflict_points() -> Array[Vector2]:
	var pts: Array[Vector2] = []
	for nid_item in _conflict_holders.keys():
		var nid: String = str(nid_item)
		var holders_map: Dictionary = _conflict_holders[nid]
		var pts_map: Dictionary = _conflict_points.get(nid, {})
		for cid_item in holders_map.keys():
			var h_list: Array = holders_map[cid_item]
			if not h_list.is_empty() and pts_map.has(cid_item):
				pts.append(pts_map[cid_item])
	return pts

# Verification helper for headless tests: returns true if any conflict_id is locked by 2+ distinct connectors.
func has_conflicting_double_lock() -> bool:
	for holders_map_item in _conflict_holders.values():
		var holders_map: Dictionary = holders_map_item
		for h_list_item in holders_map.values():
			var h_list: Array = h_list_item
			if h_list.size() < 2:
				continue
			var first_key: String = str((h_list[0] as Dictionary)["conn_key"])
			for k in range(1, h_list.size()):
				if str((h_list[k] as Dictionary)["conn_key"]) != first_key:
					return true
	return false

# =============================================================================
# Internal Helpers
# =============================================================================

func _is_conn_signal_green(conn_key: String) -> bool:
	if signal_controller == null:
		return false
	return signal_controller.get_signal_state(conn_key) == TrafficSignalController.SignalState.GREEN

# Sign rank hierarchy: NONE (2) > YIELD (1) > STOP (0).
func _get_effective_sign_rank(conn_key: String) -> int:
	var st: int = get_effective_sign(conn_key)
	match st:
		JunctionNode.SignType.STOP:
			return 0
		JunctionNode.SignType.YIELD:
			return 1
		_:
			return 2

func _compute_effective_priority_role(my_conn_key: String, other_conn_key: String, base_role: int) -> int:
	var my_rank: int = _get_effective_sign_rank(my_conn_key)
	var other_rank: int = _get_effective_sign_rank(other_conn_key)
	if my_rank > other_rank:
		return ConflictDetector.PriorityRole.PRIORITY
	if my_rank < other_rank:
		return ConflictDetector.PriorityRole.YIELD
	# Equal STOP signs arbitrate strictly by arrival FIFO
	if my_rank == 0:
		return ConflictDetector.PriorityRole.EQUAL
	return base_role

func _build_other_role_map(my_conn_key: String, conflicts: Array[Dictionary]) -> Dictionary:
	var out: Dictionary = {}
	for crec in conflicts:
		var ok: String = str(crec.get("other_conn_key", ""))
		var base_role: int = int(crec.get("priority_role", ConflictDetector.PriorityRole.EQUAL))
		var role: int = _compute_effective_priority_role(my_conn_key, ok, base_role)
		if not out.has(ok) or role < int(out[ok]):
			out[ok] = role
	return out

func _can_join_active_stream(
	v: VehicleAgent,
	conn_key: String,
	holders_map: Dictionary,
	conflicts: Array[Dictionary],
	starved_conflict_waiting: bool,
	is_green: bool,
	eff_sign: int,
	waiters: Array,
	other_role_map: Dictionary
) -> bool:
	# Every car must halt individually at a STOP sign
	if eff_sign == JunctionNode.SignType.STOP:
		return false
	if starved_conflict_waiting:
		return false
	var active_count: int = (_committed_by_conn[conn_key] as Array).size() if _committed_by_conn.has(conn_key) else 0
	if active_count <= 0:
		return false
	if not is_green and active_count >= MAX_PLATOON_SIZE:
		return false
	# On a YIELD sign, do not blindly trail a leader into oncoming priority traffic
	if eff_sign == JunctionNode.SignType.YIELD:
		for w_item in waiters:
			var w: Dictionary = w_item
			var other_v: VehicleAgent = w["v"]
			if other_v == v or other_v.is_committed_to_junction:
				continue
			var ok: String = str(w["conn_key"])
			if not other_role_map.has(ok):
				continue
			if int(other_role_map[ok]) == ConflictDetector.PriorityRole.YIELD:
				if float(w["eta"]) <= PRIORITY_ETA_WINDOW or float(w["dist"]) <= float(w["d_commit"]):
					return false
	for crec in conflicts:
		var cid: int = int(crec.get("conflict_id", -1))
		if _is_conflict_held_by_same(holders_map, cid, conn_key):
			return true
	return false

func _is_conflict_held_by_same(holders_map: Dictionary, cid: int, my_conn_key: String) -> bool:
	if not holders_map.has(cid):
		return false
	var h_list: Array = holders_map[cid]
	for h_item in h_list:
		var h: Dictionary = h_item
		if str(h["conn_key"]) == my_conn_key:
			return true
	return false

func _is_conflict_held_by_other(holders_map: Dictionary, cid: int, my_conn_key: String) -> bool:
	if not holders_map.has(cid):
		return false
	var h_list: Array = holders_map[cid]
	for h_item in h_list:
		var h: Dictionary = h_item
		if str(h["conn_key"]) != my_conn_key:
			return true
	return false

func _is_conflict_held_by_any(holders_map: Dictionary, cid: int) -> bool:
	if not holders_map.has(cid):
		return false
	return not (holders_map[cid] as Array).is_empty()

func _has_starved_conflicting_waiter(
	v: VehicleAgent,
	waiters: Array,
	other_role_map: Dictionary
) -> bool:
	if fairness_wait_sec <= 0.0 or v.junction_wait_time >= fairness_wait_sec:
		return false
	for w_item in waiters:
		var w: Dictionary = w_item
		var other_v: VehicleAgent = w["v"]
		if other_v == v or other_v.is_committed_to_junction:
			continue
		if other_role_map.has(str(w["conn_key"])) and float(w["wait"]) >= fairness_wait_sec:
			return true
	return false

func _remove_holder(holders_map: Dictionary, cid: int, vid: int) -> void:
	if not holders_map.has(cid):
		return
	var h_list: Array = holders_map[cid]
	for i in range(h_list.size() - 1, -1, -1):
		if int((h_list[i] as Dictionary)["vid"]) == vid:
			h_list.remove_at(i)
	if h_list.is_empty():
		holders_map.erase(cid)
