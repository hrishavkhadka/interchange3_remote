class_name JunctionReservationManager
extends RefCounted

# =============================================================================
# Two-Stage Dynamic Lookahead Junction Reservation Manager (Milestone 5C).
# Reads precomputed ConflictDetector tables from JunctionNode.connector_conflicts
# and tracks per-conflict-point locks with early rear-bumper release, priority
# arbitration, same-connector platooning, and anti-starvation fairness.
# =============================================================================

const FAIRNESS_WAIT_SEC: float = 8.0
const PRIORITY_ETA_WINDOW: float = 2.2
const REAR_CLEAR_MARGIN: float = 0.35
const MAX_PLATOON_SIZE: int = 7 # Caps concurrent followers only when cross-traffic is waiting

# Graph-derived caches (rebuilt on RoadGraph edits)
var _nodes: Dictionary = {}             # node_id -> JunctionNode
var _conn_to_node: Dictionary = {}      # conn_key -> node_id
var _conn_conflicts: Dictionary = {}    # conn_key -> Array[Dictionary] (blocking only)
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
	_conn_siblings.clear()
	_conflict_points.clear()
	clear_all()

	if graph == null:
		return

	for n_item in graph.nodes.values():
		var node: JunctionNode = n_item
		if node == null or node.active_lane_connections.is_empty():
			continue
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
			_conn_to_node[ckey] = node.id
			_conn_conflicts[ckey] = node.get_connector_conflicts(ckey, true)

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

func get_sibling_connectors(conn_key: String) -> Array[String]:
	return _conn_siblings.get(conn_key, [] as Array[String])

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

	var other_role_map: Dictionary = _build_other_role_map(conflicts)
	var starved_conflict_waiting: bool = _has_starved_conflicting_waiter(v, waiters, other_role_map)
	if starved_conflict_waiting:
		return {"blocked": true, "yield_priority": true}

	# Let a follower stay tucked smoothly behind an active same-connector leader
	# instead of tapping the brakes for far cross-traffic that cannot enter yet.
	if _can_join_active_stream(conn_key, holders_map, conflicts, starved_conflict_waiting):
		return {"blocked": false, "yield_priority": false}

	# Check if a PRIORITY vehicle is approaching a conflicting connector within the lookahead window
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
	var other_role_map: Dictionary = _build_other_role_map(conflicts)

	# 1. Check whether any blocking conflict is currently locked by a DIFFERENT connector
	#    (or by same connector while a conflicting stream has hit the anti-starvation wait limit).
	var starved_conflict_waiting: bool = _has_starved_conflicting_waiter(v, waiters, other_role_map)
	for crec in conflicts:
		var cid: int = int(crec.get("conflict_id", -1))
		if _is_conflict_held_by_other(holders_map, cid, conn_key):
			return false
		if starved_conflict_waiting and _is_conflict_held_by_any(holders_map, cid):
			return false

	# 2. If a leader on this exact connector is already occupying a conflict point (and no
	#    conflicting approach has starved), follow naturally without losing to cross-traffic
	#    tickets or ETA checks that are blocked by the leader anyway.
	var can_join_stream: bool = _can_join_active_stream(
		conn_key, holders_map, conflicts, starved_conflict_waiting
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

			# Anti-starvation fairness beats normal priority when one stream has waited long enough
			if other_wait >= FAIRNESS_WAIT_SEC and v.junction_wait_time < FAIRNESS_WAIT_SEC:
				return false
			if v.junction_wait_time >= FAIRNESS_WAIT_SEC and other_wait < FAIRNESS_WAIT_SEC:
				continue

			# Straight / higher-priority traffic wins over turning traffic arriving nearby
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

func _build_other_role_map(conflicts: Array[Dictionary]) -> Dictionary:
	var out: Dictionary = {}
	for crec in conflicts:
		var ok: String = str(crec.get("other_conn_key", ""))
		var role: int = int(crec.get("priority_role", ConflictDetector.PriorityRole.EQUAL))
		if not out.has(ok) or role < int(out[ok]):
			out[ok] = role
	return out

func _can_join_active_stream(
	conn_key: String,
	holders_map: Dictionary,
	conflicts: Array[Dictionary],
	starved_conflict_waiting: bool
) -> bool:
	if starved_conflict_waiting:
		return false
	var active_count: int = (_committed_by_conn[conn_key] as Array).size() if _committed_by_conn.has(conn_key) else 0
	if active_count <= 0 or active_count >= MAX_PLATOON_SIZE:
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
	if v.junction_wait_time >= FAIRNESS_WAIT_SEC:
		return false
	for w_item in waiters:
		var w: Dictionary = w_item
		var other_v: VehicleAgent = w["v"]
		if other_v == v or other_v.is_committed_to_junction:
			continue
		if other_role_map.has(str(w["conn_key"])) and float(w["wait"]) >= FAIRNESS_WAIT_SEC:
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
