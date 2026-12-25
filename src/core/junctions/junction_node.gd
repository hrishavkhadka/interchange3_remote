class_name JunctionNode
extends RefCounted

enum NodeKind {
	ORPHAN,
	ENDPOINT,
	CONTINUATION,
	TRANSITION,
	JUNCTION
}

# Persistent graph fields
var id: String = ""
var anchor_pos: Vector3 = Vector3.ZERO
var port_ids: Array[String] = []
var has_manual_overrides: bool = false
var manual_overrides: Dictionary = {} # conn_key ("from_port|from_lane|to_port|to_lane") -> bool

# Computed solver fields (populated by JunctionSolver)
var kind: NodeKind = NodeKind.ORPHAN
var boundary_poly: PackedVector2Array = PackedVector2Array()
var boundary_polys: Array[PackedVector2Array] = []
var corner_records: Array[Dictionary] = []
var is_degenerate: bool = false
var all_lane_connections: Array[Dictionary] = []
var default_lane_connections: Array[Dictionary] = []
var active_lane_connections: Array[Dictionary] = []
var orphan_entry_count: int = 0
var orphan_exit_count: int = 0

# Computed conflict & reservation lookup fields (populated by ConflictDetector via JunctionSolver)
var lane_conflicts: Array[Dictionary] = []
var connector_conflicts: Dictionary = {} # conn_key -> Array[Dictionary] (sorted by my_s_enter)
var connector_lengths: Dictionary = {}   # conn_key -> float (meters)

func kind_label() -> String:
	match kind:
		NodeKind.ORPHAN:
			return "ORPHAN"
		NodeKind.ENDPOINT:
			return "ENDPOINT"
		NodeKind.CONTINUATION:
			return "CONTINUATION"
		NodeKind.TRANSITION:
			return "TRANSITION"
		NodeKind.JUNCTION:
			return "JUNCTION"
	return "UNKNOWN"

func has_orphan_lanes() -> bool:
	return (orphan_entry_count + orphan_exit_count) > 0

func get_connector_conflicts(conn_key: String, blocking_only: bool = true) -> Array[Dictionary]:
	var out: Array[Dictionary] = []
	var raw_list: Array = connector_conflicts.get(conn_key, [])
	for item in raw_list:
		var rec: Dictionary = item
		if blocking_only and not bool(rec.get("blocks_reservation", false)):
			continue
		out.append(rec)
	return out

# Checks whether `conn_key` conflicts with any currently reserved connector in `reserved_conns`.
# Accepts either a {conn_key: true} set, a {conn_key: ref_count} map, or a {conn_key: Array[vehicle_ids]} map.
# Returns the earliest blocking conflict along `conn_key`, or {} if clear to proceed.
func get_first_blocked_conflict(conn_key: String, reserved_conns: Dictionary) -> Dictionary:
	if reserved_conns.is_empty():
		return {}
	var raw_list: Array = connector_conflicts.get(conn_key, [])
	for item in raw_list:
		var rec: Dictionary = item
		if not bool(rec.get("blocks_reservation", false)):
			continue
		var other_key: String = str(rec.get("other_conn_key", ""))
		if not reserved_conns.has(other_key):
			continue
		var val: Variant = reserved_conns[other_key]
		if (val is bool and val) \
				or (val is int and val > 0) \
				or (val is Array and not val.is_empty()):
			return rec
	return {}

func count_conflicts_by_type() -> Dictionary:
	var c_cross: int = 0
	var c_merge: int = 0
	var c_div: int = 0
	for rec in lane_conflicts:
		match int(rec.get("type", -1)):
			ConflictDetector.ConflictType.CROSSING:
				c_cross += 1
			ConflictDetector.ConflictType.MERGE:
				c_merge += 1
			ConflictDetector.ConflictType.DIVERGE:
				c_div += 1
	return {
		"crossing": c_cross,
		"merge": c_merge,
		"diverge": c_div,
		"total": lane_conflicts.size()
	}

func set_connection_override(conn_key: String, want_active: bool, is_default_active: bool) -> void:
	if want_active == is_default_active:
		manual_overrides.erase(conn_key)
	else:
		manual_overrides[conn_key] = want_active
	has_manual_overrides = not manual_overrides.is_empty()

func toggle_manual_lane_connection(
	from_port_id: String,
	from_lane: int,
	to_port_id: String,
	to_lane: int
) -> bool:
	var ckey: String = LaneConnectorAlgo.make_connection_key(from_port_id, from_lane, to_port_id, to_lane)
	for conn in all_lane_connections:
		if str(conn.get("from_port_id", "")) == from_port_id \
				and int(conn.get("from_lane", -1)) == from_lane \
				and str(conn.get("to_port_id", "")) == to_port_id \
				and int(conn.get("to_lane", -1)) == to_lane:
			var cur_active: bool = bool(conn.get("is_active", false))
			var is_def: bool = bool(conn.get("is_default_active", false))
			var want_active: bool = not cur_active
			set_connection_override(ckey, want_active, is_def)
			return want_active
	return false

func reset_to_default_connections() -> void:
	has_manual_overrides = false
	manual_overrides.clear()

func to_dict() -> Dictionary:
	var pids: Array[String] = []
	for pid in port_ids:
		pids.append(pid)
	var overrides_copy: Dictionary = {}
	for k_item in manual_overrides.keys():
		overrides_copy[str(k_item)] = bool(manual_overrides[k_item])
	return {
		"id": id,
		"anchor_pos": anchor_pos,
		"port_ids": pids,
		"has_manual_overrides": has_manual_overrides,
		"manual_overrides": overrides_copy
	}

static func from_dict(d: Dictionary) -> JunctionNode:
	var n := JunctionNode.new()
	n.id = str(d.get("id", ""))
	n.anchor_pos = d.get("anchor_pos", Vector3.ZERO)
	var raw_pids: Array = d.get("port_ids", [])
	for pid_item in raw_pids:
		n.port_ids.append(str(pid_item))
	var raw_ov: Dictionary = d.get("manual_overrides", {})
	for k_item in raw_ov.keys():
		n.manual_overrides[str(k_item)] = bool(raw_ov[k_item])
	n.has_manual_overrides = not n.manual_overrides.is_empty()
	return n
