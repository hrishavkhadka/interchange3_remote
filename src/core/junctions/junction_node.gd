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
var manual_lane_connections: Array[Dictionary] = []

# Computed solver fields (populated by JunctionSolver)
var kind: NodeKind = NodeKind.ORPHAN
var boundary_poly: PackedVector2Array = PackedVector2Array()
var boundary_polys: Array[PackedVector2Array] = []
var corner_records: Array[Dictionary] = []
var is_degenerate: bool = false
var all_lane_connections: Array[Dictionary] = []
var default_lane_connections: Array[Dictionary] = []
var active_lane_connections: Array[Dictionary] = []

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

func ensure_manual_override_initialized() -> void:
	if has_manual_overrides:
		return
	manual_lane_connections.clear()
	for conn in default_lane_connections:
		manual_lane_connections.append({
			"from_port_id": str(conn.get("from_port_id", "")),
			"from_lane": int(conn.get("from_lane", 0)),
			"to_port_id": str(conn.get("to_port_id", "")),
			"to_lane": int(conn.get("to_lane", 0))
		})
	has_manual_overrides = true

func toggle_manual_lane_connection(
	from_port_id: String,
	from_lane: int,
	to_port_id: String,
	to_lane: int
) -> bool:
	ensure_manual_override_initialized()
	for i in range(manual_lane_connections.size()):
		var mc: Dictionary = manual_lane_connections[i]
		if str(mc.get("from_port_id", "")) == from_port_id \
				and int(mc.get("from_lane", -1)) == from_lane \
				and str(mc.get("to_port_id", "")) == to_port_id \
				and int(mc.get("to_lane", -1)) == to_lane:
			manual_lane_connections.remove_at(i)
			return false
	manual_lane_connections.append({
		"from_port_id": from_port_id,
		"from_lane": from_lane,
		"to_port_id": to_port_id,
		"to_lane": to_lane
	})
	return true

func reset_to_default_connections() -> void:
	has_manual_overrides = false
	manual_lane_connections.clear()

func to_dict() -> Dictionary:
	var pids: Array[String] = []
	for pid in port_ids:
		pids.append(pid)
	var manual_copy: Array[Dictionary] = []
	for mc in manual_lane_connections:
		manual_copy.append(mc.duplicate(true))
	return {
		"id": id,
		"anchor_pos": anchor_pos,
		"port_ids": pids,
		"has_manual_overrides": has_manual_overrides,
		"manual_lane_connections": manual_copy
	}

static func from_dict(d: Dictionary) -> JunctionNode:
	var n := JunctionNode.new()
	n.id = str(d.get("id", ""))
	n.anchor_pos = d.get("anchor_pos", Vector3.ZERO)
	var raw_pids: Array = d.get("port_ids", [])
	for pid_item in raw_pids:
		n.port_ids.append(str(pid_item))
	n.has_manual_overrides = bool(d.get("has_manual_overrides", false))
	var raw_mc: Array = d.get("manual_lane_connections", [])
	for mc_item in raw_mc:
		var mc_dict: Dictionary = mc_item
		n.manual_lane_connections.append(mc_dict.duplicate(true))
	return n
