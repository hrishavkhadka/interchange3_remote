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
var manual_lane_connections: Array[Dictionary] = []

# Computed solver fields (populated by JunctionSolver)
var kind: NodeKind = NodeKind.ORPHAN
var boundary_poly: PackedVector2Array = PackedVector2Array()
var boundary_polys: Array[PackedVector2Array] = []
var corner_records: Array[Dictionary] = []
var is_degenerate: bool = false
var default_lane_connections: Array[Dictionary] = []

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
		"manual_lane_connections": manual_copy
	}

static func from_dict(d: Dictionary) -> JunctionNode:
	var n := JunctionNode.new()
	n.id = str(d.get("id", ""))
	n.anchor_pos = d.get("anchor_pos", Vector3.ZERO)
	var raw_pids: Array = d.get("port_ids", [])
	for pid_item in raw_pids:
		n.port_ids.append(str(pid_item))
	var raw_mc: Array = d.get("manual_lane_connections", [])
	for mc_item in raw_mc:
		var mc_dict: Dictionary = mc_item
		n.manual_lane_connections.append(mc_dict.duplicate(true))
	return n
