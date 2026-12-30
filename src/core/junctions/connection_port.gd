class_name ConnectionPort
extends RefCounted

enum OffsetMode {
	CENTER,
	LATERAL_FROM_ANCHOR,
	ALIGN_TO_PORT,
	FREE_LOCAL
}

enum AlignRef {
	LEFT_EDGE,
	CENTER,
	RIGHT_EDGE,
	LANE_INDEX
}

# Persistent graph fields
var id: String = ""
var node_id: String = ""
var segment_id: String = ""
var is_start: bool = true
var offset_mode: OffsetMode = OffsetMode.CENTER
var lateral_offset: float = 0.0
var align_target_port_id: String = ""
var align_src_ref: AlignRef = AlignRef.LEFT_EDGE
var align_src_lane_idx: int = -1
var align_dst_ref: AlignRef = AlignRef.LEFT_EDGE
var align_dst_lane_idx: int = -1
var local_offset_xz: Vector2 = Vector2.ZERO

# Computed solver fields (unserialized; populated by JunctionSolver)
var world_pos: Vector3 = Vector3.ZERO
var out_dir: Vector2 = Vector2.RIGHT
var right_dir: Vector2 = Vector2.DOWN
var cutback_dist: float = 0.0
var natural_cutback_dist: float = 0.0
var t_cut: float = 0.0
var lane_anchors: Array[Dictionary] = []

# Derived spill-over & compound-junction fields (unserialized; populated by JunctionSolver)
var is_compound_internal: bool = false
var effective_segment_id: String = ""
var effective_route_port_id: String = ""
var effective_is_start: bool = true
var effective_lane_map: Dictionary = {} # orig_lane_index (int) -> effective_seg_lane_index (int)
var swallowed_segment_ids: Array[String] = []
var swallowed_node_ids: Array[String] = []

func get_effective_segment_id() -> String:
	return effective_segment_id if not effective_segment_id.is_empty() else segment_id

func to_dict() -> Dictionary:
	return {
		"id": id,
		"node_id": node_id,
		"segment_id": segment_id,
		"is_start": is_start,
		"offset_mode": int(offset_mode),
		"lateral_offset": lateral_offset,
		"align_target_port_id": align_target_port_id,
		"align_src_ref": int(align_src_ref),
		"align_src_lane_idx": align_src_lane_idx,
		"align_dst_ref": int(align_dst_ref),
		"align_dst_lane_idx": align_dst_lane_idx,
		"local_offset_xz": local_offset_xz,
		"world_pos": world_pos
	}

static func from_dict(d: Dictionary) -> ConnectionPort:
	var p := ConnectionPort.new()
	p.id = str(d.get("id", ""))
	p.node_id = str(d.get("node_id", ""))
	p.segment_id = str(d.get("segment_id", ""))
	p.is_start = bool(d.get("is_start", true))
	p.offset_mode = int(d.get("offset_mode", int(OffsetMode.CENTER))) as OffsetMode
	p.lateral_offset = float(d.get("lateral_offset", 0.0))
	p.align_target_port_id = str(d.get("align_target_port_id", ""))
	p.align_src_ref = int(d.get("align_src_ref", int(AlignRef.LEFT_EDGE))) as AlignRef
	p.align_src_lane_idx = int(d.get("align_src_lane_idx", -1))
	p.align_dst_ref = int(d.get("align_dst_ref", int(AlignRef.LEFT_EDGE))) as AlignRef
	p.align_dst_lane_idx = int(d.get("align_dst_lane_idx", -1))
	p.local_offset_xz = d.get("local_offset_xz", Vector2.ZERO)
	p.world_pos = d.get("world_pos", Vector3.ZERO)
	return p
