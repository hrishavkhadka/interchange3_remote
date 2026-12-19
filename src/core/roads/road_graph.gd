class_name RoadGraph
extends RefCounted

var nodes: Dictionary = {} # node_id -> JunctionNode
var ports: Dictionary = {} # port_id -> ConnectionPort
var segments: Dictionary = {} # seg_id -> RoadSegment

var dirty_segments: Dictionary = {} # seg_id -> true
var dirty_junctions: Dictionary = {} # node_id -> true

var _next_node_num: int = 1
var _next_port_num: int = 1
var _next_seg_num: int = 1

var _undo_stack: Array[Dictionary] = []
var _redo_stack: Array[Dictionary] = []
var max_history: int = 64

func clear() -> void:
	nodes.clear()
	ports.clear()
	segments.clear()
	dirty_segments.clear()
	dirty_junctions.clear()
	_next_node_num = 1
	_next_port_num = 1
	_next_seg_num = 1

func clear_history() -> void:
	_undo_stack.clear()
	_redo_stack.clear()

func mark_segment_dirty(seg_id: String) -> void:
	dirty_segments[seg_id] = true

func mark_junction_dirty(node_id: String) -> void:
	dirty_junctions[node_id] = true

func clear_dirty() -> void:
	dirty_segments.clear()
	dirty_junctions.clear()

func ensure_node_at(pos: Vector3, merge_radius: float = 0.25) -> String:
	var flat_pos: Vector2 = Geom2D.xz(pos)
	for n_item in nodes.values():
		var n: JunctionNode = n_item
		if Geom2D.xz(n.anchor_pos).distance_to(flat_pos) <= merge_radius:
			return n.id

	var nid: String = "node_%d" % _next_node_num
	_next_node_num += 1
	var node := JunctionNode.new()
	node.id = nid
	node.anchor_pos = Vector3(pos.x, 0.05, pos.z)
	node.kind = JunctionNode.NodeKind.ORPHAN
	nodes[nid] = node
	mark_junction_dirty(nid)
	return nid

func add_segment_between_nodes(
	start_node_id: String,
	end_node_id: String,
	p0: Vector3,
	p1: Vector3,
	p2: Vector3,
	p3: Vector3,
	road_type: RoadType
) -> RoadSegment:
	var start_node: JunctionNode = nodes.get(start_node_id)
	var end_node: JunctionNode = nodes.get(end_node_id)
	if start_node == null or end_node == null:
		push_error("[GRAPH] Missing start or end node when adding segment")
		return null

	var seg_id: String = "seg_%d" % _next_seg_num
	_next_seg_num += 1

	var start_port_id: String = "port_%d" % _next_port_num
	_next_port_num += 1
	var start_port := ConnectionPort.new()
	start_port.id = start_port_id
	start_port.node_id = start_node_id
	start_port.segment_id = seg_id
	start_port.is_start = true
	start_port.world_pos = p0
	var start_off: Vector2 = Geom2D.xz(p0) - Geom2D.xz(start_node.anchor_pos)
	if start_off.length() > 0.05:
		start_port.offset_mode = ConnectionPort.OffsetMode.FREE_LOCAL
		start_port.local_offset_xz = start_off
	else:
		start_port.offset_mode = ConnectionPort.OffsetMode.CENTER
		start_port.local_offset_xz = Vector2.ZERO
	ports[start_port_id] = start_port
	start_node.port_ids.append(start_port_id)

	var end_port_id: String = "port_%d" % _next_port_num
	_next_port_num += 1
	var end_port := ConnectionPort.new()
	end_port.id = end_port_id
	end_port.node_id = end_node_id
	end_port.segment_id = seg_id
	end_port.is_start = false
	end_port.world_pos = p3
	var end_off: Vector2 = Geom2D.xz(p3) - Geom2D.xz(end_node.anchor_pos)
	if end_off.length() > 0.05:
		end_port.offset_mode = ConnectionPort.OffsetMode.FREE_LOCAL
		end_port.local_offset_xz = end_off
	else:
		end_port.offset_mode = ConnectionPort.OffsetMode.CENTER
		end_port.local_offset_xz = Vector2.ZERO
	ports[end_port_id] = end_port
	end_node.port_ids.append(end_port_id)

	var seg := RoadSegment.new()
	seg.id = seg_id
	seg.road_type = road_type
	seg.p0 = p0
	seg.p1 = p1
	seg.p2 = p2
	seg.p3 = p3
	seg.start_port_id = start_port_id
	seg.end_port_id = end_port_id
	seg.rebuild_lut()
	segments[seg_id] = seg

	_refresh_node_kind(start_node_id)
	_refresh_node_kind(end_node_id)
	mark_segment_dirty(seg_id)
	mark_junction_dirty(start_node_id)
	mark_junction_dirty(end_node_id)
	solve_dirty_junctions()
	return seg

func _refresh_node_kind(node_id: String) -> void:
	var node: JunctionNode = nodes.get(node_id)
	if node == null:
		return
	var deg: int = node.port_ids.size()
	if deg == 0:
		node.kind = JunctionNode.NodeKind.ORPHAN
	elif deg == 1:
		node.kind = JunctionNode.NodeKind.ENDPOINT
	elif deg == 2:
		var p_a: ConnectionPort = ports.get(node.port_ids[0])
		var p_b: ConnectionPort = ports.get(node.port_ids[1])
		var s_a: RoadSegment = segments.get(p_a.segment_id) if p_a != null else null
		var s_b: RoadSegment = segments.get(p_b.segment_id) if p_b != null else null
		if s_a != null and s_b != null and s_a.road_type != null and s_b.road_type != null \
				and s_a.road_type.pattern == s_b.road_type.pattern:
			node.kind = JunctionNode.NodeKind.CONTINUATION
		else:
			node.kind = JunctionNode.NodeKind.TRANSITION
	else:
		node.kind = JunctionNode.NodeKind.JUNCTION

# Adapter outputs so SnapResolver keeps working with zero changes.
func get_snap_nodes() -> Array[Dictionary]:
	var out: Array[Dictionary] = []
	for n_item in nodes.values():
		var n: JunctionNode = n_item
		out.append({"id": n.id, "pos": n.anchor_pos})
	return out

func get_snap_segments() -> Array[Dictionary]:
	var out: Array[Dictionary] = []
	for s_item in segments.values():
		var s: RoadSegment = s_item
		out.append(s.to_snap_dict())
	return out

func push_undo_snapshot() -> void:
	_undo_stack.append(to_snapshot())
	if _undo_stack.size() > max_history:
		_undo_stack.remove_at(0)
	_redo_stack.clear()

func undo() -> bool:
	if _undo_stack.is_empty():
		return false
	_redo_stack.append(to_snapshot())
	var prev_snap: Dictionary = _undo_stack.pop_back()
	from_snapshot(prev_snap)
	return true

func redo() -> bool:
	if _redo_stack.is_empty():
		return false
	_undo_stack.append(to_snapshot())
	var next_snap: Dictionary = _redo_stack.pop_back()
	from_snapshot(next_snap)
	return true

func to_snapshot() -> Dictionary:
	var n_arr: Array[Dictionary] = []
	for n_item in nodes.values():
		var n: JunctionNode = n_item
		n_arr.append(n.to_dict())
	var p_arr: Array[Dictionary] = []
	for p_item in ports.values():
		var p: ConnectionPort = p_item
		p_arr.append(p.to_dict())
	var s_arr: Array[Dictionary] = []
	for s_item in segments.values():
		var s: RoadSegment = s_item
		s_arr.append(s.to_dict())
	return {
		"nodes": n_arr,
		"ports": p_arr,
		"segments": s_arr,
		"next_node_num": _next_node_num,
		"next_port_num": _next_port_num,
		"next_seg_num": _next_seg_num
	}


func debug_summary() -> String:
	var total_len: float = 0.0
	for s_item in segments.values():
		var s: RoadSegment = s_item
		total_len += s.get_length()
	return "Nodes=%d Ports=%d Segs=%d TotalLen=%.2fm (Undo=%d Redo=%d)" % [
		nodes.size(),
		ports.size(),
		segments.size(),
		total_len,
		_undo_stack.size(),
		_redo_stack.size()
	]

func get_segment_right_xz(seg_id: String, t: float = 0.5) -> Vector3:
	var seg: RoadSegment = segments.get(seg_id)
	if seg == null:
		return Vector3.RIGHT
	var tan: Vector3 = Bezier4.eval_tangent(seg.p0, seg.p1, seg.p2, seg.p3, t)
	var flat_tan: Vector3 = Vector3(tan.x, 0.0, tan.z)
	if flat_tan.length_squared() < 0.000001:
		flat_tan = Vector3(seg.p3.x - seg.p0.x, 0.0, seg.p3.z - seg.p0.z)
	if flat_tan.length_squared() < 0.000001:
		return Vector3.RIGHT
	var right_v: Vector3 = flat_tan.normalized().cross(Vector3.UP)
	return Vector3(right_v.x, 0.0, right_v.z).normalized()

func remove_segment(seg_id: String) -> bool:
	var seg: RoadSegment = segments.get(seg_id)
	if seg == null:
		return false

	var affected_node_ids: Array[String] = []
	for pid in [seg.start_port_id, seg.end_port_id]:
		if pid.is_empty():
			continue
		var port: ConnectionPort = ports.get(pid)
		if port != null:
			var nid: String = port.node_id
			if not nid.is_empty() and not affected_node_ids.has(nid):
				affected_node_ids.append(nid)
			var node: JunctionNode = nodes.get(nid)
			if node != null:
				node.port_ids.erase(pid)
				mark_junction_dirty(nid)
			ports.erase(pid)

	segments.erase(seg_id)
	dirty_segments.erase(seg_id)

	for nid in affected_node_ids:
		var node: JunctionNode = nodes.get(nid)
		if node == null:
			continue
		if node.port_ids.is_empty():
			nodes.erase(nid)
			dirty_junctions.erase(nid)
		else:
			_refresh_node_kind(nid)

	solve_dirty_junctions()
	return true

func solve_dirty_junctions() -> void:
	var ids_to_solve: Array[String] = []
	for nid_item in dirty_junctions.keys():
		ids_to_solve.append(str(nid_item))
	for nid in ids_to_solve:
		var node: JunctionNode = nodes.get(nid)
		if node != null:
			JunctionSolver.solve_junction(node, self)
	clear_dirty()

func solve_all_junctions() -> void:
	for n_item in nodes.values():
		var node: JunctionNode = n_item
		JunctionSolver.solve_junction(node, self)
	clear_dirty()

func from_snapshot(snap: Dictionary) -> void:
	clear()
	var raw_nodes: Array = snap.get("nodes", [])
	for n_item in raw_nodes:
		var n_dict: Dictionary = n_item
		var n: JunctionNode = JunctionNode.from_dict(n_dict)
		nodes[n.id] = n

	var raw_ports: Array = snap.get("ports", [])
	for p_item in raw_ports:
		var p_dict: Dictionary = p_item
		var p: ConnectionPort = ConnectionPort.from_dict(p_dict)
		ports[p.id] = p

	var raw_segs: Array = snap.get("segments", [])
	for s_item in raw_segs:
		var s_dict: Dictionary = s_item
		var s: RoadSegment = RoadSegment.from_dict(s_dict)
		segments[s.id] = s
		mark_segment_dirty(s.id)

	_next_node_num = int(snap.get("next_node_num", nodes.size() + 1))
	_next_port_num = int(snap.get("next_port_num", ports.size() + 1))
	_next_seg_num = int(snap.get("next_seg_num", segments.size() + 1))

	for n_id_item in nodes.keys():
		var nid: String = str(n_id_item)
		_refresh_node_kind(nid)
		mark_junction_dirty(nid)

	solve_all_junctions()
