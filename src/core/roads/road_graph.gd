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

var is_preview_graph: bool = false

var defer_junction_solve: bool = false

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
	_mark_neighbor_junctions_dirty(start_node_id)
	_mark_neighbor_junctions_dirty(end_node_id)
	solve_dirty_junctions()
	return seg

func _mark_neighbor_junctions_dirty(node_id: String) -> void:
	var node: JunctionNode = nodes.get(node_id)
	if node == null:
		return
	for pid in node.port_ids:
		var port: ConnectionPort = ports.get(pid)
		if port == null:
			continue
		var seg: RoadSegment = segments.get(port.segment_id)
		if seg == null:
			continue
		var far_pid: String = seg.end_port_id if port.is_start else seg.start_port_id
		var far_port: ConnectionPort = ports.get(far_pid)
		if far_port != null and not far_port.node_id.is_empty():
			mark_junction_dirty(far_port.node_id)

# Splits an existing segment at parameter t in (0, 1) via exact De Casteljau subdivision.
# If t falls inside an existing cutback or within min_end_margin_m of either end,
# returns the existing endpoint node without splitting.
func split_segment_at_t(seg_id: String, t: float, min_end_margin_m: float = 3.5) -> Dictionary:
	var seg: RoadSegment = segments.get(seg_id)
	if seg == null:
		return {"ok": false, "node_id": "", "did_split": false}

	var old_start_port: ConnectionPort = ports.get(seg.start_port_id)
	var old_end_port: ConnectionPort = ports.get(seg.end_port_id)
	if old_start_port == null or old_end_port == null:
		return {"ok": false, "node_id": "", "did_split": false}

	var start_node_id: String = old_start_port.node_id
	var end_node_id: String = old_end_port.node_id
	var ct: float = clampf(t, 0.0, 1.0)

	if seg.is_swallowed_by_junction:
		var owner_nid: String = seg.swallowed_by_node_id
		if owner_nid.is_empty() or not nodes.has(owner_nid):
			owner_nid = start_node_id if ct < 0.5 else end_node_id
		return {"ok": true, "node_id": owner_nid, "did_split": false, "split_t": ct}

	var total_len: float = seg.get_length()
	var margin_t: float = clampf(min_end_margin_m / maxf(total_len, 0.1), 0.04, 0.45)
	var start_guard: float = maxf(margin_t, seg.t_cut_start + 0.02)
	var end_guard: float = minf(1.0 - margin_t, seg.t_cut_end - 0.02)

	if start_guard >= end_guard:
		var near_nid: String = start_node_id if ct < 0.5 else end_node_id
		return {"ok": true, "node_id": near_nid, "did_split": false, "split_t": ct}
	if ct <= start_guard:
		return {"ok": true, "node_id": start_node_id, "did_split": false, "split_t": ct}
	if ct >= end_guard:
		return {"ok": true, "node_id": end_node_id, "did_split": false, "split_t": ct}

	var sp: Dictionary = Bezier4.split_at(seg.p0, seg.p1, seg.p2, seg.p3, ct)
	var split_pt_raw: Vector3 = sp.get("point", seg.p0)
	var split_pt: Vector3 = Vector3(split_pt_raw.x, 0.05, split_pt_raw.z)
	var left_d: Dictionary = sp.get("left", {})
	var right_d: Dictionary = sp.get("right", {})

	var mid_nid: String = "node_%d" % _next_node_num
	_next_node_num += 1
	var mid_node := JunctionNode.new()
	mid_node.id = mid_nid
	mid_node.anchor_pos = split_pt
	mid_node.kind = JunctionNode.NodeKind.CONTINUATION
	nodes[mid_nid] = mid_node

	var left_seg_id: String = "seg_%d" % _next_seg_num
	_next_seg_num += 1
	var right_seg_id: String = "seg_%d" % _next_seg_num
	_next_seg_num += 1

	var mid_left_pid: String = "port_%d" % _next_port_num
	_next_port_num += 1
	var mid_left_port := ConnectionPort.new()
	mid_left_port.id = mid_left_pid
	mid_left_port.node_id = mid_nid
	mid_left_port.segment_id = left_seg_id
	mid_left_port.is_start = false
	mid_left_port.world_pos = split_pt
	mid_left_port.offset_mode = ConnectionPort.OffsetMode.CENTER
	mid_left_port.local_offset_xz = Vector2.ZERO
	ports[mid_left_pid] = mid_left_port
	mid_node.port_ids.append(mid_left_pid)

	var mid_right_pid: String = "port_%d" % _next_port_num
	_next_port_num += 1
	var mid_right_port := ConnectionPort.new()
	mid_right_port.id = mid_right_pid
	mid_right_port.node_id = mid_nid
	mid_right_port.segment_id = right_seg_id
	mid_right_port.is_start = true
	mid_right_port.world_pos = split_pt
	mid_right_port.offset_mode = ConnectionPort.OffsetMode.CENTER
	mid_right_port.local_offset_xz = Vector2.ZERO
	ports[mid_right_pid] = mid_right_port
	mid_node.port_ids.append(mid_right_pid)

	old_start_port.segment_id = left_seg_id
	old_end_port.segment_id = right_seg_id

	var rt_left: RoadType = null
	var rt_right: RoadType = null
	if seg.road_type != null:
		rt_left = RoadType.from_pattern(seg.road_type.pattern, seg.road_type.lane_width)
		rt_right = RoadType.from_pattern(seg.road_type.pattern, seg.road_type.lane_width)

	var left_seg := RoadSegment.new()
	left_seg.id = left_seg_id
	left_seg.road_type = rt_left
	left_seg.p0 = left_d.get("p0", seg.p0)
	left_seg.p1 = left_d.get("p1", seg.p0)
	left_seg.p2 = left_d.get("p2", split_pt)
	left_seg.p3 = split_pt
	left_seg.start_port_id = old_start_port.id
	left_seg.end_port_id = mid_left_pid
	left_seg.allow_lane_changes = seg.allow_lane_changes
	left_seg.speed_limit_kmh = seg.speed_limit_kmh
	left_seg.rebuild_lut()

	var right_seg := RoadSegment.new()
	right_seg.id = right_seg_id
	right_seg.road_type = rt_right
	right_seg.p0 = split_pt
	right_seg.p1 = right_d.get("p1", split_pt)
	right_seg.p2 = right_d.get("p2", seg.p3)
	right_seg.p3 = right_d.get("p3", seg.p3)
	right_seg.start_port_id = mid_right_pid
	right_seg.end_port_id = old_end_port.id
	right_seg.allow_lane_changes = seg.allow_lane_changes
	right_seg.speed_limit_kmh = seg.speed_limit_kmh
	right_seg.rebuild_lut()

	segments.erase(seg_id)
	dirty_segments.erase(seg_id)
	segments[left_seg_id] = left_seg
	segments[right_seg_id] = right_seg

	_refresh_node_kind(start_node_id)
	_refresh_node_kind(mid_nid)
	_refresh_node_kind(end_node_id)
	mark_segment_dirty(left_seg_id)
	mark_segment_dirty(right_seg_id)
	mark_junction_dirty(start_node_id)
	mark_junction_dirty(mid_nid)
	mark_junction_dirty(end_node_id)
	solve_dirty_junctions()

	return {
		"ok": true,
		"node_id": mid_nid,
		"did_split": true,
		"left_seg_id": left_seg_id,
		"right_seg_id": right_seg_id,
		"split_t": ct,
		"start_node_id": start_node_id,
		"end_node_id": end_node_id
	}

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
		if n.is_swallowed_by_junction:
			continue
		out.append({"id": n.id, "pos": n.anchor_pos})
	return out

func get_snap_segments() -> Array[Dictionary]:
	var out: Array[Dictionary] = []
	for s_item in segments.values():
		var s: RoadSegment = s_item
		if s.is_swallowed_by_junction or s.t_cut_end <= s.t_cut_start + 0.001:
			continue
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
	if defer_junction_solve:
		return
	var seed_ids: Array[String] = []
	for nid_item in dirty_junctions.keys():
		seed_ids.append(str(nid_item))
	if not seed_ids.is_empty():
		var region_ids: Array[String] = JunctionSolver.expand_region(seed_ids, self)
		JunctionSolver.solve_region(region_ids, self)
	clear_dirty()

func solve_all_junctions() -> void:
	var all_ids: Array[String] = []
	for nid_item in nodes.keys():
		all_ids.append(str(nid_item))
	if not all_ids.is_empty():
		JunctionSolver.solve_region(all_ids, self)
	clear_dirty()

func from_snapshot(snap: Dictionary, as_preview: bool = false) -> void:
	clear()
	is_preview_graph = as_preview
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

func clone_for_preview() -> RoadGraph:
	var g := RoadGraph.new()
	g.is_preview_graph = true
	g.defer_junction_solve = false
	g._next_node_num = _next_node_num
	g._next_port_num = _next_port_num
	g._next_seg_num = _next_seg_num

	for n_item in nodes.values():
		var src_n: JunctionNode = n_item
		if src_n == null:
			continue
		var n := JunctionNode.new()
		n.id = src_n.id
		n.anchor_pos = src_n.anchor_pos
		n.port_ids.assign(src_n.port_ids)
		n.has_manual_overrides = src_n.has_manual_overrides
		n.allow_enter_blocked = src_n.allow_enter_blocked
		n.allow_u_turns = src_n.allow_u_turns
		n.lights_enabled = src_n.lights_enabled
		n.signal_is_smart = src_n.signal_is_smart
		n.signal_cycle_offset = src_n.signal_cycle_offset
		n.has_custom_signal_plan = src_n.has_custom_signal_plan
		n.control_topology_sig = src_n.control_topology_sig
		n.kind = src_n.kind
		n.boundary_poly = src_n.boundary_poly.duplicate()
		n.boundary_polys.assign(src_n.boundary_polys)
		n.is_degenerate = src_n.is_degenerate
		n.orphan_entry_count = src_n.orphan_entry_count
		n.orphan_exit_count = src_n.orphan_exit_count
		n.is_swallowed_by_junction = src_n.is_swallowed_by_junction
		n.compound_cluster_id = src_n.compound_cluster_id
		n.compound_host_id = src_n.compound_host_id
		n.compound_member_ids.assign(src_n.compound_member_ids)
		n.compound_internal_segment_ids.assign(src_n.compound_internal_segment_ids)
		n.effective_port_ids.assign(src_n.effective_port_ids)
		g.nodes[n.id] = n

	for p_item in ports.values():
		var src_p: ConnectionPort = p_item
		if src_p == null:
			continue
		var p := ConnectionPort.new()
		p.id = src_p.id
		p.node_id = src_p.node_id
		p.segment_id = src_p.segment_id
		p.is_start = src_p.is_start
		p.offset_mode = src_p.offset_mode
		p.lateral_offset = src_p.lateral_offset
		p.align_target_port_id = src_p.align_target_port_id
		p.align_src_ref = src_p.align_src_ref
		p.align_src_lane_idx = src_p.align_src_lane_idx
		p.align_dst_ref = src_p.align_dst_ref
		p.align_dst_lane_idx = src_p.align_dst_lane_idx
		p.local_offset_xz = src_p.local_offset_xz
		p.world_pos = src_p.world_pos
		p.out_dir = src_p.out_dir
		p.right_dir = src_p.right_dir
		p.cutback_dist = src_p.cutback_dist
		p.natural_cutback_dist = src_p.natural_cutback_dist
		p.t_cut = src_p.t_cut
		p.lane_anchors.assign(src_p.lane_anchors)
		p.is_compound_internal = src_p.is_compound_internal
		p.effective_segment_id = src_p.effective_segment_id
		p.effective_route_port_id = src_p.effective_route_port_id
		p.effective_is_start = src_p.effective_is_start
		p.effective_lane_map = src_p.effective_lane_map.duplicate()
		p.swallowed_segment_ids.assign(src_p.swallowed_segment_ids)
		p.swallowed_node_ids.assign(src_p.swallowed_node_ids)
		g.ports[p.id] = p

	for s_item in segments.values():
		var src_s: RoadSegment = s_item
		if src_s == null:
			continue
		var s := RoadSegment.new()
		s.id = src_s.id
		s.road_type = src_s.road_type
		s.p0 = src_s.p0
		s.p1 = src_s.p1
		s.p2 = src_s.p2
		s.p3 = src_s.p3
		s.start_port_id = src_s.start_port_id
		s.end_port_id = src_s.end_port_id
		s.lut = src_s.lut
		s.t_cut_start = src_s.t_cut_start
		s.t_cut_end = src_s.t_cut_end
		s.tangent_lock_start = src_s.tangent_lock_start
		s.tangent_lock_end = src_s.tangent_lock_end
		s.allow_lane_changes = src_s.allow_lane_changes
		s.speed_limit_kmh = src_s.speed_limit_kmh
		s.is_swallowed_by_junction = src_s.is_swallowed_by_junction
		s.swallowed_by_node_id = src_s.swallowed_by_node_id
		g.segments[s.id] = s

	return g
