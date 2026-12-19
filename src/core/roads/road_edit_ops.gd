class_name RoadEditOps
extends RefCounted

enum EdgeSide {
	LEFT,
	RIGHT
}

# Adds/removes `delta_lanes` on `side` while locking the opposite curb in place.
# Returns {"ok": bool, "reason": String, "actual_delta": int}.
static func drag_edge_lanes(
	graph: RoadGraph,
	seg_id: String,
	side: EdgeSide,
	delta_lanes: int
) -> Dictionary:
	if delta_lanes == 0:
		return {"ok": false, "reason": "zero_delta", "actual_delta": 0}

	var seg: RoadSegment = graph.segments.get(seg_id)
	if seg == null or seg.road_type == null:
		return {"ok": false, "reason": "missing_segment", "actual_delta": 0}

	var rt: RoadType = seg.road_type
	var current_lanes: Array[LaneDef] = rt.lanes
	var cur_count: int = current_lanes.size()
	var target_count: int = maxi(1, cur_count + delta_lanes)
	var actual_delta: int = target_count - cur_count
	if actual_delta == 0:
		return {"ok": false, "reason": "min_lanes_reached", "actual_delta": 0}

	var new_lanes: Array[LaneDef] = []
	for l in current_lanes:
		var copy := LaneDef.new()
		copy.direction = l.direction
		copy.width = l.width
		new_lanes.append(copy)

	var added_width: float = 0.0
	if actual_delta > 0:
		var template_lane: LaneDef = current_lanes[0] if side == EdgeSide.LEFT else current_lanes[cur_count - 1]
		for _i in range(actual_delta):
			var nl := LaneDef.new()
			nl.direction = template_lane.direction
			nl.width = template_lane.width
			if side == EdgeSide.LEFT:
				new_lanes.insert(0, nl)
			else:
				new_lanes.append(nl)
			added_width += nl.width
	else:
		var remove_count: int = mini(-actual_delta, new_lanes.size() - 1)
		actual_delta = -remove_count
		for _i in range(remove_count):
			var removed: LaneDef = new_lanes.pop_front() if side == EdgeSide.LEFT else new_lanes.pop_back()
			added_width -= removed.width

	var new_rt: RoadType = RoadType.from_lanes(rt.id, new_lanes)
	seg.road_type = new_rt

	# Opposite-edge lock: shift centerline by +0.5 * added_width for RIGHT drag, -0.5 for LEFT drag.
	var sign_side: float = 1.0 if side == EdgeSide.RIGHT else -1.0
	var shift_mag: float = 0.5 * added_width * sign_side
	var right_start: Vector3 = graph.get_segment_right_xz(seg_id, 0.0)
	var right_mid: Vector3 = graph.get_segment_right_xz(seg_id, 0.5)
	var right_end: Vector3 = graph.get_segment_right_xz(seg_id, 1.0)

	seg.p0 += right_start * shift_mag
	seg.p1 += right_mid * shift_mag
	seg.p2 += right_end * shift_mag
	seg.p3 += right_end * shift_mag
	seg.rebuild_lut()

	for pair in [[seg.start_port_id, seg.p0], [seg.end_port_id, seg.p3]]:
		var pid: String = str(pair[0])
		var end_pt: Vector3 = pair[1]
		var port: ConnectionPort = graph.ports.get(pid)
		if port != null:
			port.world_pos = end_pt
			var node: JunctionNode = graph.nodes.get(port.node_id)
			if node != null:
				if node.port_ids.size() == 1:
					node.anchor_pos = end_pt
					port.offset_mode = ConnectionPort.OffsetMode.CENTER
					port.local_offset_xz = Vector2.ZERO
				else:
					var off: Vector2 = Geom2D.xz(end_pt) - Geom2D.xz(node.anchor_pos)
					if off.length() > 0.05:
						port.offset_mode = ConnectionPort.OffsetMode.FREE_LOCAL
						port.local_offset_xz = off
					else:
						port.offset_mode = ConnectionPort.OffsetMode.CENTER
						port.local_offset_xz = Vector2.ZERO
				graph.mark_junction_dirty(node.id)

	graph.mark_segment_dirty(seg_id)
	graph.solve_dirty_junctions()
	return {"ok": true, "reason": "ok", "actual_delta": actual_delta}

static func upgrade_road_type(graph: RoadGraph, seg_id: String, new_pattern: String, lane_width: float = 3.5) -> bool:
	var seg: RoadSegment = graph.segments.get(seg_id)
	if seg == null:
		return false
	seg.road_type = RoadType.from_pattern(new_pattern, lane_width)
	graph.mark_segment_dirty(seg_id)
	for pid in [seg.start_port_id, seg.end_port_id]:
		var port: ConnectionPort = graph.ports.get(pid)
		if port != null and not port.node_id.is_empty():
			graph.mark_junction_dirty(port.node_id)
	graph.solve_dirty_junctions()
	return true

static func reverse_road_direction(graph: RoadGraph, seg_id: String) -> bool:
	var seg: RoadSegment = graph.segments.get(seg_id)
	if seg == null or seg.road_type == null or seg.road_type.lanes.is_empty():
		return false

	var old_lanes: Array[LaneDef] = seg.road_type.lanes
	var old_pat: String = ""
	for l in old_lanes:
		old_pat += "F" if l.direction == LaneDef.Direction.FORWARD else "B"

	# Mirror lane order + invert F <-> B (standard road reversal for asymmetric / one-way roads)
	var mirrored_pat: String = ""
	var mirrored_widths: Array[float] = []
	for i in range(old_lanes.size() - 1, -1, -1):
		var src: LaneDef = old_lanes[i]
		mirrored_pat += "B" if src.direction == LaneDef.Direction.FORWARD else "F"
		mirrored_widths.append(src.width)

	var final_pat: String = mirrored_pat
	var final_widths: Array[float] = mirrored_widths

	# Symmetric two-way roads (e.g. BF, BBFF) mirror onto themselves; invert in-place instead
	if final_pat == old_pat:
		final_pat = ""
		final_widths = []
		for src in old_lanes:
			final_pat += "B" if src.direction == LaneDef.Direction.FORWARD else "F"
			final_widths.append(src.width)

	var base_w: float = final_widths[0] if not final_widths.is_empty() else 3.5
	var new_rt: RoadType = RoadType.from_pattern(final_pat, base_w)

	# Preserve any non-uniform lane widths while recomputing offsets cleanly
	var has_custom_widths: bool = false
	for w in final_widths:
		if absf(w - base_w) > 0.001:
			has_custom_widths = true
			break
	if has_custom_widths and new_rt.lanes.size() == final_widths.size():
		var total_w: float = 0.0
		for i in range(final_widths.size()):
			new_rt.lanes[i].width = final_widths[i]
			total_w += final_widths[i]
		new_rt.total_width = total_w
		var cursor: float = -total_w * 0.5
		for i in range(new_rt.lanes.size()):
			var lw: float = new_rt.lanes[i].width
			new_rt.lanes[i].lateral_offset = cursor + lw * 0.5
			cursor += lw

	seg.road_type = new_rt
	graph.mark_segment_dirty(seg_id)
	for pid in [seg.start_port_id, seg.end_port_id]:
		var port: ConnectionPort = graph.ports.get(pid)
		if port != null and not port.node_id.is_empty():
			graph.mark_junction_dirty(port.node_id)
	graph.solve_dirty_junctions()
	return true

static func demolish_segment(graph: RoadGraph, seg_id: String) -> bool:
	return graph.remove_segment(seg_id)
