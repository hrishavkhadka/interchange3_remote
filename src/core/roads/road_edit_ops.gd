class_name RoadEditOps
extends RefCounted

enum EdgeSide {
	LEFT,
	RIGHT
}

# Adds/removes `delta_lanes` drivable lanes on `side` while locking the opposite curb in place.
# Outer CURB strips stay on the outside; medians and custom widths are preserved.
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
	var new_lanes: Array[LaneDef] = []
	var drivable_count: int = 0
	for l in rt.lanes:
		var copy: LaneDef = LaneDef.new()
		copy.kind = l.kind
		copy.direction = l.direction
		copy.width = l.width
		new_lanes.append(copy)
		if copy.is_drivable():
			drivable_count += 1

	if drivable_count <= 0:
		return {"ok": false, "reason": "no_drivable_lanes", "actual_delta": 0}

	var target_drivable: int = maxi(1, drivable_count + delta_lanes)
	var actual_delta: int = target_drivable - drivable_count
	if actual_delta == 0:
		return {"ok": false, "reason": "min_lanes_reached", "actual_delta": 0}

	var added_width: float = 0.0
	if actual_delta > 0:
		var edge_drivable_idx: int = _find_outer_drivable_index(new_lanes, side)
		if edge_drivable_idx < 0:
			return {"ok": false, "reason": "no_drivable_lanes", "actual_delta": 0}
		var template_lane: LaneDef = new_lanes[edge_drivable_idx]
		var insert_idx: int = edge_drivable_idx if side == EdgeSide.LEFT else edge_drivable_idx + 1
		for _i in range(actual_delta):
			var nl: LaneDef = LaneDef.new()
			nl.kind = LaneDef.LaneKind.DRIVABLE
			nl.direction = template_lane.direction
			nl.width = template_lane.width
			new_lanes.insert(insert_idx, nl)
			if side == EdgeSide.RIGHT:
				insert_idx += 1
			added_width += nl.width
	else:
		var remove_count: int = mini(-actual_delta, drivable_count - 1)
		actual_delta = -remove_count
		for _i in range(remove_count):
			var rm_idx: int = _find_outer_drivable_index(new_lanes, side)
			if rm_idx < 0:
				break
			var removed: LaneDef = new_lanes[rm_idx]
			new_lanes.remove_at(rm_idx)
			added_width -= removed.width

	var new_rt: RoadType = RoadType.from_lanes("", new_lanes)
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

static func _find_outer_drivable_index(lane_list: Array[LaneDef], side: EdgeSide) -> int:
	if side == EdgeSide.LEFT:
		for i in range(lane_list.size()):
			if lane_list[i].is_drivable():
				return i
	else:
		for i in range(lane_list.size() - 1, -1, -1):
			if lane_list[i].is_drivable():
				return i
	return -1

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
	var old_sig: String = _lane_signature(old_lanes)

	# Mirror lane order + invert F <-> B while preserving MEDIAN/CURB strips and widths.
	var mirrored_lanes: Array[LaneDef] = []
	for i in range(old_lanes.size() - 1, -1, -1):
		mirrored_lanes.append(_clone_flipped_lane(old_lanes[i]))

	var final_lanes: Array[LaneDef] = mirrored_lanes
	# Symmetric two-way roads (e.g. BF, BBMFF, CBMFC) mirror onto themselves; invert in-place instead.
	if _lane_signature(final_lanes) == old_sig:
		final_lanes = []
		for src in old_lanes:
			final_lanes.append(_clone_flipped_lane(src))

	seg.road_type = RoadType.from_lanes("", final_lanes)
	graph.mark_segment_dirty(seg_id)
	for pid in [seg.start_port_id, seg.end_port_id]:
		var port: ConnectionPort = graph.ports.get(pid)
		if port != null and not port.node_id.is_empty():
			graph.mark_junction_dirty(port.node_id)
	graph.solve_dirty_junctions()
	return true

static func _clone_flipped_lane(src: LaneDef) -> LaneDef:
	var copy: LaneDef = LaneDef.new()
	copy.kind = src.kind
	copy.width = src.width
	if src.is_drivable():
		copy.direction = LaneDef.Direction.BACKWARD if src.direction == LaneDef.Direction.FORWARD else LaneDef.Direction.FORWARD
	else:
		copy.direction = LaneDef.Direction.NONE
	return copy

static func _lane_signature(lane_list: Array[LaneDef]) -> String:
	var parts: Array[String] = []
	for l in lane_list:
		parts.append("%s:%.3f" % [l.token_label(), l.width])
	return "|".join(parts)

static func demolish_segment(graph: RoadGraph, seg_id: String) -> bool:
	return graph.remove_segment(seg_id)
