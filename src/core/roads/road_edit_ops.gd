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

	# Keep attached port offsets & node anchors synced with their moved endpoints.
	for pair in [[seg.start_port_id, seg.p0], [seg.end_port_id, seg.p3]]:
		var pid: String = str(pair[0])
		var end_pt: Vector3 = pair[1]
		var port: ConnectionPort = graph.ports.get(pid)
		if port != null:
			port.world_pos = end_pt
			var node: JunctionNode = graph.nodes.get(port.node_id)
			if node != null and node.port_ids.size() == 1:
				node.anchor_pos = end_pt
				graph.mark_junction_dirty(node.id)

	graph.mark_segment_dirty(seg_id)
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
	return true

static func reverse_road_direction(graph: RoadGraph, seg_id: String) -> bool:
	var seg: RoadSegment = graph.segments.get(seg_id)
	if seg == null or seg.road_type == null:
		return false
	var flipped: Array[LaneDef] = []
	for i in range(seg.road_type.lanes.size() - 1, -1, -1):
		var src: LaneDef = seg.road_type.lanes[i]
		var nl := LaneDef.new()
		nl.width = src.width
		nl.direction = LaneDef.Direction.BACKWARD if src.direction == LaneDef.Direction.FORWARD else LaneDef.Direction.FORWARD
		flipped.append(nl)
	seg.road_type = RoadType.from_lanes(seg.road_type.id, flipped)
	graph.mark_segment_dirty(seg_id)
	for pid in [seg.start_port_id, seg.end_port_id]:
		var port: ConnectionPort = graph.ports.get(pid)
		if port != null and not port.node_id.is_empty():
			graph.mark_junction_dirty(port.node_id)
	return true

static func demolish_segment(graph: RoadGraph, seg_id: String) -> bool:
	return graph.remove_segment(seg_id)
