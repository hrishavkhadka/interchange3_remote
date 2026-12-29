class_name LaneTrack
extends RefCounted

enum TrackKind {
	SEGMENT_LANE,
	JUNCTION_CONNECTOR
}

# Identity & Topology Metadata
var id: int = -1
var kind: TrackKind = TrackKind.SEGMENT_LANE

# For SEGMENT_LANE:
var segment_id: String = ""
var lane_index: int = -1
var lane_width: float = 3.5
var is_forward_dir: bool = true
var from_port_id: String = ""
var to_port_id: String = ""
var from_node_id: String = ""
var to_node_id: String = ""

# For JUNCTION_CONNECTOR:
var junction_node_id: String = ""
var conn_key: String = ""
var is_u_turn: bool = false
var detector_length: float = 0.0
var s_scale: float = 1.0 # Converts ConflictDetector 16-sample s -> this track's s

# Pre-sampled Geometry (always monotonic from s = 0.0 to s = length)
var points: PackedVector3Array = PackedVector3Array()
var tangents: PackedVector3Array = PackedVector3Array()
var cum_dists: PackedFloat32Array = PackedFloat32Array()
var speed_profile: PackedFloat32Array = PackedFloat32Array()

var length: float = 0.0
var base_speed_limit: float = 14.0
var avg_speed_limit: float = 14.0
var start_pos: Vector3 = Vector3.ZERO
var end_pos: Vector3 = Vector3.ZERO
var start_dir: Vector3 = Vector3.FORWARD
var end_dir: Vector3 = Vector3.FORWARD

# Graph Links (dense integer track IDs inside RouteGraph)
var next_track_ids: Array[int] = []
var prev_track_ids: Array[int] = []
var lane_change_neighbor_ids: Array[int] = [] # Same segment, same direction, adjacent lane

# Builds a drivable track for one lane on a RoadSegment, trimmed to [t_cut_start, t_cut_end].
# Always oriented in the direction cars actually travel (FORWARD: start->end, BACKWARD: end->start).
static func build_from_segment_lane(
	track_id: int,
	seg: RoadSegment,
	lane: LaneDef,
	start_port: ConnectionPort,
	end_port: ConnectionPort,
	speed_limit: float,
	config: TrafficConfig
) -> LaneTrack:
	var tr := LaneTrack.new()
	tr.id = track_id
	tr.kind = TrackKind.SEGMENT_LANE
	tr.segment_id = seg.id
	tr.lane_index = lane.index
	tr.lane_width = lane.width
	tr.base_speed_limit = maxf(speed_limit, 1.0)
	tr.is_forward_dir = (lane.direction == LaneDef.Direction.FORWARD)

	if tr.is_forward_dir:
		tr.from_port_id = start_port.id
		tr.to_port_id = end_port.id
		tr.from_node_id = start_port.node_id
		tr.to_node_id = end_port.node_id
	else:
		tr.from_port_id = end_port.id
		tr.to_port_id = start_port.id
		tr.from_node_id = end_port.node_id
		tr.to_node_id = start_port.node_id

	var t_a: float = clampf(seg.t_cut_start, 0.0, 1.0)
	var t_b: float = clampf(seg.t_cut_end, 0.0, 1.0)
	if t_b < t_a:
		var mid_t: float = 0.5 * (t_a + t_b)
		t_a = mid_t
		t_b = mid_t

	# Scale sample count slightly with segment length so short links stay cheap and long bends stay smooth.
	var approx_len: float = seg.get_length() * maxf(t_b - t_a, 0.01)
	var steps: int = clampi(int(ceil(approx_len / 1.5)), 6, config.segment_track_samples)

	var raw_pts: PackedVector3Array = PackedVector3Array()
	raw_pts.resize(steps + 1)

	var chord_dir: Vector3 = Vector3(seg.p3.x - seg.p0.x, 0.0, seg.p3.z - seg.p0.z)
	if chord_dir.length_squared() < 0.000001:
		chord_dir = Vector3.FORWARD
	else:
		chord_dir = chord_dir.normalized()

	for i in range(steps + 1):
		var frac: float = float(i) / float(steps)
		var t: float = lerpf(t_a, t_b, frac) if tr.is_forward_dir else lerpf(t_b, t_a, frac)
		var c_pt: Vector3 = Bezier4.eval_point(seg.p0, seg.p1, seg.p2, seg.p3, t)
		var tan_v: Vector3 = Bezier4.eval_unit_tangent(seg.p0, seg.p1, seg.p2, seg.p3, t)
		var flat_tan: Vector3 = Vector3(tan_v.x, 0.0, tan_v.z)
		if flat_tan.length_squared() < 0.000001:
			flat_tan = chord_dir
		else:
			flat_tan = flat_tan.normalized()
		# Matches RoadGraph.get_segment_right_xz: right normal looking p0 -> p3.
		var right_v: Vector3 = flat_tan.cross(Vector3.UP)
		if right_v.length_squared() < 0.000001:
			right_v = Vector3.RIGHT
		else:
			right_v = Vector3(right_v.x, 0.0, right_v.z).normalized()
		var off_pt: Vector3 = Vector3(c_pt.x, 0.0, c_pt.z) + right_v * lane.lateral_offset
		raw_pts[i] = off_pt

	tr._finalize_from_points(raw_pts, config)
	return tr

# Builds a drivable track for one active junction connector cubic Bezier (p0..p3).
static func build_from_connector(
	track_id: int,
	node: JunctionNode,
	conn: Dictionary,
	conn_key_str: String,
	from_track: LaneTrack,
	to_track: LaneTrack,
	speed_limit: float,
	config: TrafficConfig
) -> LaneTrack:
	var tr := LaneTrack.new()
	tr.id = track_id
	tr.kind = TrackKind.JUNCTION_CONNECTOR
	tr.junction_node_id = node.id
	tr.conn_key = conn_key_str
	tr.is_u_turn = bool(conn.get("is_u_turn", false))
	tr.from_port_id = str(conn.get("from_port_id", from_track.to_port_id))
	tr.to_port_id = str(conn.get("to_port_id", to_track.from_port_id))
	tr.from_node_id = node.id
	tr.to_node_id = node.id
	tr.lane_width = minf(from_track.lane_width, to_track.lane_width)
	var eff_limit: float = minf(speed_limit, config.u_turn_max_speed) if tr.is_u_turn else speed_limit
	tr.base_speed_limit = maxf(eff_limit, 1.0)

	var p0: Vector3 = _extract_xz_v3(conn.get("p0", null), from_track.end_pos)
	var p3: Vector3 = _extract_xz_v3(conn.get("p3", null), to_track.start_pos)
	var chord: float = p0.distance_to(p3)
	var fallback_handle: float = maxf(chord * 0.33, 0.5)
	var p1: Vector3 = _extract_xz_v3(conn.get("p1", null), p0 + from_track.end_dir * fallback_handle)
	var p2: Vector3 = _extract_xz_v3(conn.get("p2", null), p3 - to_track.start_dir * fallback_handle)

	var sample_span: float = maxf(chord * 1.65, 4.0) if tr.is_u_turn else maxf(chord, 2.0)
	var steps: int = clampi(int(ceil(sample_span / 0.75)), 8, config.connector_track_samples)
	var raw_pts: PackedVector3Array = PackedVector3Array()
	raw_pts.resize(steps + 1)
	for i in range(steps + 1):
		var t: float = float(i) / float(steps)
		var pt: Vector3 = Bezier4.eval_point(p0, p1, p2, p3, t)
		raw_pts[i] = Vector3(pt.x, 0.0, pt.z)

	tr._finalize_from_points(raw_pts, config)

	tr.detector_length = float(node.connector_lengths.get(conn_key_str, tr.length))
	if tr.detector_length > 0.001 and tr.length > 0.001:
		tr.s_scale = tr.length / tr.detector_length
	else:
		tr.s_scale = 1.0
	return tr

# Converts a ConflictDetector distance (16-sample) into this track's arc-length distance.
func detector_s_to_track_s(det_s: float) -> float:
	return clampf(det_s * s_scale, 0.0, length)

# Fast O(log N) world position lookup at distance s in [0, length].
func sample_pos(s: float) -> Vector3:
	var n: int = points.size()
	if n == 0:
		return Vector3.ZERO
	if n == 1 or length <= 0.0001:
		return points[0]
	var cs: float = clampf(s, 0.0, length)
	var lo: int = _find_segment_index(cs)
	var hi: int = mini(lo + 1, n - 1)
	var seg_len: float = cum_dists[hi] - cum_dists[lo]
	var frac: float = 0.0 if seg_len <= 0.00001 else (cs - cum_dists[lo]) / seg_len
	return points[lo].lerp(points[hi], frac)

# Fast O(log N) unit travel direction lookup at distance s in [0, length].
func sample_dir(s: float) -> Vector3:
	var n: int = tangents.size()
	if n == 0:
		return Vector3.FORWARD
	if n == 1 or length <= 0.0001:
		return tangents[0]
	var cs: float = clampf(s, 0.0, length)
	var lo: int = _find_segment_index(cs)
	var hi: int = mini(lo + 1, n - 1)
	var seg_len: float = cum_dists[hi] - cum_dists[lo]
	var frac: float = 0.0 if seg_len <= 0.00001 else (cs - cum_dists[lo]) / seg_len
	var blended: Vector3 = tangents[lo].lerp(tangents[hi], frac)
	if blended.length_squared() < 0.000001:
		return tangents[lo]
	return blended.normalized()

# Fast O(log N) curve-safe speed limit lookup (includes smooth pre-braking for bends ahead).
func sample_speed_limit(s: float) -> float:
	var n: int = speed_profile.size()
	if n == 0:
		return base_speed_limit
	if n == 1 or length <= 0.0001:
		return speed_profile[0]
	var cs: float = clampf(s, 0.0, length)
	var lo: int = _find_segment_index(cs)
	var hi: int = mini(lo + 1, n - 1)
	var seg_len: float = cum_dists[hi] - cum_dists[lo]
	var frac: float = 0.0 if seg_len <= 0.00001 else (cs - cum_dists[lo]) / seg_len
	return lerpf(speed_profile[lo], speed_profile[hi], frac)

# Projects a world XZ position onto this track, returning the closest distance s in [0, length].
func project_point_xz(world_pos: Vector3) -> float:
	var n: int = points.size()
	if n < 2 or length <= 0.0001:
		return 0.0
	var px: float = world_pos.x
	var pz: float = world_pos.z
	var best_d2: float = INF
	var best_s: float = 0.0
	for i in range(n - 1):
		var a: Vector3 = points[i]
		var b: Vector3 = points[i + 1]
		var abx: float = b.x - a.x
		var abz: float = b.z - a.z
		var ab2: float = abx * abx + abz * abz
		var t: float = 0.0
		if ab2 > 0.000001:
			t = clampf(((px - a.x) * abx + (pz - a.z) * abz) / ab2, 0.0, 1.0)
		var cx: float = a.x + abx * t
		var cz: float = a.z + abz * t
		var dx: float = px - cx
		var dz: float = pz - cz
		var d2: float = dx * dx + dz * dz
		if d2 < best_d2:
			best_d2 = d2
			best_s = lerpf(cum_dists[i], cum_dists[i + 1], t)
	return best_s

func _find_segment_index(s: float) -> int:
	var lo: int = 0
	var hi: int = cum_dists.size() - 1
	if s <= 0.0:
		return 0
	if s >= length:
		return maxi(hi - 1, 0)
	while lo + 1 < hi:
		var mid: int = (lo + hi) >> 1
		if cum_dists[mid] <= s:
			lo = mid
		else:
			hi = mid
	return lo

func _finalize_from_points(raw_pts: PackedVector3Array, config: TrafficConfig) -> void:
	points = raw_pts
	var n: int = points.size()
	cum_dists.resize(n)
	tangents.resize(n)
	speed_profile.resize(n)

	if n == 0:
		length = 0.0
		avg_speed_limit = base_speed_limit
		return

	cum_dists[0] = 0.0
	var accum: float = 0.0
	for i in range(1, n):
		accum += points[i - 1].distance_to(points[i])
		cum_dists[i] = accum
	length = accum

	# Compute unit tangents
	var fallback_dir: Vector3 = Vector3.FORWARD
	if n >= 2:
		var span: Vector3 = points[n - 1] - points[0]
		span.y = 0.0
		if span.length_squared() > 0.000001:
			fallback_dir = span.normalized()

	for i in range(n):
		var d: Vector3 = Vector3.ZERO
		if i == 0 and n >= 2:
			d = points[1] - points[0]
		elif i == n - 1 and n >= 2:
			d = points[n - 1] - points[n - 2]
		elif n >= 3:
			d = points[i + 1] - points[i - 1]
		d.y = 0.0
		if d.length_squared() < 0.000001:
			tangents[i] = fallback_dir
		else:
			tangents[i] = d.normalized()

	start_pos = points[0]
	end_pos = points[n - 1]
	start_dir = tangents[0]
	end_dir = tangents[n - 1]

	# Compute curvature-limited speed profile
	var min_v: float = minf(config.min_curve_speed, base_speed_limit)
	for i in range(n):
		speed_profile[i] = base_speed_limit

	if n >= 3 and length > 0.05:
		for i in range(1, n - 1):
			var d_prev: Vector3 = points[i] - points[i - 1]
			var d_next: Vector3 = points[i + 1] - points[i]
			d_prev.y = 0.0
			d_next.y = 0.0
			var l_prev: float = d_prev.length()
			var l_next: float = d_next.length()
			if l_prev < 0.001 or l_next < 0.001:
				continue
			var u0: Vector3 = d_prev / l_prev
			var u1: Vector3 = d_next / l_next
			var dot_v: float = clampf(u0.dot(u1), -1.0, 1.0)
			var angle: float = acos(dot_v)
			var ds: float = 0.5 * (l_prev + l_next)
			var kappa: float = angle / maxf(ds, 0.05)
			if kappa > 0.001:
				var v_bend: float = sqrt(config.max_lateral_accel / kappa)
				speed_profile[i] = clampf(v_bend, min_v, base_speed_limit)
		speed_profile[0] = speed_profile[1]
		speed_profile[n - 1] = speed_profile[n - 2]

		# Backward pass: smoothly pre-brake before upcoming tight curves on this track.
		var decel: float = maxf(config.comfort_decel, 1.0)
		for i in range(n - 2, -1, -1):
			var ds: float = cum_dists[i + 1] - cum_dists[i]
			if ds > 0.0:
				var v_next: float = speed_profile[i + 1]
				var v_entry_cap: float = sqrt(v_next * v_next + 2.0 * decel * ds)
				if v_entry_cap < speed_profile[i]:
					speed_profile[i] = v_entry_cap

	var sum_v: float = 0.0
	for i in range(n):
		sum_v += speed_profile[i]
	avg_speed_limit = maxf(sum_v / float(n), 1.0)

static func _extract_xz_v3(val: Variant, fallback: Vector3) -> Vector3:
	if val is Vector3:
		var v3: Vector3 = val
		return Vector3(v3.x, 0.0, v3.z)
	if val is Vector2:
		var v2: Vector2 = val
		return Vector3(v2.x, 0.0, v2.y)
	return Vector3(fallback.x, 0.0, fallback.z)
