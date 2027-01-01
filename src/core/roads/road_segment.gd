class_name RoadSegment
extends RefCounted

var id: String = ""
var road_type: RoadType = null
var p0: Vector3 = Vector3.ZERO
var p1: Vector3 = Vector3.ZERO
var p2: Vector3 = Vector3.ZERO
var p3: Vector3 = Vector3.ZERO
var start_port_id: String = ""
var end_port_id: String = ""
var lut: ArcLengthLUT = ArcLengthLUT.new()
var t_cut_start: float = 0.0
var t_cut_end: float = 1.0
var tangent_lock_start: bool = false
var tangent_lock_end: bool = false
var allow_lane_changes: bool = true
var speed_limit_kmh: int = 0 # 0 = road default from TrafficConfig

# Derived solver fields (unserialized; populated by JunctionSolver)
var is_swallowed_by_junction: bool = false
var swallowed_by_node_id: String = ""

func rebuild_lut(steps: int = 64) -> void:
	lut.build(p0, p1, p2, p3, steps)

func get_length() -> float:
	return lut.total_length

func get_effective_speed_mps(default_mps: float) -> float:
	if speed_limit_kmh <= 0:
		return default_mps
	return float(speed_limit_kmh) / 3.6

func to_snap_dict() -> Dictionary:
	var lane_meta: Array[Dictionary] = []
	if road_type != null:
		for lane in road_type.lanes:
			if not lane.is_drivable():
				continue
			lane_meta.append({
				"index": lane.index,
				"lateral_offset": lane.lateral_offset,
				"dir": lane.direction_label()
			})
	return {
		"id": id,
		"p0": p0,
		"p1": p1,
		"p2": p2,
		"p3": p3,
		"lanes": lane_meta
	}

func to_dict() -> Dictionary:
	var rt_id: String = road_type.id if road_type != null else "FF"
	var rt_pattern: String = road_type.pattern if road_type != null else "FF"
	var rt_lane_w: float = road_type.lane_width if road_type != null else 3.5
	var lane_list: Array[Dictionary] = []
	if road_type != null:
		for lane in road_type.lanes:
			lane_list.append({
				"dir": lane.token_label(),
				"kind": lane.kind_label(),
				"width": lane.width
			})
	return {
		"id": id,
		"rt_id": rt_id,
		"rt_pattern": rt_pattern,
		"rt_lane_width": rt_lane_w,
		"rt_lanes": lane_list,
		"p0": p0,
		"p1": p1,
		"p2": p2,
		"p3": p3,
		"start_port_id": start_port_id,
		"end_port_id": end_port_id,
		"t_cut_start": t_cut_start,
		"t_cut_end": t_cut_end,
		"tangent_lock_start": tangent_lock_start,
		"tangent_lock_end": tangent_lock_end,
		"allow_lane_changes": allow_lane_changes,
		"speed_limit_kmh": speed_limit_kmh
	}

static func from_dict(d: Dictionary) -> RoadSegment:
	var s: RoadSegment = RoadSegment.new()
	s.id = str(d.get("id", ""))
	var rt_id: String = str(d.get("rt_id", "FF"))
	var rt_pattern: String = str(d.get("rt_pattern", "FF"))
	var rt_lane_w: float = float(d.get("rt_lane_width", 3.5))
	var raw_lanes: Array = d.get("rt_lanes", [])
	if not raw_lanes.is_empty():
		var custom_lanes: Array[LaneDef] = []
		for l_item in raw_lanes:
			var l_dict: Dictionary = l_item
			var ch: String = str(l_dict.get("dir", "F"))
			var kind_str: String = str(l_dict.get("kind", ""))
			var lw: float = float(l_dict.get("width", rt_lane_w))
			var lane: LaneDef = LaneDef.from_char(ch, lw)
			if not kind_str.is_empty():
				lane.apply_kind_label(kind_str)
			custom_lanes.append(lane)
		s.road_type = RoadType.from_lanes(rt_id, custom_lanes)
	else:
		s.road_type = RoadType.from_pattern(rt_pattern, rt_lane_w)

	s.p0 = d.get("p0", Vector3.ZERO)
	s.p1 = d.get("p1", Vector3.ZERO)
	s.p2 = d.get("p2", Vector3.ZERO)
	s.p3 = d.get("p3", Vector3.ZERO)
	s.start_port_id = str(d.get("start_port_id", ""))
	s.end_port_id = str(d.get("end_port_id", ""))
	s.t_cut_start = float(d.get("t_cut_start", 0.0))
	s.t_cut_end = float(d.get("t_cut_end", 1.0))
	s.tangent_lock_start = bool(d.get("tangent_lock_start", false))
	s.tangent_lock_end = bool(d.get("tangent_lock_end", false))
	s.allow_lane_changes = bool(d.get("allow_lane_changes", true))
	s.speed_limit_kmh = maxi(0, int(d.get("speed_limit_kmh", 0)))
	s.rebuild_lut()
	return s
