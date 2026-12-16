class_name RoadType
extends RefCounted

var id: String = "FF"
var pattern: String = "FF"
var lane_width: float = 3.5
var total_width: float = 7.0
var lanes: Array[LaneDef] = []

# Parses patterns like "F", "B", "FF", "FFFFBBB", "BF", "FFBF".
static func from_pattern(pattern_str: String, lane_width: float = 3.5) -> RoadType:
	var cleaned := pattern_str.strip_edges().to_upper()
	if cleaned.is_empty():
		cleaned = "FF"

	var rt := RoadType.new()
	rt.id = cleaned
	rt.pattern = cleaned
	rt.lane_width = max(lane_width, 0.5)

	var built_lanes: Array[LaneDef] = []
	var sum_width: float = 0.0
	for i in range(cleaned.length()):
		var ch := cleaned.substr(i, 1)
		if ch != "F" and ch != "B":
			continue
		var lane := LaneDef.from_char(ch, rt.lane_width)
		lane.index = built_lanes.size()
		built_lanes.append(lane)
		sum_width += lane.width

	if built_lanes.is_empty():
		var fallback := LaneDef.from_char("F", rt.lane_width)
		fallback.index = 0
		built_lanes.append(fallback)
		sum_width = fallback.width

	rt.total_width = sum_width
	var running_left: float = -rt.total_width * 0.5
	for lane in built_lanes:
		lane.lateral_offset = running_left + (lane.width * 0.5)
		running_left += lane.width

	rt.lanes = built_lanes
	return rt

# Builds a RoadType from a custom array of LaneDef objects (for custom road builder).
static func from_lanes(custom_id: String, custom_lanes: Array[LaneDef]) -> RoadType:
	var rt := RoadType.new()
	rt.id = custom_id
	rt.pattern = ""
	var sum_width: float = 0.0
	var copied: Array[LaneDef] = []
	for i in range(custom_lanes.size()):
		var src := custom_lanes[i]
		var copy := LaneDef.new()
		copy.index = i
		copy.direction = src.direction
		copy.width = max(src.width, 0.5)
		copied.append(copy)
		sum_width += copy.width
		rt.pattern += copy.direction_label()

	rt.total_width = sum_width
	rt.lane_width = (sum_width / float(copied.size())) if not copied.is_empty() else 3.5
	var running_left: float = -rt.total_width * 0.5
	for lane in copied:
		lane.lateral_offset = running_left + (lane.width * 0.5)
		running_left += lane.width

	rt.lanes = copied
	return rt
