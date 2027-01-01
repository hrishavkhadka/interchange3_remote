class_name RoadType
extends RefCounted

var id: String = "FF"
var pattern: String = "FF"
var lane_width: float = 3.5
var total_width: float = 7.0
var lanes: Array[LaneDef] = []

# Parses patterns like "F", "FF", "BBMFF", "BBM2.5FF", "CBMFC", "C1.0BBM2FFC1.0".
# Default width for M (median) and C (curb) is half of lane_width.
static func from_pattern(pattern_str: String, lane_width: float = 3.5) -> RoadType:
	var cleaned: String = pattern_str.strip_edges().to_upper()
	if cleaned.is_empty():
		cleaned = "FF"

	var rt: RoadType = RoadType.new()
	rt.lane_width = maxf(lane_width, 0.5)
	var default_strip_w: float = maxf(rt.lane_width * 0.5, 0.25)

	var built_lanes: Array[LaneDef] = []
	var has_drivable: bool = false
	var i: int = 0
	var length_str: int = cleaned.length()
	while i < length_str:
		var ch: String = cleaned.substr(i, 1)
		if ch == "F" or ch == "B":
			var lane: LaneDef = LaneDef.from_char(ch, rt.lane_width)
			lane.index = built_lanes.size()
			built_lanes.append(lane)
			has_drivable = true
			i += 1
		elif ch == "M" or ch == "C":
			var j: int = i + 1
			var seen_dot: bool = false
			var num_str: String = ""
			while j < length_str:
				var next_ch: String = cleaned.substr(j, 1)
				if next_ch >= "0" and next_ch <= "9":
					num_str += next_ch
					j += 1
				elif next_ch == "." and not seen_dot:
					seen_dot = true
					num_str += next_ch
					j += 1
				else:
					break
			var strip_w: float = default_strip_w
			if not num_str.is_empty() and num_str != ".":
				strip_w = maxf(float(num_str), 0.25)
			var strip: LaneDef = LaneDef.from_char(ch, strip_w)
			strip.index = built_lanes.size()
			built_lanes.append(strip)
			i = j
		else:
			i += 1

	# Guardrail: every RoadType must contain at least one drivable lane.
	if built_lanes.is_empty() or not has_drivable:
		built_lanes.clear()
		var fallback: LaneDef = LaneDef.from_char("F", rt.lane_width)
		fallback.index = 0
		built_lanes.append(fallback)
		cleaned = "F"

	var sum_width: float = 0.0
	for lane in built_lanes:
		sum_width += lane.width

	rt.total_width = sum_width
	var running_left: float = -rt.total_width * 0.5
	for lane in built_lanes:
		lane.lateral_offset = running_left + (lane.width * 0.5)
		running_left += lane.width

	rt.lanes = built_lanes
	rt.pattern = _format_pattern_from_lanes(built_lanes, rt.lane_width)
	rt.id = rt.pattern
	return rt

# Builds a RoadType from a custom array of LaneDef objects (preserves kinds and widths).
static func from_lanes(custom_id: String, custom_lanes: Array[LaneDef]) -> RoadType:
	var rt: RoadType = RoadType.new()
	var sum_width: float = 0.0
	var drivable_sum: float = 0.0
	var drivable_count: int = 0
	var copied: Array[LaneDef] = []

	for src in custom_lanes:
		if src == null:
			continue
		var copy: LaneDef = LaneDef.new()
		copy.index = copied.size()
		copy.kind = src.kind
		copy.direction = LaneDef.Direction.NONE if not src.is_drivable() else src.direction
		var min_w: float = 0.5 if copy.is_drivable() else 0.25
		copy.width = maxf(src.width, min_w)
		copied.append(copy)
		sum_width += copy.width
		if copy.is_drivable():
			drivable_sum += copy.width
			drivable_count += 1

	if copied.is_empty() or drivable_count == 0:
		copied.clear()
		var fallback: LaneDef = LaneDef.from_char("F", 3.5)
		fallback.index = 0
		copied.append(fallback)
		sum_width = fallback.width
		drivable_sum = fallback.width
		drivable_count = 1

	rt.lane_width = (drivable_sum / float(drivable_count)) if drivable_count > 0 else 3.5
	rt.total_width = sum_width
	var running_left: float = -rt.total_width * 0.5
	for lane in copied:
		lane.lateral_offset = running_left + (lane.width * 0.5)
		running_left += lane.width

	rt.lanes = copied
	rt.pattern = _format_pattern_from_lanes(copied, rt.lane_width)
	rt.id = custom_id if not custom_id.is_empty() else rt.pattern
	return rt

func duplicate_type() -> RoadType:
	return RoadType.from_lanes(id, lanes)

func drivable_lane_count() -> int:
	var count: int = 0
	for lane in lanes:
		if lane.is_drivable():
			count += 1
	return count

static func _format_pattern_from_lanes(lane_list: Array[LaneDef], ref_lane_width: float) -> String:
	var default_strip_w: float = maxf(ref_lane_width * 0.5, 0.25)
	var out: String = ""
	for lane in lane_list:
		var tok: String = lane.token_label()
		out += tok
		if not lane.is_drivable() and absf(lane.width - default_strip_w) > 0.01:
			var rounded: float = snappedf(lane.width, 0.05)
			if absf(rounded - float(int(rounded))) < 0.001:
				out += str(int(rounded))
			else:
				out += str(rounded)
	return out
