class_name LaneDef
extends RefCounted

enum LaneKind {
	DRIVABLE,
	MEDIAN,
	CURB
}

enum Direction {
	FORWARD,
	BACKWARD,
	NONE
}

var index: int = 0
var kind: LaneKind = LaneKind.DRIVABLE
var direction: Direction = Direction.FORWARD
var width: float = 3.5
var lateral_offset: float = 0.0 # Meters from road centerline; negative = left, positive = right looking p0->p3

static func from_char(ch: String, lane_width: float = 3.5) -> LaneDef:
	var lane: LaneDef = LaneDef.new()
	lane.width = maxf(lane_width, 0.25)
	var upper: String = ch.strip_edges().to_upper()
	if upper == "M":
		lane.kind = LaneKind.MEDIAN
		lane.direction = Direction.NONE
	elif upper == "C":
		lane.kind = LaneKind.CURB
		lane.direction = Direction.NONE
	elif upper == "B":
		lane.kind = LaneKind.DRIVABLE
		lane.direction = Direction.BACKWARD
	else:
		lane.kind = LaneKind.DRIVABLE
		lane.direction = Direction.FORWARD
	return lane

func is_drivable() -> bool:
	return kind == LaneKind.DRIVABLE

func left_edge() -> float:
	return lateral_offset - width * 0.5

func right_edge() -> float:
	return lateral_offset + width * 0.5

func token_label() -> String:
	if kind == LaneKind.MEDIAN:
		return "M"
	if kind == LaneKind.CURB:
		return "C"
	return "F" if direction == Direction.FORWARD else "B"

func direction_label() -> String:
	return token_label()

func kind_label() -> String:
	if kind == LaneKind.MEDIAN:
		return "MEDIAN"
	if kind == LaneKind.CURB:
		return "CURB"
	return "DRIVABLE"

func apply_kind_label(label: String) -> void:
	var upper: String = label.strip_edges().to_upper()
	if upper == "MEDIAN":
		kind = LaneKind.MEDIAN
		direction = Direction.NONE
	elif upper == "CURB":
		kind = LaneKind.CURB
		direction = Direction.NONE
	elif upper == "DRIVABLE":
		kind = LaneKind.DRIVABLE
		if direction == Direction.NONE:
			direction = Direction.FORWARD
