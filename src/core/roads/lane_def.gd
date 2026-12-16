class_name LaneDef
extends RefCounted

enum Direction {
	FORWARD,
	BACKWARD
}

var index: int = 0
var direction: Direction = Direction.FORWARD
var width: float = 3.5
var lateral_offset: float = 0.0 # Meters from road centerline; negative = left, positive = right looking p0->p3

static func from_char(ch: String, lane_width: float = 3.5) -> LaneDef:
	var lane := LaneDef.new()
	lane.width = lane_width
	var upper := ch.strip_edges().to_upper()
	if upper == "B":
		lane.direction = Direction.BACKWARD
	else:
		lane.direction = Direction.FORWARD
	return lane

func direction_label() -> String:
	return "F" if direction == Direction.FORWARD else "B"
