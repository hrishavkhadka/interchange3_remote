class_name SnapResult
extends RefCounted

enum SnapType {
	NONE,
	NODE,
	LANE,
	SEGMENT,
	ANGLE,
	GUIDELINE,
	ANGLE_AND_GUIDELINE
}

var snapped: bool = false
var snap_type: SnapType = SnapType.NONE
var position: Vector3 = Vector3.ZERO
var target_id: String = ""
var lane_index: int = -1
var curve_t: float = -1.0
var guide_start: Vector3 = Vector3.ZERO
var guide_end: Vector3 = Vector3.ZERO
var guide2_start: Vector3 = Vector3.ZERO
var guide2_end: Vector3 = Vector3.ZERO
var label: String = "FREE"

static func free_point(pos: Vector3) -> SnapResult:
	var r := SnapResult.new()
	r.snapped = false
	r.snap_type = SnapType.NONE
	r.position = pos
	r.label = "FREE"
	return r
