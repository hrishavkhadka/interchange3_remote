class_name SnapConfig
extends RefCounted

var all_enabled: bool = true
var node_enabled: bool = true
var lane_enabled: bool = true
var segment_enabled: bool = true
var angle_enabled: bool = true
var guideline_enabled: bool = true

var node_radius: float = 2.5
var lane_radius: float = 1.2
var segment_radius: float = 2.0
var angle_step_deg: float = 15.0
var angle_tolerance_deg: float = 4.0
var guideline_dist: float = 1.5

func set_all(enabled: bool) -> void:
	all_enabled = enabled
	node_enabled = enabled
	lane_enabled = enabled
	segment_enabled = enabled
	angle_enabled = enabled
	guideline_enabled = enabled

func refresh_all_flag() -> void:
	all_enabled = (
		node_enabled
		and lane_enabled
		and segment_enabled
		and angle_enabled
		and guideline_enabled
	)

func is_active(type: SnapResult.SnapType) -> bool:
	match type:
		SnapResult.SnapType.NODE:
			return node_enabled
		SnapResult.SnapType.LANE:
			return lane_enabled
		SnapResult.SnapType.SEGMENT:
			return segment_enabled
		SnapResult.SnapType.ANGLE:
			return angle_enabled
		SnapResult.SnapType.GUIDELINE:
			return guideline_enabled
	return false
