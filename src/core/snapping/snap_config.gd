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

func is_active(type: SnapResult.SnapType) -> bool:
	match type:
		SnapResult.SnapType.NODE:
			return all_enabled or node_enabled
		SnapResult.SnapType.LANE:
			return all_enabled or lane_enabled
		SnapResult.SnapType.SEGMENT:
			return all_enabled or segment_enabled
		SnapResult.SnapType.ANGLE:
			return all_enabled or angle_enabled
		SnapResult.SnapType.GUIDELINE:
			return all_enabled or guideline_enabled
	return false
