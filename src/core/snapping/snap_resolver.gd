class_name SnapResolver
extends RefCounted

# Input dictionaries expected for candidates:
# - nodes: Array of {"id": String, "pos": Vector3}
# - segments: Array of {
#     "id": String,
#     "p0": Vector3, "p1": Vector3, "p2": Vector3, "p3": Vector3,
#     "lanes": Array of {"index": int, "lateral_offset": float}
#   }
# Input dictionaries expected for candidates:
# - nodes: Array of {"id": String, "pos": Vector3}
# - segments: Array of {
#     "id": String,
#     "p0": Vector3, "p1": Vector3, "p2": Vector3, "p3": Vector3,
#     "lanes": Array of {"index": int, "lateral_offset": float}
#   }
static func resolve(
	raw_pos: Vector3,
	config: SnapConfig,
	nodes: Array = [],
	segments: Array = [],
	has_anchor_start: bool = false,
	anchor_start: Vector3 = Vector3.ZERO
) -> SnapResult:
	var flat_raw: Vector3 = Vector3(raw_pos.x, 0.0, raw_pos.z)

	# 1. NODE (highest priority)
	if config.is_active(SnapResult.SnapType.NODE):
		var best_node_dist: float = config.node_radius
		var best_node: Dictionary = {}
		for n_item in nodes:
			var n: Dictionary = n_item
			var npos: Vector3 = n.get("pos", Vector3.ZERO)
			var d: float = Vector2(flat_raw.x - npos.x, flat_raw.z - npos.z).length()
			if d <= best_node_dist:
				best_node_dist = d
				best_node = n
		if not best_node.is_empty():
			var r := SnapResult.new()
			r.snapped = true
			r.snap_type = SnapResult.SnapType.NODE
			var npos: Vector3 = best_node.get("pos", Vector3.ZERO)
			r.position = Vector3(npos.x, flat_raw.y, npos.z)
			r.target_id = str(best_node.get("id", ""))
			r.label = "NODE:%s" % r.target_id
			return r

	# 2. LANE & 3. SEGMENT (sampled curve lookup)
	var check_lane: bool = config.is_active(SnapResult.SnapType.LANE)
	var check_seg: bool = config.is_active(SnapResult.SnapType.SEGMENT)
	if check_lane or check_seg:
		var best_lane_dist: float = config.lane_radius
		var best_lane_res: SnapResult = null

		var best_seg_dist: float = config.segment_radius
		var best_seg_res: SnapResult = null

		for seg_item in segments:
			var seg: Dictionary = seg_item
			var p0: Vector3 = seg.get("p0", Vector3.ZERO)
			var p1: Vector3 = seg.get("p1", Vector3.ZERO)
			var p2: Vector3 = seg.get("p2", Vector3.ZERO)
			var p3: Vector3 = seg.get("p3", Vector3.ZERO)
			var samples: int = 32

			if check_seg:
				for i in range(samples + 1):
					var t: float = float(i) / float(samples)
					var pt: Vector3 = Bezier4.eval_point(p0, p1, p2, p3, t)
					var d: float = Vector2(flat_raw.x - pt.x, flat_raw.z - pt.z).length()
					if d <= best_seg_dist:
						best_seg_dist = d
						var sr := SnapResult.new()
						sr.snapped = true
						sr.snap_type = SnapResult.SnapType.SEGMENT
						sr.position = Vector3(pt.x, flat_raw.y, pt.z)
						sr.target_id = str(seg.get("id", ""))
						sr.curve_t = t
						sr.label = "SEG:%s(t=%.2f)" % [sr.target_id, t]
						best_seg_res = sr

			if check_lane:
				var lanes: Array = seg.get("lanes", [])
				for l_item in lanes:
					var l_info: Dictionary = l_item
					var l_idx: int = int(l_info.get("index", -1))
					var lat_off: float = float(l_info.get("lateral_offset", 0.0))
					var lane_pts: PackedVector3Array = BezierPlacement.offset_curve_points(p0, p1, p2, p3, lat_off, samples)
					for i in range(lane_pts.size()):
						var lpt: Vector3 = lane_pts[i]
						var d: float = Vector2(flat_raw.x - lpt.x, flat_raw.z - lpt.z).length()
						if d <= best_lane_dist:
							best_lane_dist = d
							var lr := SnapResult.new()
							lr.snapped = true
							lr.snap_type = SnapResult.SnapType.LANE
							lr.position = Vector3(lpt.x, flat_raw.y, lpt.z)
							lr.target_id = str(seg.get("id", ""))
							lr.lane_index = l_idx
							lr.curve_t = float(i) / float(samples)
							lr.label = "LANE:%s[L%d]" % [lr.target_id, l_idx]
							best_lane_res = lr

		if best_lane_res != null:
			return best_lane_res
		if best_seg_res != null:
			return best_seg_res

	# 4. ANGLE (when dragging/aiming from an anchor start point)
	if has_anchor_start and config.is_active(SnapResult.SnapType.ANGLE):
		var dx: float = flat_raw.x - anchor_start.x
		var dz: float = flat_raw.z - anchor_start.z
		var dist: float = sqrt(dx * dx + dz * dz)
		if dist > 0.5 and config.angle_step_deg > 0.0:
			var raw_deg: float = rad_to_deg(atan2(dz, dx))
			var snapped_deg: float = float(round(raw_deg / config.angle_step_deg)) * config.angle_step_deg
			var diff_deg: float = absf(wrapf(raw_deg - snapped_deg, -180.0, 180.0))
			if diff_deg <= config.angle_tolerance_deg:
				var rad: float = deg_to_rad(snapped_deg)
				var snapped_pos: Vector3 = Vector3(
					anchor_start.x + cos(rad) * dist,
					flat_raw.y,
					anchor_start.z + sin(rad) * dist
				)
				var ar := SnapResult.new()
				ar.snapped = true
				ar.snap_type = SnapResult.SnapType.ANGLE
				ar.position = snapped_pos
				ar.guide_start = Vector3(anchor_start.x, flat_raw.y, anchor_start.z)
				ar.guide_end = snapped_pos
				ar.label = "ANGLE:%.0fdeg" % snapped_deg
				return ar

	# 5. GUIDELINES (short local ±10m alignment line with existing nodes)
	if config.is_active(SnapResult.SnapType.GUIDELINE):
		var best_gx_dist: float = config.guideline_dist
		var matched_x: float = NAN
		var best_gz_dist: float = config.guideline_dist
		var matched_z: float = NAN

		for n_item in nodes:
			var n: Dictionary = n_item
			var npos: Vector3 = n.get("pos", Vector3.ZERO)
			var dx_abs: float = absf(flat_raw.x - npos.x)
			if dx_abs <= best_gx_dist:
				best_gx_dist = dx_abs
				matched_x = npos.x
			var dz_abs: float = absf(flat_raw.z - npos.z)
			if dz_abs <= best_gz_dist:
				best_gz_dist = dz_abs
				matched_z = npos.z

		if not is_nan(matched_x) or not is_nan(matched_z):
			var gx: float = matched_x if not is_nan(matched_x) else flat_raw.x
			var gz: float = matched_z if not is_nan(matched_z) else flat_raw.z
			var gr := SnapResult.new()
			gr.snapped = true
			gr.snap_type = SnapResult.SnapType.GUIDELINE
			gr.position = Vector3(gx, flat_raw.y, gz)
			if not is_nan(matched_x):
				gr.guide_start = Vector3(gx, flat_raw.y, gz - 10.0)
				gr.guide_end = Vector3(gx, flat_raw.y, gz + 10.0)
				gr.label = "GUIDE_X:%.1f" % gx
			else:
				gr.guide_start = Vector3(gx - 10.0, flat_raw.y, gz)
				gr.guide_end = Vector3(gx + 10.0, flat_raw.y, gz)
				gr.label = "GUIDE_Z:%.1f" % gz
			return gr

	return SnapResult.free_point(flat_raw)
