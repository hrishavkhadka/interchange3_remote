class_name SnapResolver
extends RefCounted

# Input dictionaries expected for candidates:
# - nodes: Array of {"id": String, "pos": Vector3}
# - segments: Array of {
#     "id": String,
#     "p0": Vector3, "p1": Vector3, "p2": Vector3, "p3": Vector3,
#     "lanes": Array of {"index": int, "lateral_offset": float}
#   }

static func _estimate_curve_samples(
	p0: Vector3,
	p1: Vector3,
	p2: Vector3,
	p3: Vector3,
	min_samples: int = 24,
	max_samples: int = 96,
	step_m: float = 6.0
) -> int:
	var approx_len: float = (
		Vector2(p1.x - p0.x, p1.z - p0.z).length()
		+ Vector2(p2.x - p1.x, p2.z - p1.z).length()
		+ Vector2(p3.x - p2.x, p3.z - p2.z).length()
	)
	return clampi(int(ceil(approx_len / maxf(step_m, 1.0))), min_samples, max_samples)

static func _sample_bezier_polyline(p0: Vector3, p1: Vector3, p2: Vector3, p3: Vector3, samples: int) -> PackedVector3Array:
	var pts := PackedVector3Array()
	pts.resize(samples + 1)
	var inv_n: float = 1.0 / float(maxi(samples, 1))
	for i in range(samples + 1):
		pts[i] = Bezier4.eval_point(p0, p1, p2, p3, float(i) * inv_n)
	return pts

static func _closest_point_on_polyline_xz(raw_2d: Vector2, pts: PackedVector3Array) -> Dictionary:
	var n: int = pts.size()
	if n == 0:
		return {"found": false}
	if n == 1:
		var p0: Vector2 = Vector2(pts[0].x, pts[0].z)
		return {"found": true, "dist": raw_2d.distance_to(p0), "pt": p0, "t": 0.0}

	var best_d_sq: float = INF
	var best_pt: Vector2 = Vector2.ZERO
	var best_t: float = 0.0
	var seg_count: float = float(n - 1)

	for i in range(n - 1):
		var a: Vector2 = Vector2(pts[i].x, pts[i].z)
		var b: Vector2 = Vector2(pts[i + 1].x, pts[i + 1].z)
		var ab: Vector2 = b - a
		var ab_sq: float = ab.length_squared()
		var frac: float = 0.0
		if ab_sq > 0.000001:
			frac = clampf((raw_2d - a).dot(ab) / ab_sq, 0.0, 1.0)
		var proj: Vector2 = a + ab * frac
		var d_sq: float = raw_2d.distance_squared_to(proj)
		if d_sq < best_d_sq:
			best_d_sq = d_sq
			best_pt = proj
			best_t = (float(i) + frac) / seg_count

	return {
		"found": true,
		"dist": sqrt(best_d_sq),
		"pt": best_pt,
		"t": clampf(best_t, 0.0, 1.0)
	}

static func resolve(
	raw_pos: Vector3,
	config: SnapConfig,
	nodes: Array = [],
	segments: Array = [],
	has_anchor_start: bool = false,
	anchor_start: Vector3 = Vector3.ZERO,
	has_prev_dir: bool = false,
	prev_dir: Vector3 = Vector3.ZERO,
	has_guide_override: bool = false,
	guide_override_dir: Vector3 = Vector3.ZERO
) -> SnapResult:
	var flat_raw: Vector3 = Vector3(raw_pos.x, 0.0, raw_pos.z)
	var raw_2d: Vector2 = Vector2(flat_raw.x, flat_raw.z)
	var ref_pt: Vector3 = Vector3(anchor_start.x, 0.0, anchor_start.z)
	var ref_2d: Vector2 = Vector2(ref_pt.x, ref_pt.z)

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

	# 2. LANE & 3. SEGMENT (continuous polyline projection with length-adaptive sampling)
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
			var samples: int = _estimate_curve_samples(p0, p1, p2, p3, 24, 96, 6.0)

			if check_seg:
				var center_pts: PackedVector3Array = _sample_bezier_polyline(p0, p1, p2, p3, samples)
				var hit_s: Dictionary = _closest_point_on_polyline_xz(raw_2d, center_pts)
				if bool(hit_s.get("found", false)):
					var d: float = float(hit_s["dist"])
					if d <= best_seg_dist:
						best_seg_dist = d
						var t_hit: float = float(hit_s["t"])
						var exact_pt: Vector3 = Bezier4.eval_point(p0, p1, p2, p3, t_hit)
						var sr := SnapResult.new()
						sr.snapped = true
						sr.snap_type = SnapResult.SnapType.SEGMENT
						sr.position = Vector3(exact_pt.x, flat_raw.y, exact_pt.z)
						sr.target_id = str(seg.get("id", ""))
						sr.curve_t = t_hit
						sr.label = "SEG:%s(t=%.2f)" % [sr.target_id, t_hit]
						best_seg_res = sr

			if check_lane:
				var lanes: Array = seg.get("lanes", [])
				for l_item in lanes:
					var l_info: Dictionary = l_item
					var l_idx: int = int(l_info.get("index", -1))
					var lat_off: float = float(l_info.get("lateral_offset", 0.0))
					var lane_pts: PackedVector3Array = BezierPlacement.offset_curve_points(p0, p1, p2, p3, lat_off, samples)
					var hit_l: Dictionary = _closest_point_on_polyline_xz(raw_2d, lane_pts)
					if bool(hit_l.get("found", false)):
						var d_l: float = float(hit_l["dist"])
						if d_l <= best_lane_dist:
							best_lane_dist = d_l
							var pt_l: Vector2 = hit_l["pt"]
							var lr := SnapResult.new()
							lr.snapped = true
							lr.snap_type = SnapResult.SnapType.LANE
							lr.position = Vector3(pt_l.x, flat_raw.y, pt_l.y)
							lr.target_id = str(seg.get("id", ""))
							lr.lane_index = l_idx
							lr.curve_t = float(hit_l["t"])
							lr.label = "LANE:%s[L%d]" % [lr.target_id, l_idx]
							best_lane_res = lr

		if best_lane_res != null:
			return best_lane_res
		if best_seg_res != null:
			return best_seg_res

	# Determine local reference direction:
	var has_local_dir: bool = false
	var local_dir_xz: Vector2 = Vector2.ZERO
	var angle_label_suffix: String = "local"

	var guide_2d: Vector2 = Vector2(guide_override_dir.x, guide_override_dir.z)
	if has_anchor_start and has_guide_override and guide_2d.length_squared() > 0.0001:
		local_dir_xz = guide_2d.normalized()
		has_local_dir = true
		angle_label_suffix = "guide1"
	elif has_anchor_start:
		var prev_2d: Vector2 = Vector2(prev_dir.x, prev_dir.z)
		if has_prev_dir and prev_2d.length_squared() > 0.0001:
			local_dir_xz = prev_2d.normalized()
			has_local_dir = true
			angle_label_suffix = "prev_leg"
		else:
			var best_ref_dist: float = 15.0
			for seg_item in segments:
				var seg: Dictionary = seg_item
				var sp0: Vector3 = seg.get("p0", Vector3.ZERO)
				var sp1: Vector3 = seg.get("p1", Vector3.ZERO)
				var sp2: Vector3 = seg.get("p2", Vector3.ZERO)
				var sp3: Vector3 = seg.get("p3", Vector3.ZERO)
				var ref_samples: int = _estimate_curve_samples(sp0, sp1, sp2, sp3, 16, 64, 10.0)
				var ref_pts: PackedVector3Array = _sample_bezier_polyline(sp0, sp1, sp2, sp3, ref_samples)
				var hit_ref: Dictionary = _closest_point_on_polyline_xz(ref_2d, ref_pts)
				if bool(hit_ref.get("found", false)):
					var d_ref: float = float(hit_ref["dist"])
					if d_ref <= best_ref_dist:
						var tan3: Vector3 = Bezier4.eval_unit_tangent(sp0, sp1, sp2, sp3, float(hit_ref["t"]))
						var tan2: Vector2 = Vector2(tan3.x, tan3.z)
						if tan2.length_squared() > 0.0001:
							best_ref_dist = d_ref
							local_dir_xz = tan2.normalized()
							has_local_dir = true
							angle_label_suffix = "road_tan"

	# 4. Evaluate LOCAL ANGLE SNAP candidate (do not return yet; allow coexistence with guidelines)
	var angle_res: SnapResult = null
	var angle_dir_2d: Vector2 = Vector2.ZERO
	var snapped_rel_deg: float = 0.0

	if has_anchor_start and has_local_dir and config.is_active(SnapResult.SnapType.ANGLE):
		var dx: float = flat_raw.x - ref_pt.x
		var dz: float = flat_raw.z - ref_pt.z
		var dist: float = sqrt(dx * dx + dz * dz)
		if dist > 0.5 and config.angle_step_deg > 0.0:
			var base_deg: float = rad_to_deg(atan2(local_dir_xz.y, local_dir_xz.x))
			var raw_world_deg: float = rad_to_deg(atan2(dz, dx))
			var rel_deg: float = wrapf(raw_world_deg - base_deg, -180.0, 180.0)
			snapped_rel_deg = float(round(rel_deg / config.angle_step_deg)) * config.angle_step_deg
			var diff_deg: float = absf(rel_deg - snapped_rel_deg)
			if diff_deg <= config.angle_tolerance_deg:
				var final_deg: float = base_deg + snapped_rel_deg
				var rad: float = deg_to_rad(final_deg)
				angle_dir_2d = Vector2(cos(rad), sin(rad))
				var snapped_pos: Vector3 = Vector3(
					ref_pt.x + angle_dir_2d.x * dist,
					flat_raw.y,
					ref_pt.z + angle_dir_2d.y * dist
				)
				angle_res = SnapResult.new()
				angle_res.snapped = true
				angle_res.snap_type = SnapResult.SnapType.ANGLE
				angle_res.position = snapped_pos
				angle_res.guide_start = Vector3(ref_pt.x, flat_raw.y, ref_pt.z)
				angle_res.guide_end = snapped_pos
				angle_res.label = "LOCAL_ANGLE:%+.0fdeg(%s)" % [snapped_rel_deg, angle_label_suffix]

	# 5. Evaluate LOCAL GUIDELINES (and intersect with angle ray when both are active)
	if config.is_active(SnapResult.SnapType.GUIDELINE):
		var rays: Array[Dictionary] = []

		# 5a. Rays from active draft anchor when locally oriented
		if has_anchor_start and has_local_dir:
			var perp_a: Vector2 = Vector2(-local_dir_xz.y, local_dir_xz.x)
			for dir_opt in [local_dir_xz, -local_dir_xz, perp_a, -perp_a]:
				var d2: Vector2 = dir_opt
				rays.append({
					"origin": ref_2d,
					"dir": d2,
					"max_len": 24.0,
					"label": "ANCHOR_GUIDE",
					"is_anchor": true
				})

		# 5b. Tangent-extension & perpendicular rays from existing road endpoints and closest segment points
		for seg_item in segments:
			var seg: Dictionary = seg_item
			var sp0: Vector3 = seg.get("p0", Vector3.ZERO)
			var sp1: Vector3 = seg.get("p1", Vector3.ZERO)
			var sp2: Vector3 = seg.get("p2", Vector3.ZERO)
			var sp3: Vector3 = seg.get("p3", Vector3.ZERO)

			var p0_2d: Vector2 = Vector2(sp0.x, sp0.z)
			if raw_2d.distance_to(p0_2d) <= 26.0:
				var tan0_3: Vector3 = Bezier4.eval_unit_tangent(sp0, sp1, sp2, sp3, 0.0)
				var tan0_2: Vector2 = Vector2(tan0_3.x, tan0_3.z)
				if tan0_2.length_squared() > 0.0001:
					var out0: Vector2 = -tan0_2.normalized()
					var perp0: Vector2 = Vector2(-out0.y, out0.x)
					rays.append({"origin": p0_2d, "dir": out0, "max_len": 24.0, "label": "NODE_EXT_GUIDE", "is_anchor": false})
					rays.append({"origin": p0_2d, "dir": perp0, "max_len": 24.0, "label": "NODE_PERP_GUIDE", "is_anchor": false})
					rays.append({"origin": p0_2d, "dir": -perp0, "max_len": 24.0, "label": "NODE_PERP_GUIDE", "is_anchor": false})

			var p3_2d: Vector2 = Vector2(sp3.x, sp3.z)
			if raw_2d.distance_to(p3_2d) <= 26.0:
				var tan1_3: Vector3 = Bezier4.eval_unit_tangent(sp0, sp1, sp2, sp3, 1.0)
				var tan1_2: Vector2 = Vector2(tan1_3.x, tan1_3.z)
				if tan1_2.length_squared() > 0.0001:
					var out1: Vector2 = tan1_2.normalized()
					var perp1: Vector2 = Vector2(-out1.y, out1.x)
					rays.append({"origin": p3_2d, "dir": out1, "max_len": 24.0, "label": "NODE_EXT_GUIDE", "is_anchor": false})
					rays.append({"origin": p3_2d, "dir": perp1, "max_len": 24.0, "label": "NODE_PERP_GUIDE", "is_anchor": false})
					rays.append({"origin": p3_2d, "dir": -perp1, "max_len": 24.0, "label": "NODE_PERP_GUIDE", "is_anchor": false})

			var mid_samples: int = _estimate_curve_samples(sp0, sp1, sp2, sp3, 16, 64, 10.0)
			var mid_pts: PackedVector3Array = _sample_bezier_polyline(sp0, sp1, sp2, sp3, mid_samples)
			var hit_mid: Dictionary = _closest_point_on_polyline_xz(raw_2d, mid_pts)
			if bool(hit_mid.get("found", false)) and float(hit_mid["dist"]) <= 20.0:
				var mt: float = float(hit_mid["t"])
				if mt > 0.02 and mt < 0.98:
					var mt3: Vector3 = Bezier4.eval_unit_tangent(sp0, sp1, sp2, sp3, mt)
					var mt2: Vector2 = Vector2(mt3.x, mt3.z)
					if mt2.length_squared() > 0.0001:
						var best_mid_tan: Vector2 = mt2.normalized()
						var best_mid_pt: Vector2 = hit_mid["pt"]
						var m_perp: Vector2 = Vector2(-best_mid_tan.y, best_mid_tan.x)
						rays.append({"origin": best_mid_pt, "dir": m_perp, "max_len": 20.0, "label": "SEG_PERP_GUIDE", "is_anchor": false})
						rays.append({"origin": best_mid_pt, "dir": -m_perp, "max_len": 20.0, "label": "SEG_PERP_GUIDE", "is_anchor": false})

		# 5c. If angle snap matched, try intersecting angle ray with non-anchor guideline rays
		if angle_res != null:
			var best_ix_dist: float = config.guideline_dist * 1.5
			var best_ix_pt: Vector2 = Vector2.ZERO
			var best_ix_ray: Dictionary = {}

			for ray_item in rays:
				var ray: Dictionary = ray_item
				if bool(ray.get("is_anchor", false)):
					continue
				var r_orig: Vector2 = ray.get("origin", Vector2.ZERO)
				var r_dir: Vector2 = ray.get("dir", Vector2.ZERO)
				var r_max: float = float(ray.get("max_len", 20.0))

				# Solve: ref_2d + angle_dir_2d * u = r_orig + r_dir * v
				var det: float = r_dir.x * angle_dir_2d.y - angle_dir_2d.x * r_dir.y
				if absf(det) < 0.001:
					continue
				var rhs: Vector2 = r_orig - ref_2d
				var u: float = (r_dir.x * rhs.y - rhs.x * r_dir.y) / det
				var v: float = (angle_dir_2d.x * rhs.y - angle_dir_2d.y * rhs.x) / det
				if u >= 0.5 and v >= 1.0 and v <= r_max:
					var ix_pt: Vector2 = ref_2d + angle_dir_2d * u
					var d_ix: float = raw_2d.distance_to(ix_pt)
					if d_ix <= best_ix_dist:
						best_ix_dist = d_ix
						best_ix_pt = ix_pt
						best_ix_ray = ray

			if not best_ix_ray.is_empty():
				var b_orig: Vector2 = best_ix_ray.get("origin", Vector2.ZERO)
				var b_dir: Vector2 = best_ix_ray.get("dir", Vector2.ZERO)
				var b_len: float = float(best_ix_ray.get("max_len", 20.0))
				var combo := SnapResult.new()
				combo.snapped = true
				combo.snap_type = SnapResult.SnapType.ANGLE_AND_GUIDELINE
				combo.position = Vector3(best_ix_pt.x, flat_raw.y, best_ix_pt.y)
				combo.guide_start = Vector3(ref_pt.x, flat_raw.y, ref_pt.z)
				combo.guide_end = combo.position
				combo.guide2_start = Vector3(b_orig.x, flat_raw.y, b_orig.y)
				combo.guide2_end = Vector3(b_orig.x + b_dir.x * b_len, flat_raw.y, b_orig.y + b_dir.y * b_len)
				combo.label = "ANGLE+GUIDE:%+.0fdeg+%s" % [snapped_rel_deg, str(best_ix_ray.get("label", "GUIDE"))]
				return combo

			return angle_res

		# 5d. Guideline-only snap (when angle snap did not match)
		var best_perp_dist: float = config.guideline_dist
		var best_ray: Dictionary = {}
		var best_proj: Vector2 = Vector2.ZERO

		for ray_item in rays:
			var ray: Dictionary = ray_item
			var r_orig: Vector2 = ray.get("origin", Vector2.ZERO)
			var r_dir: Vector2 = ray.get("dir", Vector2.ZERO)
			var r_max: float = float(ray.get("max_len", 20.0))
			var rel: Vector2 = raw_2d - r_orig
			var along: float = rel.dot(r_dir)
			if along >= 1.0 and along <= r_max:
				var proj: Vector2 = r_orig + r_dir * along
				var p_dist: float = raw_2d.distance_to(proj)
				if p_dist <= best_perp_dist:
					best_perp_dist = p_dist
					best_ray = ray
					best_proj = proj

		if not best_ray.is_empty():
			var b_orig: Vector2 = best_ray.get("origin", Vector2.ZERO)
			var b_dir: Vector2 = best_ray.get("dir", Vector2.ZERO)
			var b_len: float = float(best_ray.get("max_len", 20.0))
			var gr := SnapResult.new()
			gr.snapped = true
			gr.snap_type = SnapResult.SnapType.GUIDELINE
			gr.position = Vector3(best_proj.x, flat_raw.y, best_proj.y)
			gr.guide_start = Vector3(b_orig.x, flat_raw.y, b_orig.y)
			gr.guide_end = Vector3(b_orig.x + b_dir.x * b_len, flat_raw.y, b_orig.y + b_dir.y * b_len)
			gr.label = str(best_ray.get("label", "LOCAL_GUIDE"))
			return gr

	if angle_res != null:
		return angle_res

	return SnapResult.free_point(flat_raw)
