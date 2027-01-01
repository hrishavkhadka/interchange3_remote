extends Node3D

@export var road_pattern: String = "FFFFBBB"
@export var lane_width: float = 3.5
@export var placement_mode: BezierPlacement.PlacementMode = BezierPlacement.PlacementMode.S_CURVE
@export var bend_offset: float = 6.0

var _snap_config: SnapConfig = SnapConfig.new()
var _graph: RoadGraph = RoadGraph.new()
var _draft_points: Array[Vector3] = []
var _first_point_guided: bool = false
var _first_point_guide_dir: Vector3 = Vector3.ZERO
var _current_snap: SnapResult = SnapResult.free_point(Vector3.ZERO)
var _last_logged_snap: String = ""

var _line_mesh: ImmediateMesh = ImmediateMesh.new()
var _mesh_instance: MeshInstance3D = MeshInstance3D.new()
var _orbit_cam: OrbitCamera = null
var _cam_node: Camera3D = null

var _poly_mesh: ImmediateMesh = ImmediateMesh.new()
var _poly_mesh_instance: MeshInstance3D = MeshInstance3D.new()
var _show_junction_debug: bool = true
var _draft_start_snap: SnapResult = null

var _preview_graph: RoadGraph = null
var _preview_cache_key: String = ""
var _preview_replaced_segs: Array[String] = []
var _preview_extra_segs: Array[String] = []
var _preview_affected_nodes: Array[String] = []
var _preview_seg_id: String = ""
var _hover_junction_id: String = ""
var _restrictions_enabled: bool = true
var _validator_cfg: PlacementValidator.Config = PlacementValidator.Config.new()
var _preview_validation: Dictionary = PlacementValidator.ok_result()
var _last_edit_block_msg: String = ""
var _btn_restrictions: Button = null

var _last_build_click_ms: int = 0

var _snap_align_valid: bool = false
var _snap_align_left: Vector3 = Vector3.ZERO
var _snap_align_right: Vector3 = Vector3.ZERO
var _snap_align_tangent: Vector3 = Vector3.RIGHT

# UI references
var _road_panel: PanelContainer = null
var _road_tray_btn: Button = null
var _custom_pattern_edit: LineEdit = null
var _snap_panel: PanelContainer = null
var _snap_tray_btn: Button = null
var _btn_all: Button = null
var _btn_node: Button = null
var _btn_lane: Button = null
var _btn_seg: Button = null
var _btn_angle: Button = null
var _btn_guide: Button = null


enum ActiveTool {
	BUILD,
	LANE_DRAG,
	UPGRADE,
	FLIP,
	DEMOLISH,
	CONNECTOR,
	SIGNALS,
	RULES
}

var _active_tool: ActiveTool = ActiveTool.BUILD
var _hover_seg_id: String = ""
var _hover_edge: Dictionary = {} # {"seg_id", "side", "t", "edge_pt", "outward_normal"}

var _dragging_edge: bool = false
var _drag_seg_id: String = ""
var _drag_edge_side: RoadEditOps.EdgeSide = RoadEditOps.EdgeSide.RIGHT
var _drag_start_world: Vector3 = Vector3.ZERO
var _drag_outward_normal: Vector3 = Vector3.RIGHT
var _drag_template_width: float = 3.5
var _drag_preview_delta: int = 0

# Tools tray UI references
var _tools_panel: PanelContainer = null
var _tools_tray_btn: Button = null
var _tool_status_label: Label = null
var _btn_tool_build: Button = null
var _btn_tool_lane_drag: Button = null
var _btn_tool_upgrade: Button = null
var _btn_tool_flip: Button = null
var _btn_tool_demolish: Button = null

# Connector editor state & UI references (Phase 4B)
var _edit_junction_id: String = ""
var _hover_conn_junction_id: String = ""
var _hover_lane_node: Dictionary = {}
var _hover_connector: Dictionary = {}
var _dragging_connector: bool = false
var _drag_src_node: Dictionary = {}
var _drag_cursor_2d: Vector2 = Vector2.ZERO
var _drag_snap_dst_node: Dictionary = {}

var _btn_tool_connector: Button = null
var _conn_panel: PanelContainer = null
var _conn_info_label: Label = null
var _btn_conn_reset: Button = null
var _btn_conn_autofill: Button = null
var _btn_conn_uturn: CheckButton = null

# Traffic Simulation & UI references (Phase 5B)
var _traffic_sim: TrafficSimulation = TrafficSimulation.new()
var _traffic_renderer: TrafficRenderer = null
var _traffic_panel: PanelContainer = null
var _btn_traffic_play: Button = null
var _btn_traffic_speed: Button = null
var _btn_traffic_rate: Button = null
var _btn_traffic_debug: Button = null
var _spin_traffic_limit: SpinBox = null
var _traffic_status_label: Label = null
var _traffic_hud_accum: float = 0.0

# Junction Control Overlay & UI references (Phase 6B)
var _hud_layer: CanvasLayer = null
var _control_overlay: JunctionControlOverlay = null
var _btn_tool_signals: Button = null

var _rules_overlay: SegmentRulesOverlay = null
var _btn_tool_rules: Button = null

# Map Save / Load Tray UI
var _saves_panel: PanelContainer = null
var _saves_tray_btn: Button = null
var _save_name_edit: LineEdit = null
var _saves_option: OptionButton = null
var _saves_status_label: Label = null
var _saves_items: Array[Dictionary] = []

# Connector Tool Junction Presets UI & live Rotate/Flip session
var _cp_box: VBoxContainer = null
var _cp_name_edit: LineEdit = null
var _cp_option: OptionButton = null
var _cp_scope_option: OptionButton = null
var _cp_btn_apply: Button = null
var _cp_btn_rotate: Button = null
var _cp_btn_flip: Button = null
var _cp_btn_delete: Button = null
var _cp_status_label: Label = null

var _cp_items: Array[Dictionary] = []
var _cp_valid_orients: Array[Dictionary] = []
var _cp_orient_idx: int = 0
var _cp_last_node_id: String = ""
var _cp_status_text: String = ""

var _cp_session_active: bool = false
var _cp_session_node_id: String = ""
var _cp_session_preset: Dictionary = {}
var _cp_session_pre_dict: Dictionary = {}
var _cp_last_applied_sig: String = ""
var _cp_session_apply_lanes: bool = true
var _cp_session_apply_controls: bool = false

func _ready() -> void:
	_setup_lighting_and_ground()
	_setup_camera()
	_setup_ui_trays()
	_setup_saves_tray()
	_setup_connector_preset_row()
	_seed_sample_network()

	_mesh_instance.mesh = _line_mesh
	var mat := StandardMaterial3D.new()
	mat.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	mat.vertex_color_use_as_albedo = true
	_mesh_instance.material_override = mat
	add_child(_mesh_instance)

	_poly_mesh_instance.mesh = _poly_mesh
	var poly_mat := StandardMaterial3D.new()
	poly_mat.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	poly_mat.vertex_color_use_as_albedo = true
	poly_mat.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
	poly_mat.cull_mode = BaseMaterial3D.CULL_DISABLED
	_poly_mesh_instance.material_override = poly_mat
	add_child(_poly_mesh_instance)

	_traffic_renderer = TrafficRenderer.new()
	_traffic_renderer.name = "TrafficRenderer"
	add_child(_traffic_renderer)

	_control_overlay = JunctionControlOverlay.new()
	_control_overlay.name = "JunctionControlOverlay"
	add_child(_control_overlay)
	_control_overlay.setup(_graph, _traffic_sim, _hud_layer)
	_control_overlay.graph_modified.connect(_on_control_overlay_graph_modified)
	
	_rules_overlay = SegmentRulesOverlay.new()
	add_child(_rules_overlay)
	_rules_overlay.setup(_graph, _hud_layer)
	_rules_overlay.graph_modified.connect(_on_rules_overlay_graph_modified)

	_notify_traffic_graph_changed()

	_sync_snap_buttons()
	_sync_tool_buttons()
	_sync_traffic_ui()
	_log_snap_status()
	_rebuild_visuals()
			
func _required_clicks_for_mode() -> int:
	match placement_mode:
		BezierPlacement.PlacementMode.STRAIGHT:
			return 2
		BezierPlacement.PlacementMode.CURVE:
			return 3
		BezierPlacement.PlacementMode.S_CURVE:
			return 4
	return 2

func _raycast_ground(screen_pos: Vector2) -> Dictionary:
	if _cam_node == null:
		return {"valid": false}
	var origin: Vector3 = _cam_node.project_ray_origin(screen_pos)
	var dir: Vector3 = _cam_node.project_ray_normal(screen_pos)
	if absf(dir.y) < 0.0001:
		return {"valid": false}
	var t: float = (0.05 - origin.y) / dir.y
	if t < 0.0:
		return {"valid": false}
	return {"valid": true, "pos": origin + dir * t}

func _seed_sample_network() -> void:
	_graph.clear()
	_graph.clear_history()
	var a: Vector3 = Vector3(-18.0, 0.05, -10.0)
	var b: Vector3 = Vector3(18.0, 0.05, -10.0)
	var na: String = _graph.ensure_node_at(a)
	var nb: String = _graph.ensure_node_at(b)
	var rt: RoadType = RoadType.from_pattern("FFFFBBB", 3.5)
	var ctrl: Dictionary = BezierPlacement.build_control_points(a, b, BezierPlacement.PlacementMode.STRAIGHT, 0.0)
	var seg: RoadSegment = _graph.add_segment_between_nodes(
		na, nb,
		ctrl.get("p0", a),
		ctrl.get("p1", a),
		ctrl.get("p2", b),
		ctrl.get("p3", b),
		rt
	)
	if seg != null:
		print("[GRAPH] Seeded ", seg.id, " len=", snappedf(seg.get_length(), 0.01), "m | ", _graph.debug_summary())

func _set_road_tray_minimized(minimized: bool) -> void:
	_road_panel.visible = not minimized
	_road_tray_btn.visible = minimized

func _set_snap_tray_minimized(minimized: bool) -> void:
	_snap_panel.visible = not minimized
	_snap_tray_btn.visible = minimized
	
func _set_tools_tray_minimized(minimized: bool) -> void:
	_tools_panel.visible = not minimized
	_tools_tray_btn.visible = minimized
				
func _on_select_pattern(pat: String) -> void:
	road_pattern = pat
	_custom_pattern_edit.text = pat
	print("[ROAD] Selected pattern: ", road_pattern)
	_rebuild_visuals()
	_sync_tool_buttons()

func _on_apply_custom_pattern() -> void:
	var cleaned: String = _custom_pattern_edit.text.strip_edges().to_upper()
	if not cleaned.is_empty():
		var rt: RoadType = RoadType.from_pattern(cleaned, lane_width)
		road_pattern = rt.pattern
		_custom_pattern_edit.text = road_pattern
		_last_edit_block_msg = ""
		_invalidate_preview_cache()
		print("[ROAD] Applied custom pattern: ", road_pattern, " (width=", rt.total_width, "m)")
		_rebuild_visuals()
		_sync_tool_buttons()

func _on_toggle_restrictions() -> void:
	_restrictions_enabled = not _restrictions_enabled
	_last_edit_block_msg = ""
	_invalidate_preview_cache()
	if _btn_restrictions != null:
		_btn_restrictions.button_pressed = _restrictions_enabled
		_btn_restrictions.text = "Rules: ON" if _restrictions_enabled else "Rules: OFF"
	print("[VALIDATOR] Build restrictions ", "ENABLED" if _restrictions_enabled else "DISABLED")
	_rebuild_visuals()
	_sync_tool_buttons()

func _on_toggle_all() -> void:
	_snap_config.set_all(_btn_all.button_pressed)
	_sync_snap_buttons()
	_log_snap_status()

func _on_toggle_mode(mode_key: String) -> void:
	match mode_key:
		"node":
			_snap_config.node_enabled = _btn_node.button_pressed
		"lane":
			_snap_config.lane_enabled = _btn_lane.button_pressed
		"seg":
			_snap_config.segment_enabled = _btn_seg.button_pressed
		"angle":
			_snap_config.angle_enabled = _btn_angle.button_pressed
		"guide":
			_snap_config.guideline_enabled = _btn_guide.button_pressed
	_snap_config.refresh_all_flag()
	_sync_snap_buttons()
	_log_snap_status()

func _sync_snap_buttons() -> void:
	_snap_config.refresh_all_flag()

	_btn_all.set_pressed_no_signal(_snap_config.all_enabled)
	_btn_all.text = "All: %s" % ("ON" if _snap_config.all_enabled else "OFF")

	_btn_node.set_pressed_no_signal(_snap_config.node_enabled)
	_btn_node.text = "Node: %s" % ("ON" if _snap_config.node_enabled else "OFF")

	_btn_lane.set_pressed_no_signal(_snap_config.lane_enabled)
	_btn_lane.text = "Lane: %s" % ("ON" if _snap_config.lane_enabled else "OFF")

	_btn_seg.set_pressed_no_signal(_snap_config.segment_enabled)
	_btn_seg.text = "Segment: %s" % ("ON" if _snap_config.segment_enabled else "OFF")

	_btn_angle.set_pressed_no_signal(_snap_config.angle_enabled)
	_btn_angle.text = "Angle: %s" % ("ON" if _snap_config.angle_enabled else "OFF")

	_btn_guide.set_pressed_no_signal(_snap_config.guideline_enabled)
	_btn_guide.text = "Guidelines: %s" % ("ON" if _snap_config.guideline_enabled else "OFF")

func _log_snap_status() -> void:
	print("[SNAP CONFIG] ALL=", _snap_config.all_enabled,
		" | Node=", _snap_config.node_enabled,
		" Lane=", _snap_config.lane_enabled,
		" Seg=", _snap_config.segment_enabled,
		" Angle=", _snap_config.angle_enabled,
		" Guide=", _snap_config.guideline_enabled)

func _setup_lighting_and_ground() -> void:
	var light := DirectionalLight3D.new()
	light.rotation_degrees = Vector3(-55.0, 35.0, 0.0)
	add_child(light)

	var ground := MeshInstance3D.new()
	var plane := PlaneMesh.new()
	plane.size = Vector2(200.0, 200.0)
	ground.mesh = plane
	var gmat := StandardMaterial3D.new()
	gmat.albedo_color = Color(0.12, 0.14, 0.17)
	ground.material_override = gmat
	add_child(ground)

func _setup_camera() -> void:
	_orbit_cam = OrbitCamera.new()
	_orbit_cam.name = "OrbitCamera"
	_cam_node = Camera3D.new()
	_cam_node.name = "Camera3D"
	_orbit_cam.add_child(_cam_node)
	add_child(_orbit_cam)

func _snap_color(t: SnapResult.SnapType) -> Color:
	match t:
		SnapResult.SnapType.NODE:
			return Color(0.1, 1.0, 0.3, 1.0)
		SnapResult.SnapType.LANE:
			return Color(0.2, 0.9, 1.0, 1.0)
		SnapResult.SnapType.SEGMENT:
			return Color(1.0, 0.85, 0.15, 1.0)
		SnapResult.SnapType.ANGLE:
			return Color(0.9, 0.4, 1.0, 1.0)
		SnapResult.SnapType.GUIDELINE:
			return Color(1.0, 0.5, 0.15, 1.0)
		SnapResult.SnapType.ANGLE_AND_GUIDELINE:
			return Color(1.0, 1.0, 1.0, 1.0)
	return Color(0.85, 0.85, 0.85, 1.0)

func _add_line(a: Vector3, b: Vector3, color: Color) -> void:
	_line_mesh.surface_set_color(color)
	_line_mesh.surface_add_vertex(a)
	_line_mesh.surface_set_color(color)
	_line_mesh.surface_add_vertex(b)

func _add_cross(center: Vector3, size: float, color: Color) -> void:
	_add_line(center - Vector3(size, 0.0, 0.0), center + Vector3(size, 0.0, 0.0), color)
	_add_line(center - Vector3(0.0, 0.0, size), center + Vector3(0.0, 0.0, size), color)

func _pick_nearest_segment(world_pos: Vector3) -> Dictionary:
	var best_id: String = ""
	var best_t: float = 0.0
	var best_dist: float = INF
	var flat_pos: Vector2 = Geom2D.xz(world_pos)
	var samples: int = 32

	for s_item in _graph.segments.values():
		var seg: RoadSegment = s_item
		var half_w: float = (seg.road_type.total_width * 0.5) if seg.road_type != null else 1.75
		var pick_limit: float = half_w + 1.5
		for i in range(samples + 1):
			var t: float = float(i) / float(samples)
			var pt: Vector3 = Bezier4.eval_point(seg.p0, seg.p1, seg.p2, seg.p3, t)
			var d: float = flat_pos.distance_to(Geom2D.xz(pt))
			if d <= pick_limit and d < best_dist:
				best_dist = d
				best_id = seg.id
				best_t = t

	if best_id.is_empty():
		return {}
	return {"seg_id": best_id, "t": best_t, "dist": best_dist}

func _pick_valid_exit_lane_node(
	node: JunctionNode,
	pos_2d: Vector2,
	src_port_id: String,
	src_lane_index: int,
	hit_radius: float = 1.15
) -> Dictionary:
	if node == null:
		return {}
	var best: Dictionary = {}
	var best_d: float = hit_radius
	for pid in node.get_effective_port_ids():
		var port: ConnectionPort = _graph.ports.get(pid)
		if port == null:
			continue
		for a_item in port.lane_anchors:
			var a_dict: Dictionary = a_item
			if bool(a_dict.get("is_incoming", false)):
				continue
			var lidx: int = int(a_dict.get("lane_index", 0))
			if _find_connection_record(node, src_port_id, src_lane_index, port.id, lidx).is_empty():
				continue
			var apos: Vector2 = a_dict.get("pos", Vector2.ZERO)
			var d: float = pos_2d.distance_to(apos)
			if d <= best_d:
				best_d = d
				best = {
					"port_id": port.id,
					"lane_index": lidx,
					"is_incoming": false,
					"pos": apos,
					"dir": a_dict.get("dir", Vector2.RIGHT)
				}
	return best

func _pick_nearest_edge(world_pos: Vector3, max_dist: float = 2.8) -> Dictionary:
	var best: Dictionary = {}
	var best_dist: float = max_dist
	var flat_pos: Vector2 = Geom2D.xz(world_pos)
	var samples: int = 32

	for s_item in _graph.segments.values():
		var seg: RoadSegment = s_item
		if seg.road_type == null:
			continue
		var half_w: float = seg.road_type.total_width * 0.5
		for side_idx in range(2):
			var side_enum: RoadEditOps.EdgeSide = RoadEditOps.EdgeSide.LEFT if side_idx == 0 else RoadEditOps.EdgeSide.RIGHT
			var lat_off: float = -half_w if side_enum == RoadEditOps.EdgeSide.LEFT else half_w
			var edge_pts: PackedVector3Array = BezierPlacement.offset_curve_points(seg.p0, seg.p1, seg.p2, seg.p3, lat_off, samples)
			for i in range(edge_pts.size()):
				var ept: Vector3 = edge_pts[i]
				var d: float = flat_pos.distance_to(Geom2D.xz(ept))
				if d <= best_dist:
					best_dist = d
					var t: float = float(i) / float(samples)
					var right_v: Vector3 = _graph.get_segment_right_xz(seg.id, t)
					var outward: Vector3 = -right_v if side_enum == RoadEditOps.EdgeSide.LEFT else right_v
					best = {
						"seg_id": seg.id,
						"side": side_enum,
						"t": t,
						"edge_pt": ept,
						"outward_normal": outward
					}
	return best

func _update_edge_drag_preview(hit_pos: Vector3) -> void:
	var seg: RoadSegment = _graph.segments.get(_drag_seg_id)
	if seg == null or seg.road_type == null:
		_dragging_edge = false
		return
	var delta_vec: Vector3 = Vector3(hit_pos.x - _drag_start_world.x, 0.0, hit_pos.z - _drag_start_world.z)
	var outward_meters: float = delta_vec.dot(_drag_outward_normal)
	var raw_delta: int = int(roundf(outward_meters / maxf(_drag_template_width, 0.5)))
	var cur_count: int = seg.road_type.lanes.size()
	var clamped_delta: int = maxi(1 - cur_count, raw_delta)
	if clamped_delta != _drag_preview_delta:
		_drag_preview_delta = clamped_delta
		var side_label: String = "LEFT" if _drag_edge_side == RoadEditOps.EdgeSide.LEFT else "RIGHT"
		print("[LANE DRAG] Preview ", _drag_seg_id, " ", side_label, " delta=", _drag_preview_delta, " (", cur_count, " -> ", cur_count + _drag_preview_delta, " lanes)")
		

func _draw_lane_direction_arrows(lpts: PackedVector3Array, forward_along_curve: bool, color: Color) -> void:
	var n: int = lpts.size()
	if n < 5:
		return
	var indices: Array[int] = [int(n / 3), int((n * 2) / 3)]
	for idx in indices:
		if idx <= 0 or idx >= n - 1:
			continue
		var dir: Vector3 = lpts[idx + 1] - lpts[idx - 1]
		dir.y = 0.0
		if dir.length_squared() < 0.000001:
			continue
		dir = dir.normalized()
		if not forward_along_curve:
			dir = -dir
		var right_v: Vector3 = dir.cross(Vector3.UP).normalized()
		var center_pt: Vector3 = lpts[idx]
		var tip: Vector3 = center_pt + dir * 0.75
		var wing_l: Vector3 = center_pt - dir * 0.45 - right_v * 0.5
		var wing_r: Vector3 = center_pt - dir * 0.45 + right_v * 0.5
		_add_line(tip, wing_l, color)
		_add_line(tip, wing_r, color)

func _add_diamond(center: Vector3, radius: float, color: Color) -> void:
	var n: Vector3 = center + Vector3(0.0, 0.0, -radius)
	var e: Vector3 = center + Vector3(radius, 0.0, 0.0)
	var s: Vector3 = center + Vector3(0.0, 0.0, radius)
	var w: Vector3 = center + Vector3(-radius, 0.0, 0.0)
	_add_line(n, e, color)
	_add_line(e, s, color)
	_add_line(s, w, color)
	_add_line(w, n, color)

func _handle_tool_left_click(hit_pos: Vector3) -> void:
	match _active_tool:
		ActiveTool.LANE_DRAG:
			var edge: Dictionary = _pick_nearest_edge(hit_pos, 2.8)
			if edge.is_empty():
				print("[LANE DRAG] No road edge near cursor")
				return
			var seg_id: String = str(edge.get("seg_id", ""))
			var seg: RoadSegment = _graph.segments.get(seg_id)
			if seg == null or seg.road_type == null or seg.road_type.lanes.is_empty():
				return
			var side_enum: RoadEditOps.EdgeSide = edge.get("side", RoadEditOps.EdgeSide.RIGHT) as RoadEditOps.EdgeSide
			var lanes_arr: Array[LaneDef] = seg.road_type.lanes
			_drag_seg_id = seg_id
			_drag_edge_side = side_enum
			_drag_start_world = hit_pos
			_drag_outward_normal = edge.get("outward_normal", Vector3.RIGHT)
			var tmpl_idx: int = RoadEditOps._find_outer_drivable_index(lanes_arr, side_enum)
			if tmpl_idx >= 0:
				_drag_template_width = lanes_arr[tmpl_idx].width
			else:
				_drag_template_width = lanes_arr[0].width if side_enum == RoadEditOps.EdgeSide.LEFT else lanes_arr[lanes_arr.size() - 1].width
			_drag_preview_delta = 0
			_dragging_edge = true
			_last_edit_block_msg = ""
			var side_label: String = "LEFT" if side_enum == RoadEditOps.EdgeSide.LEFT else "RIGHT"
			print("[LANE DRAG] Started on ", seg_id, " ", side_label, " edge (width=", _drag_template_width, "m)")

		ActiveTool.UPGRADE:
			var picked_u: Dictionary = _pick_nearest_segment(hit_pos)
			if picked_u.is_empty():
				return
			var uid: String = str(picked_u.get("seg_id", ""))
			if _restrictions_enabled:
				var check_u: Dictionary = _validate_upgrade_preview(uid, road_pattern)
				if not bool(check_u.get("ok", true)):
					_last_edit_block_msg = "[BLOCKED] " + str(check_u.get("reason", "Upgrade blocked"))
					print("[VALIDATOR] Upgrade blocked (", str(check_u.get("code", "")), "): ", str(check_u.get("reason", "")))
					_sync_tool_buttons()
					return
			_last_edit_block_msg = ""
			_graph.push_undo_snapshot()
			if RoadEditOps.upgrade_road_type(_graph, uid, road_pattern, lane_width):
				print("[UPGRADE] ", uid, " -> pattern=", road_pattern, " | ", _graph.debug_summary())
				_notify_traffic_graph_changed()
				_sync_tool_buttons()

		ActiveTool.FLIP:
			var picked_f: Dictionary = _pick_nearest_segment(hit_pos)
			if picked_f.is_empty():
				print("[FLIP] No segment under cursor")
				return
			var fid: String = str(picked_f.get("seg_id", ""))
			var old_seg: RoadSegment = _graph.segments.get(fid)
			var old_pat: String = old_seg.road_type.pattern if (old_seg != null and old_seg.road_type != null) else "?"
			_graph.push_undo_snapshot()
			if RoadEditOps.reverse_road_direction(_graph, fid):
				var fseg: RoadSegment = _graph.segments.get(fid)
				var fpat: String = fseg.road_type.pattern if (fseg != null and fseg.road_type != null) else "?"
				print("[FLIP] ", fid, ": ", old_pat, " -> ", fpat, " | ", _graph.debug_summary())
				_notify_traffic_graph_changed()

		ActiveTool.DEMOLISH:
			var picked_d: Dictionary = _pick_nearest_segment(hit_pos)
			if picked_d.is_empty():
				return
			var did: String = str(picked_d.get("seg_id", ""))
			_graph.push_undo_snapshot()
			if RoadEditOps.demolish_segment(_graph, did):
				_hover_seg_id = ""
				print("[DEMOLISH] Removed ", did, " | ", _graph.debug_summary())
				_notify_traffic_graph_changed()

func _build_lane_block_offsets(exist_rt: RoadType, new_half_w: float) -> Array[Dictionary]:
	var out: Array[Dictionary] = []
	if exist_rt == null or exist_rt.lanes.is_empty():
		return out

	var exist_hw: float = exist_rt.total_width * 0.5
	var boundaries: Array[float] = [-exist_hw]
	var cursor: float = -exist_hw
	for l in exist_rt.lanes:
		cursor += l.width
		boundaries.append(cursor)

	var seen: Array[float] = []
	var push_unique := func(val: float, tag: String) -> void:
		for s in seen:
			if absf(s - val) < 0.05:
				return
		seen.append(val)
		out.append({"offset": val, "tag": tag})

	# Always include exact flush-left and flush-right border alignments (works for narrower OR wider new roads!)
	push_unique.call(-exist_hw + new_half_w, "LANE_FLUSH_L")
	push_unique.call(exist_hw - new_half_w, "LANE_FLUSH_R")

	# Contiguous interior lane-to-lane alignments along every existing lane boundary
	for b in boundaries:
		var cand_l: float = b + new_half_w
		if cand_l >= -exist_hw + new_half_w - 0.05 and cand_l <= exist_hw - new_half_w + 0.05:
			push_unique.call(cand_l, "LANE_ALIGN")
		var cand_r: float = b - new_half_w
		if cand_r >= -exist_hw + new_half_w - 0.05 and cand_r <= exist_hw - new_half_w + 0.05:
			push_unique.call(cand_r, "LANE_ALIGN")

	push_unique.call(0.0, "LANE_CENTER")
	return out

func _refine_lane_block_snap(snap: SnapResult, raw_hit: Vector3) -> void:
	_snap_align_valid = false
	if snap == null or snap.snap_type != SnapResult.SnapType.LANE:
		return
	var seg: RoadSegment = _graph.segments.get(snap.target_id)
	if seg == null or seg.road_type == null:
		return

	var t_use: float = clampf(snap.curve_t, 0.0, 1.0)
	var start_thresh: float = maxf(0.08, seg.t_cut_start + 0.03)
	var end_thresh: float = minf(0.92, seg.t_cut_end - 0.03)
	if t_use <= start_thresh:
		t_use = 0.0
	elif t_use >= end_thresh:
		t_use = 1.0

	var base_pt: Vector3 = Bezier4.eval_point(seg.p0, seg.p1, seg.p2, seg.p3, t_use)
	var tan_v: Vector3 = Bezier4.eval_unit_tangent(seg.p0, seg.p1, seg.p2, seg.p3, t_use)
	var flat_tan: Vector3 = Vector3(tan_v.x, 0.0, tan_v.z)
	if flat_tan.length_squared() < 0.00001:
		return
	flat_tan = flat_tan.normalized()
	var right_v: Vector3 = flat_tan.cross(Vector3.UP).normalized()

	var new_rt: RoadType = RoadType.from_pattern(road_pattern, lane_width)
	var new_hw: float = new_rt.total_width * 0.5
	var cands: Array[Dictionary] = _build_lane_block_offsets(seg.road_type, new_hw)
	if cands.is_empty():
		return

	var raw_lat: float = (Vector3(raw_hit.x, 0.0, raw_hit.z) - Vector3(base_pt.x, 0.0, base_pt.z)).dot(right_v)
	var best_off: float = float(cands[0]["offset"])
	var best_tag: String = str(cands[0]["tag"])
	var best_dist: float = absf(raw_lat - best_off)
	for c in cands:
		var coff: float = float(c["offset"])
		var d: float = absf(raw_lat - coff)
		if d < best_dist:
			best_dist = d
			best_off = coff
			best_tag = str(c["tag"])

	var snapped_pt: Vector3 = base_pt + right_v * best_off
	snap.position = Vector3(snapped_pt.x, 0.05, snapped_pt.z)
	snap.curve_t = t_use
	snap.label = "%s(%s)" % [best_tag, seg.id]

	_snap_align_valid = true
	_snap_align_left = snap.position - right_v * new_hw
	_snap_align_right = snap.position + right_v * new_hw
	_snap_align_tangent = flat_tan

func _invalidate_preview_cache() -> void:
	_preview_graph = null
	_preview_cache_key = ""
	_preview_affected_nodes.clear()
	_preview_seg_id = ""
	_preview_replaced_segs.clear()
	_preview_extra_segs.clear()
	_preview_validation = PlacementValidator.ok_result()

func _is_preview_blocked() -> bool:
	return _restrictions_enabled and not bool(_preview_validation.get("ok", true))

func _collect_segment_affected_nodes(g: RoadGraph, seg_id: String) -> Array[String]:
	var seed_nodes: Array[String] = []
	var seg: RoadSegment = g.segments.get(seg_id)
	if seg != null:
		for pid in [seg.start_port_id, seg.end_port_id]:
			var port: ConnectionPort = g.ports.get(pid)
			if port != null and not port.node_id.is_empty() and not seed_nodes.has(port.node_id):
				seed_nodes.append(port.node_id)
	if seed_nodes.is_empty():
		return seed_nodes
	return JunctionSolver.expand_region(seed_nodes, g)

func _validate_upgrade_preview(seg_id: String, new_pattern: String) -> Dictionary:
	var pgraph: RoadGraph = _graph.clone_for_preview()
	if not RoadEditOps.upgrade_road_type(pgraph, seg_id, new_pattern, lane_width):
		return PlacementValidator.ok_result()
	var affected: Array[String] = _collect_segment_affected_nodes(pgraph, seg_id)
	return PlacementValidator.validate_segment_edit(_graph, pgraph, seg_id, affected, _validator_cfg)

func _validate_lane_drag_preview(seg_id: String, side: RoadEditOps.EdgeSide, delta_lanes: int) -> Dictionary:
	var pgraph: RoadGraph = _graph.clone_for_preview()
	var res: Dictionary = RoadEditOps.drag_edge_lanes(pgraph, seg_id, side, delta_lanes)
	if not bool(res.get("ok", false)):
		return PlacementValidator.ok_result()
	var affected: Array[String] = _collect_segment_affected_nodes(pgraph, seg_id)
	return PlacementValidator.validate_segment_edit(_graph, pgraph, seg_id, affected, _validator_cfg)

func _draw_non_drivable_strip(
	p0: Vector3,
	p1: Vector3,
	p2: Vector3,
	p3: Vector3,
	t0: float,
	t1: float,
	lane: LaneDef,
	samples: int,
	override_col: Color = Color(0.0, 0.0, 0.0, 0.0)
) -> void:
	var use_override: bool = (override_col.a > 0.01)
	var left_pts: PackedVector3Array = BezierPlacement.offset_curve_points_range(p0, p1, p2, p3, lane.left_edge(), t0, t1, samples)
	var right_pts: PackedVector3Array = BezierPlacement.offset_curve_points_range(p0, p1, p2, p3, lane.right_edge(), t0, t1, samples)
	var mid_pts: PackedVector3Array = BezierPlacement.offset_curve_points_range(p0, p1, p2, p3, lane.lateral_offset, t0, t1, samples)

	if lane.kind == LaneDef.LaneKind.MEDIAN:
		var border_col: Color = override_col if use_override else Color(0.72, 0.76, 0.70, 1.0)
		var fill_col: Color = override_col if use_override else Color(0.36, 0.78, 0.34, 1.0)
		for i in range(samples):
			_add_line(Vector3(left_pts[i].x, 0.08, left_pts[i].z), Vector3(left_pts[i + 1].x, 0.08, left_pts[i + 1].z), border_col)
			_add_line(Vector3(right_pts[i].x, 0.08, right_pts[i].z), Vector3(right_pts[i + 1].x, 0.08, right_pts[i + 1].z), border_col)
			_add_line(Vector3(mid_pts[i].x, 0.085, mid_pts[i].z), Vector3(mid_pts[i + 1].x, 0.085, mid_pts[i + 1].z), fill_col)
			# Diagonal chevron hatch across the median strip
			if (i % 2) == 0:
				_add_line(Vector3(left_pts[i].x, 0.082, left_pts[i].z), Vector3(right_pts[i + 1].x, 0.082, right_pts[i + 1].z), fill_col)
	else:
		# CURB / raised outer shoulder
		var edge_col: Color = override_col if use_override else Color(0.82, 0.84, 0.88, 1.0)
		var gutter_col: Color = override_col if use_override else Color(0.56, 0.59, 0.65, 1.0)
		for i in range(samples):
			_add_line(Vector3(left_pts[i].x, 0.075, left_pts[i].z), Vector3(left_pts[i + 1].x, 0.075, left_pts[i + 1].z), edge_col)
			_add_line(Vector3(right_pts[i].x, 0.075, right_pts[i].z), Vector3(right_pts[i + 1].x, 0.075, right_pts[i + 1].z), edge_col)
			if (i % 3) == 0:
				_add_line(Vector3(left_pts[i].x, 0.078, left_pts[i].z), Vector3(right_pts[i].x, 0.078, right_pts[i].z), gutter_col)

func _add_error_marker(world_pos: Vector3, radius: float, col: Color) -> void:
	var y: float = maxf(world_pos.y, 0.05) + 0.12
	var c := Vector3(world_pos.x, y, world_pos.z)
	_add_line(c + Vector3(-radius, 0.0, -radius), c + Vector3(radius, 0.0, radius), col)
	_add_line(c + Vector3(-radius, 0.0, radius), c + Vector3(radius, 0.0, -radius), col)
	var segs: int = 16
	var ring_r: float = radius * 1.25
	for i in range(segs):
		var a0: float = TAU * float(i) / float(segs)
		var a1: float = TAU * float(i + 1) / float(segs)
		var p0 := Vector3(c.x + cos(a0) * ring_r, y, c.z + sin(a0) * ring_r)
		var p1 := Vector3(c.x + cos(a1) * ring_r, y, c.z + sin(a1) * ring_r)
		_add_line(p0, p1, col)

func _draw_road_segment(draw_seg: RoadSegment, is_hovered: bool) -> void:
	if draw_seg == null or draw_seg.is_swallowed_by_junction:
		return
	var t0: float = draw_seg.t_cut_start
	var t1: float = draw_seg.t_cut_end
	if t1 <= t0 + 0.001:
		return

	var p0: Vector3 = draw_seg.p0
	var p1: Vector3 = draw_seg.p1
	var p2: Vector3 = draw_seg.p2
	var p3: Vector3 = draw_seg.p3
	var rt: RoadType = draw_seg.road_type
	var samples: int = 28

	var center_col: Color = Color(1.0, 0.85, 0.25, 1.0)
	if is_hovered:
		if _active_tool == ActiveTool.DEMOLISH:
			center_col = Color(1.0, 0.2, 0.2, 1.0)
		elif _active_tool == ActiveTool.UPGRADE:
			center_col = Color(0.4, 1.0, 0.5, 1.0)
		elif _active_tool == ActiveTool.FLIP:
			center_col = Color(1.0, 0.5, 1.0, 1.0)

	var has_center_median: bool = false
	if rt != null:
		for l_chk in rt.lanes:
			if l_chk.kind == LaneDef.LaneKind.MEDIAN and l_chk.left_edge() <= 0.05 and l_chk.right_edge() >= -0.05:
				has_center_median = true
				break

	if is_hovered or not has_center_median:
		var center_pts: PackedVector3Array = Bezier4.sample_points_range(p0, p1, p2, p3, t0, t1, samples)
		for i in range(samples):
			_add_line(center_pts[i], center_pts[i + 1], center_col)

	if rt != null:
		var half_w: float = rt.total_width * 0.5
		var left_edge: PackedVector3Array = BezierPlacement.offset_curve_points_range(p0, p1, p2, p3, -half_w, t0, t1, samples)
		var right_edge: PackedVector3Array = BezierPlacement.offset_curve_points_range(p0, p1, p2, p3, half_w, t0, t1, samples)
		var base_edge_col: Color = Color(0.85, 0.85, 0.85, 1.0)
		if is_hovered:
			base_edge_col = center_col

		var left_col: Color = base_edge_col
		var right_col: Color = base_edge_col
		if _active_tool == ActiveTool.LANE_DRAG and not _dragging_edge and str(_hover_edge.get("seg_id", "")) == draw_seg.id:
			var h_side: RoadEditOps.EdgeSide = _hover_edge.get("side", RoadEditOps.EdgeSide.RIGHT) as RoadEditOps.EdgeSide
			if h_side == RoadEditOps.EdgeSide.LEFT:
				left_col = Color(0.2, 1.0, 0.4, 1.0)
			else:
				right_col = Color(0.2, 1.0, 0.4, 1.0)

		for i in range(samples):
			_add_line(left_edge[i], left_edge[i + 1], left_col)
			_add_line(right_edge[i], right_edge[i + 1], right_col)

		var demolish_hover: bool = (is_hovered and _active_tool == ActiveTool.DEMOLISH)
		for l in rt.lanes:
			if not l.is_drivable():
				var ov_col: Color = Color(1.0, 0.25, 0.25, 1.0) if demolish_hover else Color(0.0, 0.0, 0.0, 0.0)
				_draw_non_drivable_strip(p0, p1, p2, p3, t0, t1, l, samples, ov_col)
				continue
			var lpts: PackedVector3Array = BezierPlacement.offset_curve_points_range(p0, p1, p2, p3, l.lateral_offset, t0, t1, samples)
			var is_fwd: bool = (l.direction == LaneDef.Direction.FORWARD)
			var lcol: Color = Color(0.20, 0.86, 1.0, 1.0) if is_fwd else Color(1.0, 0.42, 0.22, 1.0)
			if demolish_hover:
				lcol = Color(1.0, 0.25, 0.25, 1.0)
			for i in range(samples):
				_add_line(lpts[i], lpts[i + 1], lcol)
			_draw_lane_direction_arrows(lpts, is_fwd, lcol)

func _find_junction_containing_point(graph: RoadGraph, pos: Vector3) -> String:
	var flat_pt: Vector2 = Geom2D.xz(pos)
	# 1. Strictly inside any solved Junction/Transition boundary polygon
	for n_item in graph.nodes.values():
		var node: JunctionNode = n_item
		for poly in _get_node_polys(node):
			if poly.size() >= 3 and Geometry2D.is_point_in_polygon(flat_pt, poly):
				return node.id

	# 2. Within 1.25m of any solved Junction/Transition boundary polygon edge
	var best_edge_id: String = ""
	var best_edge_dist: float = 1.25
	for n_item in graph.nodes.values():
		var node: JunctionNode = n_item
		for poly in _get_node_polys(node):
			if poly.size() >= 3:
				var ed: float = Geom2D.point_to_polygon_edge_distance(flat_pt, poly)
				if ed <= best_edge_dist:
					best_edge_dist = ed
					best_edge_id = node.id
	if not best_edge_id.is_empty():
		return best_edge_id

	# 3. Across the end mouth of a 1-leg ENDPOINT
	for n_item in graph.nodes.values():
		var node: JunctionNode = n_item
		if node.port_ids.size() == 1:
			var port: ConnectionPort = graph.ports.get(node.port_ids[0])
			var seg: RoadSegment = graph.segments.get(port.segment_id) if port != null else null
			if port != null and seg != null and seg.road_type != null:
				var end_2d: Vector2 = Geom2D.xz(port.world_pos)
				var rel: Vector2 = flat_pt - end_2d
				var along: float = absf(rel.dot(port.out_dir))
				var across: float = absf(rel.dot(port.right_dir))
				if along <= 1.5 and across <= seg.road_type.total_width * 0.5 + 0.75:
					return node.id

	return ""

func _find_segment_body_hit(graph: RoadGraph, pos: Vector3, extra_margin: float = 0.5) -> Dictionary:
	var flat_pt: Vector2 = Geom2D.xz(pos)
	var best_seg_id: String = ""
	var best_t: float = 0.0
	var best_lat_dist: float = INF
	var best_score: float = INF # d - half_w (negative = inside road surface)

	for s_item in graph.segments.values():
		var seg: RoadSegment = s_item
		if seg == null or seg.road_type == null or seg.is_swallowed_by_junction:
			continue
		var t0: float = seg.t_cut_start
		var t1: float = seg.t_cut_end
		if t1 <= t0 + 0.001:
			continue
		var vis_len: float = seg.get_length() * (t1 - t0)
		if vis_len < 0.01:
			continue
		var half_w: float = seg.road_type.total_width * 0.5
		var limit: float = half_w + extra_margin

		var steps: int = maxi(24, int(ceilf(vis_len / 2.5)))
		var prev_t: float = t0
		var prev_pt: Vector2 = Geom2D.xz(Bezier4.eval_point(seg.p0, seg.p1, seg.p2, seg.p3, t0))
		var seg_best_d: float = INF
		var seg_best_t: float = t0

		for i in range(1, steps + 1):
			var cur_t: float = lerpf(t0, t1, float(i) / float(steps))
			var cur_pt: Vector2 = Geom2D.xz(Bezier4.eval_point(seg.p0, seg.p1, seg.p2, seg.p3, cur_t))
			var ab: Vector2 = cur_pt - prev_pt
			var ab_sq: float = ab.length_squared()
			var u: float = 0.0
			if ab_sq > 0.000001:
				u = clampf((flat_pt - prev_pt).dot(ab) / ab_sq, 0.0, 1.0)
			var proj: Vector2 = prev_pt + ab * u
			var d: float = flat_pt.distance_to(proj)
			if d < seg_best_d:
				seg_best_d = d
				seg_best_t = lerpf(prev_t, cur_t, u)
			prev_t = cur_t
			prev_pt = cur_pt

		if seg_best_d <= limit:
			var step_t: float = (t1 - t0) / float(steps)
			var lo: float = maxf(t0, seg_best_t - step_t)
			var hi: float = minf(t1, seg_best_t + step_t)
			for _iter in range(6):
				var t1_probe: float = lerpf(lo, hi, 0.3333)
				var t2_probe: float = lerpf(lo, hi, 0.6667)
				var d1: float = flat_pt.distance_to(Geom2D.xz(Bezier4.eval_point(seg.p0, seg.p1, seg.p2, seg.p3, t1_probe)))
				var d2: float = flat_pt.distance_to(Geom2D.xz(Bezier4.eval_point(seg.p0, seg.p1, seg.p2, seg.p3, t2_probe)))
				if d1 < d2:
					hi = t2_probe
					if d1 < seg_best_d:
						seg_best_d = d1
						seg_best_t = t1_probe
				else:
					lo = t1_probe
					if d2 < seg_best_d:
						seg_best_d = d2
						seg_best_t = t2_probe

			var score: float = seg_best_d - half_w
			if score < best_score:
				best_score = score
				best_lat_dist = seg_best_d
				best_seg_id = seg.id
				best_t = seg_best_t

	if best_seg_id.is_empty():
		return {"hit": false}
	return {
		"hit": true,
		"seg_id": best_seg_id,
		"t": best_t,
		"dist": best_lat_dist
	}

func _resolve_endpoint_attachment(
	graph: RoadGraph,
	snap: SnapResult,
	fallback_pos: Vector3,
	split_history: Dictionary = {}
) -> Dictionary:
	# 1. Explicit NODE snap always wins
	if snap != null and snap.snap_type == SnapResult.SnapType.NODE and graph.nodes.has(snap.target_id):
		var n: JunctionNode = graph.nodes.get(snap.target_id)
		return {"node_id": n.id, "pos": n.anchor_pos, "offset_attached": false, "did_split": false, "via": "NODE"}

	# 2. Existing junction patches & 1-leg endpoint mouths BEFORE trying to split any leg.
	# Matches _hover_junction_id so clicking a highlighted patch always joins it.
	var containing_id: String = _find_junction_containing_point(graph, fallback_pos)
	if not containing_id.is_empty():
		var cnode: JunctionNode = graph.nodes.get(containing_id)
		var is_off: bool = Geom2D.xz(fallback_pos).distance_to(Geom2D.xz(cnode.anchor_pos)) > 0.25
		var attach_p: Vector3 = fallback_pos if is_off else cnode.anchor_pos
		return {"node_id": containing_id, "pos": attach_p, "offset_attached": is_off, "did_split": false, "via": "PATCH"}

	# 3. Explicit LANE or SEGMENT snap -> split (or attach to endpoint inside guard margin)
	if snap != null and (snap.snap_type == SnapResult.SnapType.LANE or snap.snap_type == SnapResult.SnapType.SEGMENT):
		var target_seg_id: String = snap.target_id
		var target_t: float = clampf(snap.curve_t, 0.0, 1.0)

		while not graph.segments.has(target_seg_id) and split_history.has(target_seg_id):
			var rec: Dictionary = split_history.get(target_seg_id, {})
			var st: float = float(rec.get("split_t", 0.5))
			if absf(target_t - st) < 0.02:
				var existing_mid_id: String = str(rec.get("node_id", ""))
				var existing_mid: JunctionNode = graph.nodes.get(existing_mid_id)
				if existing_mid != null:
					var is_mid_off: bool = Geom2D.xz(fallback_pos).distance_to(Geom2D.xz(existing_mid.anchor_pos)) > 0.25
					var mid_pos: Vector3 = fallback_pos if is_mid_off else existing_mid.anchor_pos
					return {"node_id": existing_mid_id, "pos": mid_pos, "offset_attached": is_mid_off, "did_split": false, "via": "SPLIT_SAME_NODE"}
				break
			elif target_t < st:
				target_seg_id = str(rec.get("left_seg_id", ""))
				target_t = target_t / maxf(st, 0.0001)
			else:
				target_seg_id = str(rec.get("right_seg_id", ""))
				target_t = (target_t - st) / maxf(1.0 - st, 0.0001)

		if graph.segments.has(target_seg_id):
			var sres: Dictionary = graph.split_segment_at_t(target_seg_id, target_t)
			if bool(sres.get("ok", false)):
				var resolved_nid: String = str(sres.get("node_id", ""))
				var did_split: bool = bool(sres.get("did_split", false))
				if did_split:
					split_history[target_seg_id] = sres
				var node_ref: JunctionNode = graph.nodes.get(resolved_nid)
				var attach_pos: Vector3 = fallback_pos
				var is_off: bool = false
				if node_ref != null:
					if snap.snap_type == SnapResult.SnapType.SEGMENT:
						attach_pos = node_ref.anchor_pos
						is_off = false
					else:
						is_off = Geom2D.xz(attach_pos).distance_to(Geom2D.xz(node_ref.anchor_pos)) > 0.25
						if not is_off:
							attach_pos = node_ref.anchor_pos
				return {
					"node_id": resolved_nid,
					"pos": attach_pos,
					"offset_attached": is_off,
					"did_split": did_split,
					"split_info": sres,
					"orig_seg_id": target_seg_id,
					"via": "SNAP_SPLIT" if did_split else "SNAP_END"
				}

	# 4. Snap-free / ANGLE / GUIDELINE hit on any road's asphalt body -> split it
	var body_hit: Dictionary = _find_segment_body_hit(graph, fallback_pos, 0.5)
	if bool(body_hit.get("hit", false)):
		var b_seg_id: String = str(body_hit.get("seg_id", ""))
		var b_t: float = float(body_hit.get("t", 0.5))
		var b_dist: float = float(body_hit.get("dist", 0.0))
		var bres: Dictionary = graph.split_segment_at_t(b_seg_id, b_t)
		if bool(bres.get("ok", false)):
			var b_nid: String = str(bres.get("node_id", ""))
			var b_did_split: bool = bool(bres.get("did_split", false))
			if b_did_split:
				split_history[b_seg_id] = bres
			var b_node: JunctionNode = graph.nodes.get(b_nid)
			var is_free_snap: bool = (snap == null or snap.snap_type == SnapResult.SnapType.NONE)
			var b_pos: Vector3 = fallback_pos
			var b_off: bool = false
			if b_node != null:
				if is_free_snap and b_dist <= 0.75:
					b_pos = b_node.anchor_pos
					b_off = false
				else:
					b_off = Geom2D.xz(fallback_pos).distance_to(Geom2D.xz(b_node.anchor_pos)) > 0.25
					if not b_off:
						b_pos = b_node.anchor_pos
			return {
				"node_id": b_nid,
				"pos": b_pos,
				"offset_attached": b_off,
				"did_split": b_did_split,
				"split_info": bres,
				"orig_seg_id": b_seg_id,
				"via": "BODY_SPLIT" if b_did_split else "BODY_END"
			}

	# 5. Open ground -> create standalone node
	var nid: String = graph.ensure_node_at(fallback_pos)
	return {"node_id": nid, "pos": fallback_pos, "offset_attached": false, "did_split": false, "via": "NEW_NODE"}

func _handle_left_click(pt: Vector3) -> void:
	var clean_pt: Vector3 = Vector3(pt.x, 0.05, pt.z)
	if _draft_points.size() > 0:
		var prev: Vector3 = _draft_points[_draft_points.size() - 1]
		if prev.distance_to(clean_pt) < 1.5:
			print("[WARN] Point too close to previous point (<1.5m), ignored")
			return

	var needed: int = _required_clicks_for_mode()
	var is_final_click: bool = (_draft_points.size() + 1 >= needed)

	# Validate candidate final curve before mutating _graph or clearing _draft_points.
	if is_final_click and _restrictions_enabled:
		var cand_pts: Array[Vector3] = []
		for dp in _draft_points:
			cand_pts.append(dp)
		cand_pts.append(clean_pt)
		var check_res: Dictionary = _evaluate_build_candidate(cand_pts, _current_snap)
		if not bool(check_res.get("ok", true)):
			_preview_validation = check_res
			print("[VALIDATOR] Blocked: ", str(check_res.get("code", "")), " — ", str(check_res.get("reason", "")))
			_sync_tool_buttons()
			return

	if _draft_points.is_empty():
		_first_point_guided = false
		_first_point_guide_dir = Vector3.ZERO
		_draft_start_snap = _current_snap
		if _current_snap.snap_type == SnapResult.SnapType.GUIDELINE:
			var g_vec: Vector3 = _current_snap.guide_end - _current_snap.guide_start
			g_vec.y = 0.0
			if g_vec.length_squared() > 0.0001:
				_first_point_guided = true
				_first_point_guide_dir = g_vec.normalized()
				print("[GUIDE1] Captured guideline dir for 2nd point: ", _first_point_guide_dir)

	_draft_points.append(clean_pt)
	print("[BUILD] Point ", _draft_points.size(), "/", needed, " set @ ", clean_pt)

	if _draft_points.size() == 2 and placement_mode == BezierPlacement.PlacementMode.S_CURVE:
		print("[PREVIEW] Now showing SIMPLE CURVE until 3rd click")
	elif _draft_points.size() == 3 and placement_mode == BezierPlacement.PlacementMode.S_CURVE:
		print("[PREVIEW] Now showing S-CURVE until 4th click")
	elif _draft_points.size() == 2 and placement_mode == BezierPlacement.PlacementMode.CURVE:
		print("[PREVIEW] Now showing CURVE until 3rd click")

	if _draft_points.size() < needed:
		_sync_tool_buttons()
		return

	var start_pos: Vector3 = _draft_points[0]
	var end_pos: Vector3 = _draft_points[_draft_points.size() - 1]
	if start_pos.distance_to(end_pos) < 1.5:
		print("[WARN] Segment too short (<1.5m), ignored")
		_draft_points.clear()
		_first_point_guided = false
		_draft_start_snap = null
		_invalidate_preview_cache()
		_sync_tool_buttons()
		return

	_graph.push_undo_snapshot()
	var split_history: Dictionary = {}
	var start_attach: Dictionary = _resolve_endpoint_attachment(_graph, _draft_start_snap, start_pos, split_history)
	var end_attach: Dictionary = _resolve_endpoint_attachment(_graph, _current_snap, end_pos, split_history)
	var start_id: String = str(start_attach.get("node_id", ""))
	var end_id: String = str(end_attach.get("node_id", ""))
	if start_id == end_id:
		print("[WARN] Self-loop on same node (", start_id, ") ignored")
		_graph.undo()
		_draft_points.clear()
		_first_point_guided = false
		_draft_start_snap = null
		_invalidate_preview_cache()
		_sync_tool_buttons()
		return

	for orig_key in split_history.keys():
		var srec: Dictionary = split_history.get(orig_key, {})
		print("[GRAPH] Split ", str(orig_key), " @ t=", snappedf(float(srec.get("split_t", 0.0)), 0.01),
			" -> ", str(srec.get("node_id", "")),
			" (", str(srec.get("left_seg_id", "")), " + ", str(srec.get("right_seg_id", "")), ")")

	var final_pts: Array[Vector3] = []
	for dp in _draft_points:
		final_pts.append(dp)
	final_pts[0] = start_attach.get("pos", start_pos)
	final_pts[final_pts.size() - 1] = end_attach.get("pos", end_pos)

	var rt: RoadType = RoadType.from_pattern(road_pattern, lane_width)
	var ctrl: Dictionary = BezierPlacement.build_from_click_points(final_pts, placement_mode, bend_offset)
	var p0: Vector3 = ctrl.get("p0", final_pts[0])
	var p1: Vector3 = ctrl.get("p1", final_pts[0])
	var p2: Vector3 = ctrl.get("p2", final_pts[final_pts.size() - 1])
	var p3: Vector3 = ctrl.get("p3", final_pts[final_pts.size() - 1])
	print("[BUILD COMMIT] mode=", int(placement_mode), " clicks=", final_pts, " -> p0=", p0, " p1=", p1, " p2=", p2, " p3=", p3)

	var seg: RoadSegment = _graph.add_segment_between_nodes(start_id, end_id, p0, p1, p2, p3, rt)
	if seg != null:
		var start_node: JunctionNode = _graph.nodes.get(start_id)
		var end_node: JunctionNode = _graph.nodes.get(end_id)
		var s_kind: String = start_node.kind_label() if start_node != null else "?"
		var e_kind: String = end_node.kind_label() if end_node != null else "?"
		var off_tag: String = ""
		if bool(start_attach.get("offset_attached", false)):
			off_tag += " [OFFSET_START]"
		if bool(end_attach.get("offset_attached", false)):
			off_tag += " [OFFSET_END]"
		print("[ATTACH] start=", str(start_attach.get("via", "?")), " end=", str(end_attach.get("via", "?")))
		print("[GRAPH] Created ", seg.id, " (", start_id, "[", s_kind, "] -> ", end_id, "[", e_kind, "]) len=", snappedf(seg.get_length(), 0.01), "m pattern=", rt.pattern, off_tag)
		print("[GRAPH] ", _graph.debug_summary())
		_notify_traffic_graph_changed()

	_draft_points.clear()
	_first_point_guided = false
	_draft_start_snap = null
	_last_edit_block_msg = ""
	_invalidate_preview_cache()
	_sync_tool_buttons()

func _evaluate_build_candidate(cand_pts: Array[Vector3], end_snap: SnapResult) -> Dictionary:
	var pgraph: RoadGraph = _graph.clone_for_preview()
	pgraph.defer_junction_solve = true

	var split_history: Dictionary = {}
	var start_attach: Dictionary = _resolve_endpoint_attachment(pgraph, _draft_start_snap, cand_pts[0], split_history)
	var end_attach: Dictionary = _resolve_endpoint_attachment(pgraph, end_snap, cand_pts[cand_pts.size() - 1], split_history)
	var start_id: String = str(start_attach.get("node_id", ""))
	var end_id: String = str(end_attach.get("node_id", ""))

	var eval_pts: Array[Vector3] = []
	for cp in cand_pts:
		eval_pts.append(cp)
	eval_pts[0] = start_attach.get("pos", eval_pts[0])
	eval_pts[eval_pts.size() - 1] = end_attach.get("pos", eval_pts[eval_pts.size() - 1])

	var rt: RoadType = RoadType.from_pattern(road_pattern, lane_width)
	var ctrl: Dictionary = BezierPlacement.build_from_click_points(eval_pts, placement_mode, bend_offset)
	var p0: Vector3 = ctrl.get("p0", eval_pts[0])
	var p1: Vector3 = ctrl.get("p1", eval_pts[0])
	var p2: Vector3 = ctrl.get("p2", eval_pts[eval_pts.size() - 1])
	var p3: Vector3 = ctrl.get("p3", eval_pts[eval_pts.size() - 1])

	var stage1: Dictionary = PlacementValidator.validate_draft_geometry(
		p0, p1, p2, p3, rt, start_id, end_id, _validator_cfg
	)
	if not bool(stage1.get("ok", true)):
		pgraph.defer_junction_solve = false
		return stage1

	var pseg: RoadSegment = pgraph.add_segment_between_nodes(start_id, end_id, p0, p1, p2, p3, rt)
	if pseg == null:
		pgraph.defer_junction_solve = false
		return PlacementValidator.ok_result()

	pgraph.defer_junction_solve = false
	pgraph.solve_dirty_junctions()

	var affected: Array[String] = [start_id]
	if not affected.has(end_id):
		affected.append(end_id)
	var extra_segs: Array[String] = []
	for orig_key in split_history.keys():
		var rec: Dictionary = split_history.get(orig_key, {})
		for child_key in ["left_seg_id", "right_seg_id"]:
			var cid: String = str(rec.get(child_key, ""))
			if not cid.is_empty() and pgraph.segments.has(cid) and not extra_segs.has(cid):
				extra_segs.append(cid)
		for nkey in ["node_id", "start_node_id", "end_node_id"]:
			var nid: String = str(rec.get(nkey, ""))
			if not nid.is_empty() and not affected.has(nid):
				affected.append(nid)
	for rnid in JunctionSolver.expand_region(affected, pgraph):
		if not affected.has(rnid):
			affected.append(rnid)

	return PlacementValidator.validate_preview_placement(
		pgraph, pseg.id, affected, extra_segs, _validator_cfg, _graph
	)

func _get_node_polys(node: JunctionNode) -> Array[PackedVector2Array]:
	if node == null:
		return []
	if not node.boundary_polys.is_empty():
		return node.boundary_polys
	if node.boundary_poly.size() >= 3:
		return [node.boundary_poly]
	return []

func _consume_text_focus_if_needed(event: InputEvent) -> bool:
	var vp: Viewport = get_viewport()
	if vp == null:
		return false
	var focus_owner: Control = vp.gui_get_focus_owner()
	if focus_owner == null or not (focus_owner is LineEdit or focus_owner is TextEdit):
		return false

	# Left- or right-clicking the 3D map leaves the active text box cleanly
	# without accidentally building a road or toggling something on the map.
	if event is InputEventMouseButton:
		var mb: InputEventMouseButton = event
		if mb.pressed and (mb.button_index == MOUSE_BUTTON_LEFT or mb.button_index == MOUSE_BUTTON_RIGHT):
			focus_owner.release_focus()
			vp.set_input_as_handled()
			return true
		return false

	# While typing, block sandbox key shortcuts (and let Escape leave the field).
	if event is InputEventKey:
		var k_event: InputEventKey = event
		if k_event.pressed and not k_event.echo and k_event.keycode == KEY_ESCAPE:
			focus_owner.release_focus()
			vp.set_input_as_handled()
		return true

	return false

func _unhandled_input(event: InputEvent) -> void:
	if _consume_text_focus_if_needed(event):
		return
	if event is InputEventKey and event.pressed and not event.echo:
		var k_event: InputEventKey = event
		if k_event.ctrl_pressed and k_event.keycode == KEY_Z:
			if k_event.shift_pressed:
				if _graph.redo():
					_validate_edit_junction()
					_cp_clear_session()
					_sync_connector_panel()
					if _control_overlay != null:
						_control_overlay.on_graph_replaced_or_undone()
					if _rules_overlay != null:
						_rules_overlay.on_graph_replaced_or_undone()
					_notify_traffic_graph_changed()
					print("[REDO] ", _graph.debug_summary())
					_rebuild_visuals()
			elif _dragging_connector:
				_cancel_connector_drag()
				print("[CONNECTOR] Selection cancelled")
				_rebuild_visuals()
			elif _dragging_edge:
				_dragging_edge = false
				_drag_preview_delta = 0
				print("[LANE DRAG] Cancelled")
				_rebuild_visuals()
			elif _draft_points.size() > 0:
				_draft_points.pop_back()
				if _draft_points.is_empty():
					_first_point_guided = false
					_draft_start_snap = null
				_invalidate_preview_cache()
				_sync_tool_buttons()
				print("[UNDO] Removed draft point. Remaining: ", _draft_points.size())
				_rebuild_visuals()
			elif _graph.undo():
				_validate_edit_junction()
				_cp_clear_session()
				_sync_connector_panel()
				if _control_overlay != null:
					_control_overlay.on_graph_replaced_or_undone()
				if _rules_overlay != null:
					_rules_overlay.on_graph_replaced_or_undone()
				_notify_traffic_graph_changed()
				print("[UNDO] ", _graph.debug_summary())
				_rebuild_visuals()
			return
		elif k_event.ctrl_pressed and k_event.keycode == KEY_Y:
			if _graph.redo():
				_validate_edit_junction()
				_cp_clear_session()
				_sync_connector_panel()
				if _control_overlay != null:
					_control_overlay.on_graph_replaced_or_undone()
				if _rules_overlay != null:
					_rules_overlay.on_graph_replaced_or_undone()
				_notify_traffic_graph_changed()
				print("[REDO] ", _graph.debug_summary())
				_rebuild_visuals()
			return

		if not k_event.ctrl_pressed and not k_event.alt_pressed:
			match k_event.keycode:
				KEY_B:
					_set_active_tool(ActiveTool.BUILD)
					return
				KEY_L:
					_set_active_tool(ActiveTool.LANE_DRAG)
					return
				KEY_U:
					_set_active_tool(ActiveTool.UPGRADE)
					return
				KEY_V:
					_set_active_tool(ActiveTool.FLIP)
					return
				KEY_X:
					_set_active_tool(ActiveTool.DEMOLISH)
					return
				KEY_C:
					_set_active_tool(ActiveTool.CONNECTOR)
					return
				KEY_T:
					_set_active_tool(ActiveTool.SIGNALS)
					return
				KEY_G:
					_set_active_tool(ActiveTool.RULES)
					return
				KEY_J:
					_show_junction_debug = not _show_junction_debug
					print("[DEBUG] Junction overlay=", _show_junction_debug)
					_rebuild_visuals()
					return
				KEY_1:
					placement_mode = BezierPlacement.PlacementMode.STRAIGHT
					_draft_points.clear()
					_first_point_guided = false
					_draft_start_snap = null
					_invalidate_preview_cache()
					_sync_tool_buttons()
					print("[MODE] STRAIGHT (2 clicks: Start -> End)")
					_rebuild_visuals()
				KEY_2:
					placement_mode = BezierPlacement.PlacementMode.CURVE
					_draft_points.clear()
					_first_point_guided = false
					_draft_start_snap = null
					_invalidate_preview_cache()
					_sync_tool_buttons()
					print("[MODE] CURVE (3 clicks: Start -> Bend -> End)")
					_rebuild_visuals()
				KEY_3:
					placement_mode = BezierPlacement.PlacementMode.S_CURVE
					_draft_points.clear()
					_first_point_guided = false
					_draft_start_snap = null
					_invalidate_preview_cache()
					_sync_tool_buttons()
					print("[MODE] S-CURVE (4 clicks: Start -> Bend1 -> Bend2 -> End)")
					_rebuild_visuals()
				KEY_P:
					print("[GRAPH] ", _graph.debug_summary())
				KEY_TAB:
					_log_snap_status()
				KEY_SPACE:
					var fo: Control = get_viewport().gui_get_focus_owner()
					if fo is LineEdit or fo is TextEdit:
						return
					if fo is BaseButton:
						fo.release_focus()
					_on_traffic_play_toggled()
					get_viewport().set_input_as_handled()
					return

	if event is InputEventMouseMotion:
		var m_event: InputEventMouseMotion = event
		var hit: Dictionary = _raycast_ground(m_event.position)
		if bool(hit.get("valid", false)):
			var hit_pos: Vector3 = hit.get("pos", Vector3.ZERO)
			if _active_tool == ActiveTool.BUILD:
				var count: int = _draft_points.size()
				var has_prev: bool = count > 0
				var prev_pt: Vector3 = _draft_points[count - 1] if has_prev else Vector3.ZERO
				var has_prev_dir: bool = count >= 2
				var prev_dir: Vector3 = (_draft_points[count - 1] - _draft_points[count - 2]) if has_prev_dir else Vector3.ZERO
				var use_guide1: bool = (count == 1) and _first_point_guided
				_current_snap = SnapResolver.resolve(
					hit_pos, _snap_config, _graph.get_snap_nodes(), _graph.get_snap_segments(),
					has_prev, prev_pt, has_prev_dir, prev_dir,
					use_guide1, _first_point_guide_dir
				)
				_refine_lane_block_snap(_current_snap, hit_pos)
				if _current_snap.label != _last_logged_snap:
					_last_logged_snap = _current_snap.label
					print("[SNAP] ", _current_snap.label, " @ ", _current_snap.position)
				_rebuild_visuals()
			elif _active_tool == ActiveTool.LANE_DRAG:
				_snap_align_valid = false
				if _dragging_edge:
					_update_edge_drag_preview(hit_pos)
				else:
					_hover_edge = _pick_nearest_edge(hit_pos, 2.8)
					_hover_seg_id = str(_hover_edge.get("seg_id", ""))
				_rebuild_visuals()
			elif _active_tool == ActiveTool.CONNECTOR:
				_snap_align_valid = false
				if _update_connector_hover_or_drag(hit_pos):
					_rebuild_visuals()
			elif _active_tool == ActiveTool.SIGNALS:
				_snap_align_valid = false
				if _control_overlay != null:
					_control_overlay.handle_mouse_motion(hit_pos)
			elif _active_tool == ActiveTool.RULES:
				_snap_align_valid = false
				if _rules_overlay != null:
					_rules_overlay.handle_mouse_motion(hit_pos)
			else:
				_snap_align_valid = false
				var picked: Dictionary = _pick_nearest_segment(hit_pos)
				_hover_seg_id = str(picked.get("seg_id", ""))
				_rebuild_visuals()

	elif event is InputEventMouseButton:
		var b_event: InputEventMouseButton = event
		if b_event.pressed and b_event.button_index == MOUSE_BUTTON_LEFT:
			var hit: Dictionary = _raycast_ground(b_event.position)
			if bool(hit.get("valid", false)):
				var hit_pos: Vector3 = hit.get("pos", Vector3.ZERO)
				if _active_tool == ActiveTool.BUILD:
					if b_event.double_click:
						print("[BUILD CLICK] Ignored OS double_click")
						return
					var now_ms: int = Time.get_ticks_msec()
					var dt_ms: int = now_ms - _last_build_click_ms
					if dt_ms < 250:
						print("[BUILD CLICK] Ignored rapid click dt_ms=", dt_ms)
						return
					_last_build_click_ms = now_ms

					var count: int = _draft_points.size()
					var has_prev: bool = count > 0
					var prev_pt: Vector3 = _draft_points[count - 1] if has_prev else Vector3.ZERO
					var has_prev_dir: bool = count >= 2
					var prev_dir: Vector3 = (_draft_points[count - 1] - _draft_points[count - 2]) if has_prev_dir else Vector3.ZERO
					var use_guide1: bool = (count == 1) and _first_point_guided
					_current_snap = SnapResolver.resolve(
						hit_pos, _snap_config, _graph.get_snap_nodes(), _graph.get_snap_segments(),
						has_prev, prev_pt, has_prev_dir, prev_dir,
						use_guide1, _first_point_guide_dir
					)
					_refine_lane_block_snap(_current_snap, hit_pos)
					print("[BUILD CLICK] dt_ms=", dt_ms, " mode=", int(placement_mode), " draft_before=", _draft_points.size(), " snap=", _current_snap.label, " pos=", _current_snap.position)
					_handle_left_click(_current_snap.position)
				elif _active_tool == ActiveTool.CONNECTOR:
					_handle_connector_left_press(hit_pos)
				elif _active_tool == ActiveTool.SIGNALS:
					if _control_overlay != null:
						_control_overlay.handle_left_click(hit_pos)
				elif _active_tool == ActiveTool.RULES:
					if _rules_overlay != null:
						_rules_overlay.handle_left_click(hit_pos)
				else:
					_handle_tool_left_click(hit_pos)
				_rebuild_visuals()

		elif not b_event.pressed and b_event.button_index == MOUSE_BUTTON_LEFT:
			if _active_tool == ActiveTool.LANE_DRAG and _dragging_edge:
				if _drag_preview_delta != 0:
					var drag_ok: bool = true
					if _restrictions_enabled:
						var drag_check: Dictionary = _validate_lane_drag_preview(
							_drag_seg_id, _drag_edge_side, _drag_preview_delta
						)
						if not bool(drag_check.get("ok", true)):
							drag_ok = false
							_last_edit_block_msg = "[BLOCKED] " + str(drag_check.get("reason", "Lane drag blocked"))
							print("[VALIDATOR] LaneDrag blocked (", str(drag_check.get("code", "")), "): ", str(drag_check.get("reason", "")))
					if drag_ok:
						_last_edit_block_msg = ""
						_graph.push_undo_snapshot()
						var res: Dictionary = RoadEditOps.drag_edge_lanes(
							_graph, _drag_seg_id, _drag_edge_side, _drag_preview_delta
						)
						var seg_after: RoadSegment = _graph.segments.get(_drag_seg_id)
						var new_pat: String = seg_after.road_type.pattern if (seg_after != null and seg_after.road_type != null) else "?"
						print("[LANE DRAG] Committed ", _drag_seg_id, " ok=", bool(res.get("ok", false)),
							" actual_delta=", int(res.get("actual_delta", 0)),
							" pattern=", new_pat, " | ", _graph.debug_summary())
						_notify_traffic_graph_changed()
				else:
					print("[LANE DRAG] No lane change (delta=0)")
				_dragging_edge = false
				_drag_preview_delta = 0
				_sync_tool_buttons()
				_rebuild_visuals()

		elif b_event.pressed and b_event.button_index == MOUSE_BUTTON_RIGHT:
			if _active_tool == ActiveTool.SIGNALS:
				if _control_overlay != null:
					_control_overlay.handle_right_click()
				_rebuild_visuals()
			elif _active_tool == ActiveTool.RULES:
				if _rules_overlay != null:
					_rules_overlay.handle_right_click()
				_rebuild_visuals()
			elif _active_tool == ActiveTool.CONNECTOR:
				if _dragging_connector:
					_cancel_connector_drag()
					print("[CONNECTOR] Drag cancelled")
				elif not _edit_junction_id.is_empty():
					_edit_junction_id = ""
					_hover_lane_node.clear()
					_hover_connector.clear()
					_sync_connector_panel()
					print("[CONNECTOR] Deselected junction")
				_rebuild_visuals()
			elif _active_tool == ActiveTool.LANE_DRAG and _dragging_edge:
				_dragging_edge = false
				_drag_preview_delta = 0
				print("[LANE DRAG] Cancelled")
				_rebuild_visuals()
			elif _active_tool == ActiveTool.BUILD and _draft_points.size() > 0:
				if _draft_points.size() == 1 or placement_mode == BezierPlacement.PlacementMode.STRAIGHT:
					_draft_points.clear()
					_first_point_guided = false
					_draft_start_snap = null
					print("[BUILD] Cancelled active placement")
				else:
					_draft_points.pop_back()
					if _draft_points.is_empty():
						_first_point_guided = false
						_draft_start_snap = null
					print("[BUILD] Stepped back one point. Remaining draft points: ", _draft_points.size())
				_invalidate_preview_cache()
				_sync_tool_buttons()
				_rebuild_visuals()
					
func _refresh_live_preview() -> void:
	if _active_tool != ActiveTool.BUILD or _draft_points.is_empty():
		_invalidate_preview_cache()
		return

	var cursor_pt: Vector3 = Vector3(_current_snap.position.x, 0.05, _current_snap.position.z)
	if _draft_points[0].distance_to(cursor_pt) < 1.0:
		_invalidate_preview_cache()
		return

	var key_parts: Array[String] = [
		str(int(placement_mode)),
		road_pattern,
		str(_restrictions_enabled),
		str(_graph.nodes.size()),
		str(_graph.segments.size()),
		str(_draft_points.size()),
		"%.2f,%.2f" % [cursor_pt.x, cursor_pt.z],
		_current_snap.label
	]
	for dp in _draft_points:
		key_parts.append("%.2f,%.2f" % [dp.x, dp.z])
	var cache_key: String = "|".join(key_parts)
	if cache_key == _preview_cache_key and (_preview_graph != null or _is_preview_blocked()):
		return

	_preview_cache_key = cache_key
	_preview_affected_nodes.clear()
	_preview_seg_id = ""
	_preview_replaced_segs.clear()
	_preview_extra_segs.clear()
	_preview_validation = PlacementValidator.ok_result()

	var pgraph: RoadGraph = _graph.clone_for_preview()
	pgraph.defer_junction_solve = true

	var preview_pts: Array[Vector3] = []
	for dp in _draft_points:
		preview_pts.append(dp)
	preview_pts.append(cursor_pt)

	var split_history: Dictionary = {}
	var start_attach: Dictionary = _resolve_endpoint_attachment(pgraph, _draft_start_snap, preview_pts[0], split_history)
	var end_attach: Dictionary = _resolve_endpoint_attachment(pgraph, _current_snap, cursor_pt, split_history)
	var start_id: String = str(start_attach.get("node_id", ""))
	var end_id: String = str(end_attach.get("node_id", ""))

	preview_pts[0] = start_attach.get("pos", preview_pts[0])
	preview_pts[preview_pts.size() - 1] = end_attach.get("pos", cursor_pt)

	var rt: RoadType = RoadType.from_pattern(road_pattern, lane_width)
	var ctrl: Dictionary = BezierPlacement.build_from_click_points(preview_pts, placement_mode, bend_offset)
	var p0: Vector3 = ctrl.get("p0", preview_pts[0])
	var p1: Vector3 = ctrl.get("p1", preview_pts[0])
	var p2: Vector3 = ctrl.get("p2", preview_pts[preview_pts.size() - 1])
	var p3: Vector3 = ctrl.get("p3", preview_pts[preview_pts.size() - 1])

	if start_id.is_empty() or end_id.is_empty() or start_id == end_id:
		pgraph.defer_junction_solve = false
		_preview_graph = null
		if _restrictions_enabled and not start_id.is_empty() and start_id == end_id:
			_preview_validation = PlacementValidator.validate_draft_geometry(
				p0, p1, p2, p3, rt, start_id, end_id, _validator_cfg
			)
		return

	# Stage 1: fast geometry/curvature/self-intersection check before running JunctionSolver.
	if _restrictions_enabled:
		var stage1: Dictionary = PlacementValidator.validate_draft_geometry(
			p0, p1, p2, p3, rt, start_id, end_id, _validator_cfg
		)
		if not bool(stage1.get("ok", true)):
			pgraph.defer_junction_solve = false
			_preview_graph = null
			_preview_validation = stage1
			return

	var pseg: RoadSegment = pgraph.add_segment_between_nodes(start_id, end_id, p0, p1, p2, p3, rt)
	if pseg == null:
		pgraph.defer_junction_solve = false
		_preview_graph = null
		return

	pgraph.defer_junction_solve = false
	pgraph.solve_dirty_junctions()

	_preview_graph = pgraph
	_preview_seg_id = pseg.id
	_preview_affected_nodes.append(start_id)
	if not _preview_affected_nodes.has(end_id):
		_preview_affected_nodes.append(end_id)

	for orig_key in split_history.keys():
		var orig_id: String = str(orig_key)
		if _graph.segments.has(orig_id) and not _preview_replaced_segs.has(orig_id):
			_preview_replaced_segs.append(orig_id)
		var rec: Dictionary = split_history.get(orig_key, {})
		for child_key in ["left_seg_id", "right_seg_id"]:
			var cid: String = str(rec.get(child_key, ""))
			if not cid.is_empty() and pgraph.segments.has(cid) and not _preview_extra_segs.has(cid):
				_preview_extra_segs.append(cid)
		for nkey in ["node_id", "start_node_id", "end_node_id"]:
			var nid: String = str(rec.get(nkey, ""))
			if not nid.is_empty() and not _preview_affected_nodes.has(nid):
				_preview_affected_nodes.append(nid)

	for rnid in JunctionSolver.expand_region(_preview_affected_nodes, pgraph):
		if not _preview_affected_nodes.has(rnid):
			_preview_affected_nodes.append(rnid)

	# Stage 2: post-solve checks (10m dead zone, sharp angles, junction & road overlaps).
	if _restrictions_enabled:
		_preview_validation = PlacementValidator.validate_preview_placement(
			pgraph, pseg.id, _preview_affected_nodes, _preview_extra_segs, _validator_cfg, _graph
		)
				
				
func _rebuild_visuals() -> void:
	_refresh_live_preview()
	_hover_junction_id = _find_junction_containing_point(_graph, _current_snap.position) if _active_tool == ActiveTool.BUILD else ""

	var has_live_preview: bool = (_active_tool == ActiveTool.BUILD and _preview_graph != null and not _preview_seg_id.is_empty())

	_line_mesh.clear_surfaces()
	_line_mesh.surface_begin(Mesh.PRIMITIVE_LINES)

	var grid_col := Color(0.20, 0.23, 0.28, 1.0)
	for i in range(-50, 55, 5):
		var fi: float = float(i)
		_add_line(Vector3(fi, 0.01, -50.0), Vector3(fi, 0.01, 50.0), grid_col)
		_add_line(Vector3(-50.0, 0.01, fi), Vector3(50.0, 0.01, fi), grid_col)

	for n_item in _graph.nodes.values():
		var n: JunctionNode = n_item
		var ncol: Color = Color(0.2, 1.0, 0.45, 1.0)
		if n.kind == JunctionNode.NodeKind.JUNCTION:
			ncol = Color(1.0, 0.9, 0.2, 1.0)
		elif n.kind == JunctionNode.NodeKind.TRANSITION:
			ncol = Color(1.0, 0.55, 0.2, 1.0)
		_add_cross(n.anchor_pos, 0.9, ncol)

		if not (has_live_preview and _preview_affected_nodes.has(n.id)):
			if _show_junction_debug and (n.kind == JunctionNode.NodeKind.JUNCTION or n.kind == JunctionNode.NodeKind.TRANSITION):
				_draw_junction_debug_overlay(n)
			if n.id == _hover_junction_id and n.boundary_poly.size() >= 3:
				for hp in _get_node_polys(n):
					for hi in range(hp.size()):
						_add_line(Geom2D.to_v3(hp[hi], 0.11), Geom2D.to_v3(hp[(hi + 1) % hp.size()], 0.11), Color(0.25, 1.0, 0.72, 1.0))
			elif _active_tool == ActiveTool.CONNECTOR and n.id == _hover_conn_junction_id and n.id != _edit_junction_id:
				for cp in _get_node_polys(n):
					for ci in range(cp.size()):
						_add_line(Geom2D.to_v3(cp[ci], 0.11), Geom2D.to_v3(cp[(ci + 1) % cp.size()], 0.11), Color(0.35, 0.85, 1.0, 1.0))

	for s_item in _graph.segments.values():
		var seg: RoadSegment = s_item
		if has_live_preview and _preview_replaced_segs.has(seg.id):
			continue
		var draw_seg: RoadSegment = seg
		if has_live_preview and _preview_graph.segments.has(seg.id):
			draw_seg = _preview_graph.segments.get(seg.id)
		var is_hovered: bool = (seg.id == _hover_seg_id) and (_active_tool != ActiveTool.BUILD) and (_active_tool != ActiveTool.LANE_DRAG) and (_active_tool != ActiveTool.CONNECTOR) and (_active_tool != ActiveTool.SIGNALS) and (_active_tool != ActiveTool.RULES)
		_draw_road_segment(draw_seg, is_hovered)
		_draw_no_lane_change_dividers(draw_seg)

	if has_live_preview:
		for esid in _preview_extra_segs:
			var eseg: RoadSegment = _preview_graph.segments.get(esid)
			if eseg != null:
				_draw_road_segment(eseg, false)
				_draw_no_lane_change_dividers(eseg)

	if _active_tool == ActiveTool.LANE_DRAG and _dragging_edge:
		var dseg: RoadSegment = _graph.segments.get(_drag_seg_id)
		if dseg != null and dseg.road_type != null:
			var half_w: float = dseg.road_type.total_width * 0.5
			var sign_side: float = 1.0 if _drag_edge_side == RoadEditOps.EdgeSide.RIGHT else -1.0
			var preview_offset: float = (half_w + float(_drag_preview_delta) * _drag_template_width) * sign_side
			var prev_pts: PackedVector3Array = BezierPlacement.offset_curve_points_range(
				dseg.p0, dseg.p1, dseg.p2, dseg.p3, preview_offset, dseg.t_cut_start, dseg.t_cut_end, 28
			)
			var pcol: Color = Color(1.0, 1.0, 1.0, 1.0)
			if _drag_preview_delta > 0:
				pcol = Color(0.2, 1.0, 0.35, 1.0)
			elif _drag_preview_delta < 0:
				pcol = Color(1.0, 0.3, 0.2, 1.0)
			for i in range(28):
				_add_line(prev_pts[i], prev_pts[i + 1], pcol)

	if _active_tool == ActiveTool.BUILD:
		var blocked: bool = _is_preview_blocked()
		var err_col := Color(1.0, 0.22, 0.22, 1.0)
		var err_edge_col := Color(1.0, 0.38, 0.38, 1.0)

		if has_live_preview:
			for pnid in _preview_affected_nodes:
				var pnode: JunctionNode = _preview_graph.nodes.get(pnid)
				if pnode != null and not pnode.is_compound_secondary() and pnode.boundary_poly.size() >= 3:
					var poutline: Color = err_col if (blocked or pnode.is_degenerate) else Color(0.3, 1.0, 0.78, 1.0)
					for pp in _get_node_polys(pnode):
						for pi in range(pp.size()):
							_add_line(Geom2D.to_v3(pp[pi], 0.1), Geom2D.to_v3(pp[(pi + 1) % pp.size()], 0.1), poutline)

			var pseg: RoadSegment = _preview_graph.segments.get(_preview_seg_id)
			if pseg != null and pseg.road_type != null and not pseg.is_swallowed_by_junction and pseg.t_cut_end > pseg.t_cut_start + 0.001:
				var phw: float = pseg.road_type.total_width * 0.5
				var pcenter: PackedVector3Array = Bezier4.sample_points_range(pseg.p0, pseg.p1, pseg.p2, pseg.p3, pseg.t_cut_start, pseg.t_cut_end, 28)
				var pleft: PackedVector3Array = BezierPlacement.offset_curve_points_range(pseg.p0, pseg.p1, pseg.p2, pseg.p3, -phw, pseg.t_cut_start, pseg.t_cut_end, 28)
				var pright: PackedVector3Array = BezierPlacement.offset_curve_points_range(pseg.p0, pseg.p1, pseg.p2, pseg.p3, phw, pseg.t_cut_start, pseg.t_cut_end, 28)
				var c_col: Color = err_col if blocked else Color(0.4, 1.0, 0.75, 1.0)
				var e_col: Color = err_edge_col if blocked else Color(0.55, 1.0, 0.85, 1.0)
				for i in range(28):
					_add_line(pcenter[i], pcenter[i + 1], c_col)
					_add_line(pleft[i], pleft[i + 1], e_col)
					_add_line(pright[i], pright[i + 1], e_col)
				for l in pseg.road_type.lanes:
					if not l.is_drivable():
						_draw_non_drivable_strip(
							pseg.p0, pseg.p1, pseg.p2, pseg.p3,
							pseg.t_cut_start, pseg.t_cut_end, l, 28,
							err_col if blocked else Color(0.0, 0.0, 0.0, 0.0)
						)
						continue
					var plpts: PackedVector3Array = BezierPlacement.offset_curve_points_range(pseg.p0, pseg.p1, pseg.p2, pseg.p3, l.lateral_offset, pseg.t_cut_start, pseg.t_cut_end, 28)
					var plcol: Color = err_col if blocked else (Color(0.20, 0.86, 1.0, 1.0) if l.direction == LaneDef.Direction.FORWARD else Color(1.0, 0.42, 0.22, 1.0))
					for i in range(28):
						_add_line(plpts[i], plpts[i + 1], plcol)
			for dp in _draft_points:
				_add_cross(dp, 0.8, err_col if blocked else Color(0.2, 1.0, 0.4, 1.0))
		elif _draft_points.size() > 0:
			var preview_pts: Array[Vector3] = []
			for dp in _draft_points:
				preview_pts.append(dp)
			var cursor_pt: Vector3 = Vector3(_current_snap.position.x, 0.05, _current_snap.position.z)
			preview_pts.append(cursor_pt)
			var ctrl: Dictionary = BezierPlacement.build_from_click_points(preview_pts, placement_mode, bend_offset)
			var p0_d: Vector3 = ctrl.get("p0", _draft_points[0])
			var p1_d: Vector3 = ctrl.get("p1", _draft_points[0])
			var p2_d: Vector3 = ctrl.get("p2", cursor_pt)
			var p3_d: Vector3 = ctrl.get("p3", cursor_pt)
			var ppts: PackedVector3Array = Bezier4.sample_points(p0_d, p1_d, p2_d, p3_d, 28)
			var line_c: Color = err_col if blocked else Color(0.4, 1.0, 0.75, 1.0)
			for i in range(28):
				_add_line(ppts[i], ppts[i + 1], line_c)
			if blocked:
				var rt_d: RoadType = RoadType.from_pattern(road_pattern, lane_width)
				var hw_d: float = rt_d.total_width * 0.5
				var l_d: PackedVector3Array = BezierPlacement.offset_curve_points_range(p0_d, p1_d, p2_d, p3_d, -hw_d, 0.0, 1.0, 28)
				var r_d: PackedVector3Array = BezierPlacement.offset_curve_points_range(p0_d, p1_d, p2_d, p3_d, hw_d, 0.0, 1.0, 28)
				for i in range(28):
					_add_line(l_d[i], l_d[i + 1], err_edge_col)
					_add_line(r_d[i], r_d[i + 1], err_edge_col)
			for dp in _draft_points:
				_add_cross(dp, 0.8, err_col if blocked else Color(0.2, 1.0, 0.4, 1.0))

		if blocked:
			var err_pos: Vector3 = _preview_validation.get("world_pos", _current_snap.position) as Vector3
			_add_error_marker(err_pos, 1.6, err_col)
		_sync_tool_buttons()

	_line_mesh.surface_end()
	_rebuild_junction_polygons()
	
	
# --- Phase 4B: Live Lane-Connector Editor ---

static func _eval_cubic_2d(p0: Vector2, p1: Vector2, p2: Vector2, p3: Vector2, t: float) -> Vector2:
	var u: float = 1.0 - t
	return (u * u * u) * p0 + (3.0 * u * u * t) * p1 + (3.0 * u * t * t) * p2 + (t * t * t) * p3

func _cancel_connector_drag() -> void:
	_dragging_connector = false
	_drag_src_node.clear()
	_drag_snap_dst_node.clear()

func _validate_edit_junction() -> void:
	if _edit_junction_id.is_empty():
		return
	var node: JunctionNode = _graph.nodes.get(_edit_junction_id)
	if node != null and node.is_compound_secondary() and not node.compound_host_id.is_empty():
		_edit_junction_id = node.compound_host_id
		node = _graph.nodes.get(_edit_junction_id)
		_cancel_connector_drag()
	var is_editable: bool = (
		node != null
		and not node.is_swallowed_by_junction
		and not node.is_compound_secondary()
		and (
			node.kind == JunctionNode.NodeKind.JUNCTION
			or node.kind == JunctionNode.NodeKind.TRANSITION
			or (node.kind == JunctionNode.NodeKind.ENDPOINT and not node.all_lane_connections.is_empty())
		)
	)
	if not is_editable:
		_edit_junction_id = ""
		_cancel_connector_drag()
	_hover_lane_node.clear()
	_hover_connector.clear()

func _on_conn_reset_pressed() -> void:
	if _edit_junction_id.is_empty():
		return
	var node: JunctionNode = _graph.nodes.get(_edit_junction_id)
	if node == null or not node.has_manual_overrides:
		return
	_graph.push_undo_snapshot()
	node.reset_to_default_connections()
	JunctionSolver.solve_junction(node, _graph)
	_hover_connector.clear()
	_sync_connector_panel()
	_notify_traffic_graph_changed()
	print("[CONNECTOR] Reset ", node.id, " to default (", node.active_lane_connections.size(), "/", node.all_lane_connections.size(), ")")
	_rebuild_visuals()

func _on_conn_uturn_toggled(enabled: bool) -> void:
	if _edit_junction_id.is_empty():
		return
	var node: JunctionNode = _graph.nodes.get(_edit_junction_id)
	if node == null or node.allow_u_turns == enabled:
		return
	_graph.push_undo_snapshot()
	node.allow_u_turns = enabled
	JunctionSolver.solve_junction(node, _graph)
	_hover_connector.clear()
	_cancel_connector_drag()
	_sync_connector_panel()
	_notify_traffic_graph_changed()
	print("[CONNECTOR] ", node.id, " allow_u_turns => ", enabled,
		" (", node.active_lane_connections.size(), "/", node.all_lane_connections.size(), ")")
	_rebuild_visuals()

func _find_editable_junction_at(world_pos: Vector3) -> String:
	var jid: String = _find_junction_containing_point(_graph, world_pos)
	if jid.is_empty():
		return ""
	var node: JunctionNode = _graph.nodes.get(jid)
	if node == null:
		return ""
	if node.kind == JunctionNode.NodeKind.JUNCTION \
			or node.kind == JunctionNode.NodeKind.TRANSITION \
			or node.kind == JunctionNode.NodeKind.ENDPOINT:
		if not node.all_lane_connections.is_empty():
			return jid
	return ""

func _pick_junction_lane_node(
	node: JunctionNode,
	pos_2d: Vector2,
	filter_mode: int, # 0 = any, 1 = entry only, 2 = exit only
	exclude_port_id: String = "",
	hit_radius: float = 1.10
) -> Dictionary:
	if node == null:
		return {}
	var best: Dictionary = {}
	var best_d: float = hit_radius
	for pid in node.get_effective_port_ids():
		if not exclude_port_id.is_empty() and pid == exclude_port_id:
			continue
		var port: ConnectionPort = _graph.ports.get(pid)
		if port == null:
			continue
		for a_item in port.lane_anchors:
			var a_dict: Dictionary = a_item
			var is_in: bool = bool(a_dict.get("is_incoming", false))
			if filter_mode == 1 and not is_in:
				continue
			if filter_mode == 2 and is_in:
				continue
			var apos: Vector2 = a_dict.get("pos", Vector2.ZERO)
			var d: float = pos_2d.distance_to(apos)
			if d <= best_d:
				best_d = d
				best = {
					"port_id": port.id,
					"lane_index": int(a_dict.get("lane_index", 0)),
					"is_incoming": is_in,
					"pos": apos,
					"dir": a_dict.get("dir", Vector2.RIGHT)
				}
	return best

func _pick_junction_connector(node: JunctionNode, pos_2d: Vector2, max_dist: float = 0.38) -> Dictionary:
	if node == null:
		return {}
	var best_active: Dictionary = {}
	var best_active_d: float = max_dist
	var best_inactive: Dictionary = {}
	var best_inactive_d: float = max_dist

	for conn in node.all_lane_connections:
		var p0: Vector2 = conn["p0"]
		var p1: Vector2 = conn["p1"]
		var p2: Vector2 = conn["p2"]
		var p3: Vector2 = conn["p3"]

		# Fast AABB pre-reject
		var min_x: float = minf(minf(p0.x, p1.x), minf(p2.x, p3.x)) - max_dist
		var max_x: float = maxf(maxf(p0.x, p1.x), maxf(p2.x, p3.x)) + max_dist
		var min_y: float = minf(minf(p0.y, p1.y), minf(p2.y, p3.y)) - max_dist
		var max_y: float = maxf(maxf(p0.y, p1.y), maxf(p2.y, p3.y)) + max_dist
		if pos_2d.x < min_x or pos_2d.x > max_x or pos_2d.y < min_y or pos_2d.y > max_y:
			continue

		var steps: int = 16
		var prev_pt: Vector2 = p0
		var curve_d: float = INF
		for k in range(1, steps + 1):
			var cur_pt: Vector2 = _eval_cubic_2d(p0, p1, p2, p3, float(k) / float(steps))
			var ab: Vector2 = cur_pt - prev_pt
			var ab_sq: float = ab.length_squared()
			var u: float = clampf((pos_2d - prev_pt).dot(ab) / ab_sq, 0.0, 1.0) if ab_sq > 0.000001 else 0.0
			var proj: Vector2 = prev_pt + ab * u
			var d: float = pos_2d.distance_to(proj)
			if d < curve_d:
				curve_d = d
			prev_pt = cur_pt

		if curve_d <= max_dist:
			if bool(conn.get("is_active", false)):
				if curve_d < best_active_d:
					best_active_d = curve_d
					best_active = conn
			else:
				if curve_d < best_inactive_d:
					best_inactive_d = curve_d
					best_inactive = conn

	if not best_active.is_empty():
		return best_active
	return best_inactive

func _find_connection_record(
	node: JunctionNode,
	from_port_id: String,
	from_lane: int,
	to_port_id: String,
	to_lane: int
) -> Dictionary:
	if node == null:
		return {}
	for conn in node.all_lane_connections:
		if str(conn.get("from_port_id", "")) == from_port_id \
				and int(conn.get("from_lane", -1)) == from_lane \
				and str(conn.get("to_port_id", "")) == to_port_id \
				and int(conn.get("to_lane", -1)) == to_lane:
			return conn
	return {}

func _connector_hover_signature(jid: String, lane_d: Dictionary, conn_d: Dictionary) -> String:
	var l_sig: String = ""
	if not lane_d.is_empty():
		l_sig = "%s:%d:%s" % [str(lane_d.get("port_id", "")), int(lane_d.get("lane_index", -1)), str(bool(lane_d.get("is_incoming", false)))]
	var c_sig: String = ""
	if not conn_d.is_empty():
		c_sig = LaneConnectorAlgo.make_connection_key(
			str(conn_d.get("from_port_id", "")),
			int(conn_d.get("from_lane", -1)),
			str(conn_d.get("to_port_id", "")),
			int(conn_d.get("to_lane", -1))
		)
	return "%s|%s|%s" % [jid, l_sig, c_sig]

func _update_connector_hover_or_drag(hit_pos: Vector3) -> bool:
	var cur_2d: Vector2 = Geom2D.xz(hit_pos)
	var edit_node: JunctionNode = _graph.nodes.get(_edit_junction_id) if not _edit_junction_id.is_empty() else null

	if _dragging_connector:
		if edit_node == null:
			_cancel_connector_drag()
			return true
		_drag_cursor_2d = cur_2d
		var src_pid: String = str(_drag_src_node.get("port_id", ""))
		var src_lane: int = int(_drag_src_node.get("lane_index", -1))
		_drag_snap_dst_node = _pick_valid_exit_lane_node(edit_node, cur_2d, src_pid, src_lane, 1.15)
		return true

	var prev_sig: String = _connector_hover_signature(_hover_conn_junction_id, _hover_lane_node, _hover_connector)
	var new_jid: String = _find_editable_junction_at(hit_pos)
	var new_lane: Dictionary = {}
	var new_conn: Dictionary = {}

	if edit_node != null:
		new_lane = _pick_junction_lane_node(edit_node, cur_2d, 0, "", 1.10)
		if new_lane.is_empty():
			new_conn = _pick_junction_connector(edit_node, cur_2d, 0.38)

	_hover_conn_junction_id = new_jid
	_hover_lane_node = new_lane
	_hover_connector = new_conn

	var new_sig: String = _connector_hover_signature(_hover_conn_junction_id, _hover_lane_node, _hover_connector)
	return prev_sig != new_sig

func _handle_connector_left_press(hit_pos: Vector3) -> void:
	var cur_2d: Vector2 = Geom2D.xz(hit_pos)
	var edit_node: JunctionNode = _graph.nodes.get(_edit_junction_id) if not _edit_junction_id.is_empty() else null

	# While an Entry node is selected: click valid Exit (including legal U-turn) to commit,
	# same Entry to cancel, or another Entry to switch source.
	if _dragging_connector:
		if edit_node == null:
			_cancel_connector_drag()
			return

		var src_pid: String = str(_drag_src_node.get("port_id", ""))
		var src_lane: int = int(_drag_src_node.get("lane_index", -1))

		# 1. Valid Exit ring (cross-port OR legal same-port U-turn) -> toggle connector & finish action
		var dst_hit: Dictionary = _pick_valid_exit_lane_node(edit_node, cur_2d, src_pid, src_lane, 1.15)
		if not dst_hit.is_empty():
			_toggle_junction_connection(
				edit_node,
				src_pid,
				src_lane,
				str(dst_hit.get("port_id", "")),
				int(dst_hit.get("lane_index", 0))
			)
			_cancel_connector_drag()
			_update_connector_hover_or_drag(hit_pos)
			return

		# 2. Entry circle -> cancel if same Entry, switch source if different Entry
		var switch_entry: Dictionary = _pick_junction_lane_node(edit_node, cur_2d, 1, "", 1.10)
		if not switch_entry.is_empty():
			var is_same: bool = (
				str(switch_entry.get("port_id", "")) == src_pid
				and int(switch_entry.get("lane_index", -1)) == src_lane
			)
			if is_same:
				_cancel_connector_drag()
				_update_connector_hover_or_drag(hit_pos)
				print("[CONNECTOR] Selection cancelled")
			else:
				_drag_src_node = switch_entry
				_drag_cursor_2d = cur_2d
				_drag_snap_dst_node.clear()
				_hover_lane_node = switch_entry
				_hover_connector.clear()
			return

		# Ignore stray clicks (empty ground, curves, invalid exits); right-click cancels
		return

	if edit_node != null:
		# 1. Entry circle hit -> begin strictly Entry -> Exit selection
		var entry_hit: Dictionary = _pick_junction_lane_node(edit_node, cur_2d, 1, "", 1.10)
		if not entry_hit.is_empty():
			_dragging_connector = true
			_drag_src_node = entry_hit
			_drag_cursor_2d = cur_2d
			_drag_snap_dst_node.clear()
			_hover_lane_node = entry_hit
			_hover_connector.clear()
			return

		# 2. Exit ring hit -> do not start selection (strictly Entry -> Exit) or misfire on curve underneath
		var exit_hit: Dictionary = _pick_junction_lane_node(edit_node, cur_2d, 2, "", 1.10)
		if not exit_hit.is_empty():
			return

		# 3. Direct click on a connector curve -> toggle ON/OFF
		var conn_hit: Dictionary = _pick_junction_connector(edit_node, cur_2d, 0.38)
		if not conn_hit.is_empty():
			_toggle_junction_connection(
				edit_node,
				str(conn_hit["from_port_id"]),
				int(conn_hit["from_lane"]),
				str(conn_hit["to_port_id"]),
				int(conn_hit["to_lane"])
			)
			_hover_connector = _pick_junction_connector(edit_node, cur_2d, 0.38)
			return

	# 4. Select (or switch to) another editable junction, or deselect on empty ground
	var hit_jid: String = _find_editable_junction_at(hit_pos)
	if hit_jid != _edit_junction_id:
		_edit_junction_id = hit_jid
		_hover_lane_node.clear()
		_hover_connector.clear()
		_cancel_connector_drag()
		_sync_connector_panel()
		if _edit_junction_id.is_empty():
			print("[CONNECTOR] Deselected junction")
		else:
			print("[CONNECTOR] Editing ", _edit_junction_id)

func _toggle_junction_connection(
	node: JunctionNode,
	from_port_id: String,
	from_lane: int,
	to_port_id: String,
	to_lane: int
) -> void:
	if node == null:
		return
	_graph.push_undo_snapshot()
	var now_active: bool = node.toggle_manual_lane_connection(from_port_id, from_lane, to_port_id, to_lane)
	JunctionSolver.solve_junction(node, _graph)
	_hover_connector.clear()
	_sync_connector_panel()
	_notify_traffic_graph_changed()
	print("[CONNECTOR] ", node.id, " ", from_port_id, ":L", from_lane, " -> ", to_port_id, ":L", to_lane,
		" => ", ("ACTIVE" if now_active else "INACTIVE"),
		" (", node.active_lane_connections.size(), "/", node.all_lane_connections.size(), ")")

func _append_ribbon_strip_tris(
	tri_verts: Array[Vector3],
	tri_cols: Array[Color],
	pts: PackedVector2Array,
	half_w: float,
	y: float,
	col_start: Color,
	col_end: Color,
	add_chevron: bool
) -> void:
	var n: int = pts.size()
	if n < 2:
		return
	var prev_l: Vector3 = Vector3.ZERO
	var prev_r: Vector3 = Vector3.ZERO
	var prev_col: Color = col_start

	for i in range(n):
		var t: float = float(i) / float(n - 1)
		var tan2: Vector2 = Vector2.RIGHT
		if i == 0:
			tan2 = pts[1] - pts[0]
		elif i == n - 1:
			tan2 = pts[n - 1] - pts[n - 2]
		else:
			tan2 = pts[i + 1] - pts[i - 1]
		if tan2.length_squared() < 0.000001:
			tan2 = Vector2.RIGHT
		else:
			tan2 = tan2.normalized()
		var right2: Vector2 = Geom2D.right_normal(tan2)
		var cur_l: Vector3 = Geom2D.to_v3(pts[i] - right2 * half_w, y)
		var cur_r: Vector3 = Geom2D.to_v3(pts[i] + right2 * half_w, y)
		var cur_col: Color = col_start.lerp(col_end, t)

		if i > 0:
			tri_verts.append(prev_l)
			tri_verts.append(prev_r)
			tri_verts.append(cur_r)
			tri_cols.append(prev_col)
			tri_cols.append(prev_col)
			tri_cols.append(cur_col)

			tri_verts.append(prev_l)
			tri_verts.append(cur_r)
			tri_verts.append(cur_l)
			tri_cols.append(prev_col)
			tri_cols.append(cur_col)
			tri_cols.append(cur_col)

		prev_l = cur_l
		prev_r = cur_r
		prev_col = cur_col

	if add_chevron and n >= 3:
		var mid_i: int = n >> 1
		var p_mid: Vector2 = pts[mid_i]
		var dir2: Vector2 = pts[mini(n - 1, mid_i + 1)] - pts[maxi(0, mid_i - 1)]
		if dir2.length_squared() > 0.000001:
			dir2 = dir2.normalized()
			var r2: Vector2 = Geom2D.right_normal(dir2)
			var chev_col: Color = col_start.lerp(col_end, 0.55)
			chev_col.a = minf(1.0, chev_col.a + 0.08)
			var tip: Vector3 = Geom2D.to_v3(p_mid + dir2 * 0.55, y + 0.003)
			var bl: Vector3 = Geom2D.to_v3(p_mid - dir2 * 0.28 - r2 * (half_w * 2.15), y + 0.003)
			var br: Vector3 = Geom2D.to_v3(p_mid - dir2 * 0.28 + r2 * (half_w * 2.15), y + 0.003)
			tri_verts.append(tip)
			tri_verts.append(br)
			tri_verts.append(bl)
			tri_cols.append(chev_col)
			tri_cols.append(chev_col)
			tri_cols.append(chev_col)

func _append_bezier_ribbon_tris(
	tri_verts: Array[Vector3],
	tri_cols: Array[Color],
	p0: Vector2,
	p1: Vector2,
	p2: Vector2,
	p3: Vector2,
	half_w: float,
	y: float,
	col_start: Color,
	col_end: Color,
	steps: int,
	add_chevron: bool
) -> void:
	var pts := PackedVector2Array()
	pts.resize(steps + 1)
	for k in range(steps + 1):
		pts[k] = _eval_cubic_2d(p0, p1, p2, p3, float(k) / float(steps))
	_append_ribbon_strip_tris(tri_verts, tri_cols, pts, half_w, y, col_start, col_end, add_chevron)

func _append_disc_tris(
	tri_verts: Array[Vector3],
	tri_cols: Array[Color],
	center: Vector2,
	radius: float,
	y: float,
	col: Color,
	segs: int = 18
) -> void:
	var c3: Vector3 = Geom2D.to_v3(center, y)
	for i in range(segs):
		var a0: float = TAU * float(i) / float(segs)
		var a1: float = TAU * float(i + 1) / float(segs)
		var v0: Vector3 = Geom2D.to_v3(center + Vector2(cos(a0), sin(a0)) * radius, y)
		var v1: Vector3 = Geom2D.to_v3(center + Vector2(cos(a1), sin(a1)) * radius, y)
		tri_verts.append(c3)
		tri_verts.append(v0)
		tri_verts.append(v1)
		tri_cols.append(col)
		tri_cols.append(col)
		tri_cols.append(col)

func _append_ring_tris(
	tri_verts: Array[Vector3],
	tri_cols: Array[Color],
	center: Vector2,
	inner_r: float,
	outer_r: float,
	y: float,
	col: Color,
	segs: int = 20
) -> void:
	for i in range(segs):
		var a0: float = TAU * float(i) / float(segs)
		var a1: float = TAU * float(i + 1) / float(segs)
		var dir0 := Vector2(cos(a0), sin(a0))
		var dir1 := Vector2(cos(a1), sin(a1))
		var in0: Vector3 = Geom2D.to_v3(center + dir0 * inner_r, y)
		var out0: Vector3 = Geom2D.to_v3(center + dir0 * outer_r, y)
		var in1: Vector3 = Geom2D.to_v3(center + dir1 * inner_r, y)
		var out1: Vector3 = Geom2D.to_v3(center + dir1 * outer_r, y)

		tri_verts.append(in0)
		tri_verts.append(out0)
		tri_verts.append(out1)
		tri_cols.append(col)
		tri_cols.append(col)
		tri_cols.append(col)

		tri_verts.append(in0)
		tri_verts.append(out1)
		tri_verts.append(in1)
		tri_cols.append(col)
		tri_cols.append(col)
		tri_cols.append(col)

func _append_connector_editor_tris(
	node: JunctionNode,
	tri_verts: Array[Vector3],
	tri_cols: Array[Color]
) -> void:
	var col_entry := Color(0.22, 0.74, 0.97, 0.96) # Sky Cyan
	var col_exit := Color(0.98, 0.57, 0.24, 0.96)  # Warm Amber
	var col_border: Color = Color(1.0, 0.80, 0.28, 0.90) if node.has_manual_overrides else Color(0.42, 0.88, 1.0, 0.85)

	# 1. Highlight border around edited junction polygon(s)
	for poly in _get_node_polys(node):
		var pcount: int = poly.size()
		if pcount < 3:
			continue
		var closed := PackedVector2Array()
		closed.resize(pcount + 1)
		for i in range(pcount):
			closed[i] = poly[i]
		closed[pcount] = poly[0]
		_append_ribbon_strip_tris(tri_verts, tri_cols, closed, 0.14, 0.075, col_border, col_border, false)

	# Isolation filter when hovering a lane node or selecting from an entry
	var iso_active: bool = _dragging_connector or (not _hover_lane_node.is_empty())
	var iso_is_in: bool = true if _dragging_connector else bool(_hover_lane_node.get("is_incoming", true))
	var iso_pid: String = str(_drag_src_node.get("port_id", "")) if _dragging_connector else str(_hover_lane_node.get("port_id", ""))
	var iso_lane: int = int(_drag_src_node.get("lane_index", -1)) if _dragging_connector else int(_hover_lane_node.get("lane_index", -1))

	var hov_conn_key: String = ""
	var hov_is_active: bool = false
	if not _dragging_connector and not _hover_connector.is_empty():
		hov_conn_key = LaneConnectorAlgo.make_connection_key(
			str(_hover_connector["from_port_id"]),
			int(_hover_connector["from_lane"]),
			str(_hover_connector["to_port_id"]),
			int(_hover_connector["to_lane"])
		)
		hov_is_active = bool(_hover_connector.get("is_active", false))

	var blocked_by_hover: Dictionary = {} # other_conn_key -> true
	var hover_conflict_ids: Dictionary = {} # conflict_id -> true
	if hov_is_active:
		var hov_conflicts: Array[Dictionary] = node.get_connector_conflicts(hov_conn_key, true)
		for crec in hov_conflicts:
			blocked_by_hover[str(crec.get("other_conn_key", ""))] = true
			hover_conflict_ids[int(crec.get("conflict_id", -1))] = true

	var in_active_counts: Dictionary = {}
	var out_active_counts: Dictionary = {}

	# 2. Inactive connector ribbons (subtle layer y = 0.080)
	for conn in node.all_lane_connections:
		var is_act: bool = bool(conn.get("is_active", false))
		var f_pid: String = str(conn["from_port_id"])
		var f_lane: int = int(conn["from_lane"])
		var t_pid: String = str(conn["to_port_id"])
		var t_lane: int = int(conn["to_lane"])
		if is_act:
			var ik: String = "%s|%d" % [f_pid, f_lane]
			var ok: String = "%s|%d" % [t_pid, t_lane]
			in_active_counts[ik] = int(in_active_counts.get(ik, 0)) + 1
			out_active_counts[ok] = int(out_active_counts.get(ok, 0)) + 1
			continue

		var ckey: String = LaneConnectorAlgo.make_connection_key(f_pid, f_lane, t_pid, t_lane)
		if ckey == hov_conn_key:
			continue
		var matches_iso: bool = true
		if iso_active:
			matches_iso = (f_pid == iso_pid and f_lane == iso_lane) if iso_is_in else (t_pid == iso_pid and t_lane == iso_lane)

		var is_u_turn: bool = bool(conn.get("is_u_turn", false))
		var is_sharp: bool = bool(conn.get("is_sharp_blocked", false))
		var col_inact: Color = Color(0.62, 0.68, 0.76, 0.22)
		if is_u_turn:
			col_inact = Color(0.58, 0.45, 0.88, 0.24)
		elif is_sharp:
			col_inact = Color(0.68, 0.42, 0.56, 0.24)
		if iso_active:
			col_inact.a = 0.40 if matches_iso else 0.06
		elif hov_is_active:
			col_inact.a = 0.08
		_append_bezier_ribbon_tris(
			tri_verts, tri_cols,
			conn["p0"], conn["p1"], conn["p2"], conn["p3"],
			0.055, 0.080, col_inact, col_inact, 20 if is_u_turn else 12, false
		)

	# 3. Active connector ribbons + midpoint chevrons (substantial layer y = 0.095)
	for conn in node.active_lane_connections:
		var f_pid: String = str(conn["from_port_id"])
		var f_lane: int = int(conn["from_lane"])
		var t_pid: String = str(conn["to_port_id"])
		var t_lane: int = int(conn["to_lane"])
		var ckey: String = LaneConnectorAlgo.make_connection_key(f_pid, f_lane, t_pid, t_lane)
		if ckey == hov_conn_key:
			continue

		var matches_iso: bool = true
		if iso_active:
			matches_iso = (f_pid == iso_pid and f_lane == iso_lane) if iso_is_in else (t_pid == iso_pid and t_lane == iso_lane)

		var is_u_turn: bool = bool(conn.get("is_u_turn", false))
		var c0: Color = col_entry
		var c1: Color = col_exit
		var hw: float = 0.15
		var draw_chev: bool = matches_iso
		var y_rib: float = 0.095

		if hov_is_active:
			if blocked_by_hover.has(ckey):
				c0 = Color(1.0, 0.24, 0.74, 0.94)
				c1 = Color(1.0, 0.48, 0.20, 0.94)
				hw = 0.17
				draw_chev = true
				y_rib = 0.098
			else:
				c0.a = 0.24
				c1.a = 0.24
				hw = 0.11
				draw_chev = false
		elif iso_active and not matches_iso:
			c0.a = 0.16
			c1.a = 0.16
			hw = 0.11
			draw_chev = false
		else:
			c0.a = 0.92
			c1.a = 0.92

		_append_bezier_ribbon_tris(
			tri_verts, tri_cols,
			conn["p0"], conn["p1"], conn["p2"], conn["p3"],
			hw, y_rib, c0, c1, 22 if is_u_turn else 16, draw_chev
		)

	# 4. Hovered connector ribbon (y = 0.105)
	if not hov_conn_key.is_empty():
		var h_col: Color = Color(1.0, 0.34, 0.34, 0.96) if hov_is_active else Color(0.24, 0.96, 0.64, 0.96)
		var hov_steps: int = 24 if bool(_hover_connector.get("is_u_turn", false)) else 18
		_append_bezier_ribbon_tris(
			tri_verts, tri_cols,
			_hover_connector["p0"], _hover_connector["p1"], _hover_connector["p2"], _hover_connector["p3"],
			0.21, 0.105, h_col, h_col, hov_steps, true
		)

	# 5. Entry solid circles & Exit hollow rings (y = 0.115)
	var hov_l_pid: String = str(_hover_lane_node.get("port_id", ""))
	var hov_l_idx: int = int(_hover_lane_node.get("lane_index", -1))
	var hov_l_in: bool = bool(_hover_lane_node.get("is_incoming", true))
	var snap_d_pid: String = str(_drag_snap_dst_node.get("port_id", ""))
	var snap_d_idx: int = int(_drag_snap_dst_node.get("lane_index", -1))
	var drag_s_pid: String = str(_drag_src_node.get("port_id", ""))
	var drag_s_idx: int = int(_drag_src_node.get("lane_index", -1))

	for pid in node.get_effective_port_ids():
		var port: ConnectionPort = _graph.ports.get(pid)
		if port == null:
			continue
		for a_item in port.lane_anchors:
			var a_dict: Dictionary = a_item
			var apos: Vector2 = a_dict.get("pos", Vector2.ZERO)
			var lidx: int = int(a_dict.get("lane_index", 0))
			var is_in: bool = bool(a_dict.get("is_incoming", false))
			var lkey: String = "%s|%d" % [port.id, lidx]

			if is_in:
				var is_sel: bool = (_dragging_connector and port.id == drag_s_pid and lidx == drag_s_idx)
				var is_hov: bool = (not _dragging_connector and not _hover_lane_node.is_empty() and hov_l_in and port.id == hov_l_pid and lidx == hov_l_idx)
				var r_disc: float = 0.86 if (is_sel or is_hov) else 0.76
				if is_sel or is_hov:
					_append_disc_tris(tri_verts, tri_cols, apos, r_disc + 0.14, 0.114, Color(1.0, 1.0, 1.0, 0.95), 18)
				var dcol: Color = col_entry
				if _dragging_connector and not is_sel:
					dcol.a = 0.35
				_append_disc_tris(tri_verts, tri_cols, apos, r_disc, 0.116, dcol, 18)
				if int(in_active_counts.get(lkey, 0)) == 0:
					_append_disc_tris(tri_verts, tri_cols, apos, 0.24, 0.119, Color(1.0, 0.26, 0.22, 0.95), 12)
			else:
				var is_blocked_target: bool = _dragging_connector and _find_connection_record(node, drag_s_pid, drag_s_idx, port.id, lidx).is_empty()
				var is_snap: bool = (_dragging_connector and port.id == snap_d_pid and lidx == snap_d_idx)
				var is_hov: bool = (not _dragging_connector and not _hover_lane_node.is_empty() and not hov_l_in and port.id == hov_l_pid and lidx == hov_l_idx)
				var r_out: float = 0.88 if (is_snap or is_hov) else 0.76
				var r_in: float = r_out - 0.22
				if is_snap or is_hov:
					_append_ring_tris(tri_verts, tri_cols, apos, r_in - 0.06, r_out + 0.11, 0.114, Color(1.0, 1.0, 1.0, 0.95), 20)
				var rcol: Color = col_exit
				if is_blocked_target:
					rcol = Color(0.5, 0.5, 0.55, 0.30)
				_append_ring_tris(tri_verts, tri_cols, apos, r_in, r_out, 0.116, rcol, 20)
				if int(out_active_counts.get(lkey, 0)) == 0:
					_append_disc_tris(tri_verts, tri_cols, apos, 0.22, 0.119, Color(1.0, 0.26, 0.22, 0.95), 12)

	# 6. Conflict point markers (CROSSING = red diamond, MERGE = amber diamond; DIVERGE omitted on-map)
	for crec in node.lane_conflicts:
		var ctype: int = int(crec.get("type", -1))
		if ctype == ConflictDetector.ConflictType.DIVERGE:
			continue
		var cpt: Vector2 = crec.get("point", Vector2.ZERO)
		var cid: int = int(crec.get("id", -1))
		var is_cross: bool = (ctype == ConflictDetector.ConflictType.CROSSING)
		var is_hov_hit: bool = hov_is_active and hover_conflict_ids.has(cid)

		var base_col: Color = Color(1.0, 0.20, 0.22, 0.96) if is_cross else Color(1.0, 0.72, 0.16, 0.96)
		if is_hov_hit:
			_append_diamond_tris(tri_verts, tri_cols, cpt, 0.56, 0.121, Color(1.0, 1.0, 1.0, 0.98))
			_append_diamond_tris(tri_verts, tri_cols, cpt, 0.40, 0.122, base_col)
		elif hov_is_active or iso_active:
			base_col.a = 0.22
			_append_diamond_tris(tri_verts, tri_cols, cpt, 0.24, 0.120, base_col)
		else:
			_append_diamond_tris(tri_verts, tri_cols, cpt, 0.36, 0.120, Color(0.10, 0.08, 0.10, 0.92))
			_append_diamond_tris(tri_verts, tri_cols, cpt, 0.27, 0.121, base_col)

	# 7. Live Click-to-Connect Preview Bezier Ribbon (Entry -> Cursor or snapped Exit ring, y = 0.125)
	if _dragging_connector:
		var p0: Vector2 = _drag_src_node.get("pos", Vector2.ZERO)
		var d0: Vector2 = _drag_src_node.get("dir", Vector2.RIGHT)
		if not _drag_snap_dst_node.is_empty():
			var rec: Dictionary = _find_connection_record(
				node,
				drag_s_pid,
				drag_s_idx,
				snap_d_pid,
				snap_d_idx
			)
			if not rec.is_empty():
				var will_deactivate: bool = bool(rec.get("is_active", false))
				var pcol: Color = Color(1.0, 0.34, 0.34, 0.98) if will_deactivate else Color(0.24, 0.96, 0.64, 0.98)
				var prev_steps: int = 24 if bool(rec.get("is_u_turn", false)) else 18
				_append_bezier_ribbon_tris(
					tri_verts, tri_cols,
					rec["p0"], rec["p1"], rec["p2"], rec["p3"],
					0.19, 0.125, pcol, pcol, prev_steps, true
				)
				return

		var p3: Vector2 = _drag_cursor_2d
		var chord: Vector2 = p3 - p0
		var dist: float = chord.length()
		if dist > 0.2:
			var h: float = clampf(dist * 0.42, 0.5, 10.0)
			var end_dir: Vector2 = chord / dist
			var p1: Vector2 = p0 + d0 * h
			var p2: Vector2 = p3 - end_dir * (h * 0.6)
			_append_bezier_ribbon_tris(
				tri_verts, tri_cols,
				p0, p1, p2, p3,
				0.15, 0.125, Color(0.45, 0.92, 1.0, 0.92), Color(1.0, 0.98, 0.92, 0.92), 16, true
			)

func _setup_ui_trays() -> void:
	var layer := CanvasLayer.new()
	layer.name = "DebugHUD"
	add_child(layer)
	_hud_layer = layer

	# --- Left Tray: Road Types ---
	_road_tray_btn = Button.new()
	_road_tray_btn.text = "Roads Tray"
	_road_tray_btn.position = Vector2(12.0, 12.0)
	_road_tray_btn.visible = false
	_road_tray_btn.pressed.connect(_set_road_tray_minimized.bind(false))
	layer.add_child(_road_tray_btn)

	_road_panel = PanelContainer.new()
	_road_panel.position = Vector2(12.0, 12.0)
	layer.add_child(_road_panel)

	var r_vbox := VBoxContainer.new()
	_road_panel.add_child(r_vbox)

	var r_header := HBoxContainer.new()
	r_vbox.add_child(r_header)
	var r_title := Label.new()
	r_title.text = "Road Type"
	r_header.add_child(r_title)
	var r_min_btn := Button.new()
	r_min_btn.text = "_"
	r_min_btn.pressed.connect(_set_road_tray_minimized.bind(true))
	r_header.add_child(r_min_btn)

	var presets: Array[String] = ["F", "B", "FF", "BF", "BMF", "BBMFF", "CBMFC", "FFMFF", "FFFFBBB"]
	for pat in presets:
		var p_btn := Button.new()
		p_btn.text = pat
		p_btn.pressed.connect(_on_select_pattern.bind(pat))
		r_vbox.add_child(p_btn)

	_custom_pattern_edit = LineEdit.new()
	_custom_pattern_edit.placeholder_text = "e.g. BBM2.5FF, CBMFC"
	_custom_pattern_edit.text = road_pattern
	r_vbox.add_child(_custom_pattern_edit)

	var apply_btn := Button.new()
	apply_btn.text = "Apply Custom"
	apply_btn.pressed.connect(_on_apply_custom_pattern)
	r_vbox.add_child(apply_btn)

	var legend_items: Array[Array] = [
		["F = Forward", Color(0.20, 0.86, 1.0, 1.0)],
		["B = Backward", Color(1.0, 0.42, 0.22, 1.0)],
		["M = Median (1/2W)", Color(0.36, 0.78, 0.34, 1.0)],
		["C = Curb (1/2W)", Color(0.82, 0.84, 0.88, 1.0)]
	]
	for item in legend_items:
		var lbl := Label.new()
		lbl.text = str(item[0])
		lbl.add_theme_color_override("font_color", item[1] as Color)
		lbl.add_theme_font_size_override("font_size", 11)
		r_vbox.add_child(lbl)

	# --- Top-Center Tray: Edit Tools ---
	_tools_tray_btn = Button.new()
	_tools_tray_btn.text = "Tools Tray"
	_tools_tray_btn.position = Vector2(160.0, 12.0)
	_tools_tray_btn.visible = false
	_tools_tray_btn.pressed.connect(_set_tools_tray_minimized.bind(false))
	layer.add_child(_tools_tray_btn)

	_tools_panel = PanelContainer.new()
	_tools_panel.position = Vector2(160.0, 12.0)
	layer.add_child(_tools_panel)

	var t_vbox := VBoxContainer.new()
	_tools_panel.add_child(t_vbox)

	var t_row := HBoxContainer.new()
	t_vbox.add_child(t_row)

	var t_title := Label.new()
	t_title.text = "Tools"
	t_row.add_child(t_title)

	_btn_tool_build = Button.new()
	_btn_tool_build.text = "Build (B)"
	_btn_tool_build.toggle_mode = true
	_btn_tool_build.pressed.connect(_set_active_tool.bind(ActiveTool.BUILD))
	t_row.add_child(_btn_tool_build)

	_btn_tool_lane_drag = Button.new()
	_btn_tool_lane_drag.text = "LaneDrag (L)"
	_btn_tool_lane_drag.toggle_mode = true
	_btn_tool_lane_drag.pressed.connect(_set_active_tool.bind(ActiveTool.LANE_DRAG))
	t_row.add_child(_btn_tool_lane_drag)

	_btn_tool_upgrade = Button.new()
	_btn_tool_upgrade.text = "Upgrade (U)"
	_btn_tool_upgrade.toggle_mode = true
	_btn_tool_upgrade.pressed.connect(_set_active_tool.bind(ActiveTool.UPGRADE))
	t_row.add_child(_btn_tool_upgrade)

	_btn_tool_flip = Button.new()
	_btn_tool_flip.text = "Flip (V)"
	_btn_tool_flip.toggle_mode = true
	_btn_tool_flip.pressed.connect(_set_active_tool.bind(ActiveTool.FLIP))
	t_row.add_child(_btn_tool_flip)

	_btn_tool_demolish = Button.new()
	_btn_tool_demolish.text = "Demolish (X)"
	_btn_tool_demolish.toggle_mode = true
	_btn_tool_demolish.pressed.connect(_set_active_tool.bind(ActiveTool.DEMOLISH))
	t_row.add_child(_btn_tool_demolish)

	_btn_tool_connector = Button.new()
	_btn_tool_connector.text = "Connector (C)"
	_btn_tool_connector.toggle_mode = true
	_btn_tool_connector.pressed.connect(_set_active_tool.bind(ActiveTool.CONNECTOR))
	t_row.add_child(_btn_tool_connector)

	_btn_tool_signals = Button.new()
	_btn_tool_signals.text = "Signals (T)"
	_btn_tool_signals.toggle_mode = true
	_btn_tool_signals.pressed.connect(_set_active_tool.bind(ActiveTool.SIGNALS))
	t_row.add_child(_btn_tool_signals)

	_btn_tool_rules = Button.new()
	_btn_tool_rules.text = "Rules (G)"
	_btn_tool_rules.toggle_mode = true
	_btn_tool_rules.pressed.connect(_set_active_tool.bind(ActiveTool.RULES))
	t_row.add_child(_btn_tool_rules)
	
	_btn_restrictions = Button.new()
	_btn_restrictions.text = "Rules: ON" if _restrictions_enabled else "Rules: OFF"
	_btn_restrictions.toggle_mode = true
	_btn_restrictions.button_pressed = _restrictions_enabled
	_btn_restrictions.tooltip_text = "Toggle build/edit placement restrictions"
	_btn_restrictions.pressed.connect(_on_toggle_restrictions)
	t_row.add_child(_btn_restrictions)

	var t_min_btn := Button.new()
	t_min_btn.text = "_"
	t_min_btn.pressed.connect(_set_tools_tray_minimized.bind(true))
	t_row.add_child(t_min_btn)

	_tool_status_label = Label.new()
	_tool_status_label.text = "Active: BUILD (1=Straight, 2=Curve, 3=S-Curve)"
	t_vbox.add_child(_tool_status_label)

	# --- Right Tray: Snapping Options (top-right anchored) ---
	_snap_tray_btn = Button.new()
	_snap_tray_btn.text = "Snaps Tray"
	_snap_tray_btn.anchor_left = 1.0
	_snap_tray_btn.anchor_right = 1.0
	_snap_tray_btn.offset_left = -120.0
	_snap_tray_btn.offset_right = -12.0
	_snap_tray_btn.offset_top = 12.0
	_snap_tray_btn.grow_horizontal = Control.GROW_DIRECTION_BEGIN
	_snap_tray_btn.visible = false
	_snap_tray_btn.pressed.connect(_set_snap_tray_minimized.bind(false))
	layer.add_child(_snap_tray_btn)

	_snap_panel = PanelContainer.new()
	_snap_panel.anchor_left = 1.0
	_snap_panel.anchor_right = 1.0
	_snap_panel.offset_left = -180.0
	_snap_panel.offset_right = -12.0
	_snap_panel.offset_top = 12.0
	_snap_panel.grow_horizontal = Control.GROW_DIRECTION_BEGIN
	layer.add_child(_snap_panel)

	var s_vbox := VBoxContainer.new()
	_snap_panel.add_child(s_vbox)

	var s_header := HBoxContainer.new()
	s_vbox.add_child(s_header)
	var s_title := Label.new()
	s_title.text = "Snapping"
	s_header.add_child(s_title)
	var s_min_btn := Button.new()
	s_min_btn.text = "_"
	s_min_btn.pressed.connect(_set_snap_tray_minimized.bind(true))
	s_header.add_child(s_min_btn)

	_btn_all = Button.new()
	_btn_all.toggle_mode = true
	_btn_all.pressed.connect(_on_toggle_all)
	s_vbox.add_child(_btn_all)

	_btn_node = Button.new()
	_btn_node.toggle_mode = true
	_btn_node.pressed.connect(_on_toggle_mode.bind("node"))
	s_vbox.add_child(_btn_node)

	_btn_lane = Button.new()
	_btn_lane.toggle_mode = true
	_btn_lane.pressed.connect(_on_toggle_mode.bind("lane"))
	s_vbox.add_child(_btn_lane)

	_btn_seg = Button.new()
	_btn_seg.toggle_mode = true
	_btn_seg.pressed.connect(_on_toggle_mode.bind("seg"))
	s_vbox.add_child(_btn_seg)

	_btn_angle = Button.new()
	_btn_angle.toggle_mode = true
	_btn_angle.pressed.connect(_on_toggle_mode.bind("angle"))
	s_vbox.add_child(_btn_angle)

	_btn_guide = Button.new()
	_btn_guide.toggle_mode = true
	_btn_guide.pressed.connect(_on_toggle_mode.bind("guide"))
	s_vbox.add_child(_btn_guide)

	# --- Bottom-Left Floating Panel: Lane Connector Editor ---
	_conn_panel = PanelContainer.new()
	_conn_panel.anchor_top = 1.0
	_conn_panel.anchor_bottom = 1.0
	_conn_panel.offset_left = 12.0
	_conn_panel.offset_top = -100.0
	_conn_panel.offset_bottom = -12.0
	_conn_panel.grow_vertical = Control.GROW_DIRECTION_BEGIN
	_conn_panel.visible = false
	layer.add_child(_conn_panel)

	var c_vbox := VBoxContainer.new()
	_conn_panel.add_child(c_vbox)

	_conn_info_label = Label.new()
	_conn_info_label.text = "Click a Junction to edit lane connections"
	c_vbox.add_child(_conn_info_label)

	var c_btn_row := HBoxContainer.new()
	c_vbox.add_child(c_btn_row)

	_btn_conn_uturn = CheckButton.new()
	_btn_conn_uturn.text = "Allow U-Turns"
	_btn_conn_uturn.disabled = true
	_btn_conn_uturn.toggled.connect(_on_conn_uturn_toggled)
	c_btn_row.add_child(_btn_conn_uturn)

	_btn_conn_autofill = Button.new()
	_btn_conn_autofill.text = "Auto-Fill Gaps"
	_btn_conn_autofill.disabled = true
	_btn_conn_autofill.pressed.connect(_on_conn_autofill_pressed)
	c_btn_row.add_child(_btn_conn_autofill)

	_btn_conn_reset = Button.new()
	_btn_conn_reset.text = "Reset to Default"
	_btn_conn_reset.disabled = true
	_btn_conn_reset.pressed.connect(_on_conn_reset_pressed)
	c_btn_row.add_child(_btn_conn_reset)

	# --- Bottom-Right Panel: Traffic Simulation Controls (Phase 5B) ---
	_traffic_panel = PanelContainer.new()
	_traffic_panel.anchor_left = 1.0
	_traffic_panel.anchor_right = 1.0
	_traffic_panel.anchor_top = 1.0
	_traffic_panel.anchor_bottom = 1.0
	_traffic_panel.offset_left = -555.0
	_traffic_panel.offset_right = -12.0
	_traffic_panel.offset_top = -92.0
	_traffic_panel.offset_bottom = -12.0
	_traffic_panel.grow_horizontal = Control.GROW_DIRECTION_BEGIN
	_traffic_panel.grow_vertical = Control.GROW_DIRECTION_BEGIN
	layer.add_child(_traffic_panel)

	var tr_vbox := VBoxContainer.new()
	_traffic_panel.add_child(tr_vbox)

	_traffic_status_label = Label.new()
	_traffic_status_label.text = "Cars: 0 | Cleared: 0 | LC: 0 | Routes: 0"
	tr_vbox.add_child(_traffic_status_label)

	var tr_row := HBoxContainer.new()
	tr_vbox.add_child(tr_row)

	_btn_traffic_play = Button.new()
	_btn_traffic_play.toggle_mode = true
	_btn_traffic_play.focus_mode = Control.FOCUS_NONE
	_btn_traffic_play.text = "Play (Space)"
	_btn_traffic_play.pressed.connect(_on_traffic_play_toggled)
	tr_row.add_child(_btn_traffic_play)

	_btn_traffic_speed = Button.new()
	_btn_traffic_speed.focus_mode = Control.FOCUS_NONE
	_btn_traffic_speed.text = "Speed: 1x"
	_btn_traffic_speed.pressed.connect(_on_traffic_cycle_speed)
	tr_row.add_child(_btn_traffic_speed)

	_btn_traffic_rate = Button.new()
	_btn_traffic_rate.focus_mode = Control.FOCUS_NONE
	_btn_traffic_rate.text = "Spawn: 2.0/s"
	_btn_traffic_rate.pressed.connect(_on_traffic_cycle_rate)
	tr_row.add_child(_btn_traffic_rate)

	_btn_traffic_debug = Button.new()
	_btn_traffic_debug.toggle_mode = true
	_btn_traffic_debug.focus_mode = Control.FOCUS_NONE
	_btn_traffic_debug.text = "Debug: OFF"
	_btn_traffic_debug.pressed.connect(_on_traffic_debug_toggled)
	tr_row.add_child(_btn_traffic_debug)

	var lbl_limit := Label.new()
	lbl_limit.text = "Limit:"
	tr_row.add_child(lbl_limit)

	_spin_traffic_limit = SpinBox.new()
	_spin_traffic_limit.min_value = 0.0
	_spin_traffic_limit.max_value = 2000.0
	_spin_traffic_limit.step = 10.0
	_spin_traffic_limit.value = float(_traffic_sim.spawner.max_total_spawns)
	_spin_traffic_limit.tooltip_text = "Total vehicles to spawn (0 = unlimited)"
	_spin_traffic_limit.custom_minimum_size = Vector2(74.0, 0.0)
	_spin_traffic_limit.value_changed.connect(_on_traffic_limit_changed)
	tr_row.add_child(_spin_traffic_limit)

	var btn_traffic_reset := Button.new()
	btn_traffic_reset.focus_mode = Control.FOCUS_NONE
	btn_traffic_reset.text = "Reset"
	btn_traffic_reset.tooltip_text = "Clear vehicles, reset spawn counter, and restart traffic wave"
	btn_traffic_reset.pressed.connect(_on_traffic_reset_pressed)
	tr_row.add_child(btn_traffic_reset)

	var btn_traffic_clear := Button.new()
	btn_traffic_clear.focus_mode = Control.FOCUS_NONE
	btn_traffic_clear.text = "Clear"
	btn_traffic_clear.pressed.connect(_on_traffic_clear_pressed)
	tr_row.add_child(btn_traffic_clear)
	
func _rebuild_junction_polygons() -> void:
	_poly_mesh.clear_surfaces()
	var tri_verts: Array[Vector3] = []
	var tri_cols: Array[Color] = []

	var has_live_preview: bool = (_active_tool == ActiveTool.BUILD and _preview_graph != null and not _preview_seg_id.is_empty())
	var is_conn_editing: bool = (_active_tool == ActiveTool.CONNECTOR and not _edit_junction_id.is_empty())

	# 1. Existing graph junction asphalt fills
	for n_item in _graph.nodes.values():
		var node: JunctionNode = n_item
		if has_live_preview and _preview_affected_nodes.has(node.id):
			continue
		var fill_col: Color = Color(0.25, 0.48, 0.78, 0.45)
		if node.is_degenerate:
			fill_col = Color(1.0, 0.15, 0.15, 0.55)
		elif node.kind == JunctionNode.NodeKind.TRANSITION:
			fill_col = Color(0.88, 0.55, 0.18, 0.42)

		if is_conn_editing:
			if node.id == _edit_junction_id:
				fill_col = Color(0.22, 0.34, 0.52, 0.62)
			else:
				fill_col.a *= 0.45

		var y_poly: float = 0.04
		for poly in _get_node_polys(node):
			if poly.size() < 3:
				continue
			var indices: PackedInt32Array = Geometry2D.triangulate_polygon(poly)
			if indices.size() < 3:
				continue
			var idx_count: int = indices.size()
			for i in range(0, idx_count, 3):
				tri_verts.append(Geom2D.to_v3(poly[indices[i]], y_poly))
				tri_verts.append(Geom2D.to_v3(poly[indices[i + 2]], y_poly))
				tri_verts.append(Geom2D.to_v3(poly[indices[i + 1]], y_poly))
				tri_cols.append(fill_col)
				tri_cols.append(fill_col)
				tri_cols.append(fill_col)

	# 2. Live preview junction polygon(s)
	if has_live_preview:
		var prev_blocked: bool = _is_preview_blocked()
		for pnid in _preview_affected_nodes:
			var pnode: JunctionNode = _preview_graph.nodes.get(pnid)
			if pnode == null:
				continue
			var pfill: Color = Color(0.2, 0.92, 0.68, 0.45)
			if prev_blocked or pnode.is_degenerate:
				pfill = Color(1.0, 0.18, 0.18, 0.6)

			var y_prev: float = 0.045
			for ppoly in _get_node_polys(pnode):
				if ppoly.size() < 3:
					continue
				var pindices: PackedInt32Array = Geometry2D.triangulate_polygon(ppoly)
				if pindices.size() < 3:
					continue
				var pcount: int = pindices.size()
				for i in range(0, pcount, 3):
					tri_verts.append(Geom2D.to_v3(ppoly[pindices[i]], y_prev))
					tri_verts.append(Geom2D.to_v3(ppoly[pindices[i + 2]], y_prev))
					tri_verts.append(Geom2D.to_v3(ppoly[pindices[i + 1]], y_prev))
					tri_cols.append(pfill)
					tri_cols.append(pfill)
					tri_cols.append(pfill)

	# 3. Orphan-lane warning badges on non-edited junctions (single draw call, zero overhead)
	for n_item in _graph.nodes.values():
		var node: JunctionNode = n_item
		if has_live_preview and _preview_affected_nodes.has(node.id):
			continue
		if is_conn_editing and node.id == _edit_junction_id:
			continue
		if (node.kind == JunctionNode.NodeKind.JUNCTION or node.kind == JunctionNode.NodeKind.TRANSITION) and node.has_orphan_lanes():
			_append_orphan_warning_badge_tris(node, tri_verts, tri_cols, is_conn_editing)

	# 4. Single-junction Lane Connector Editor ribbons, circles, rings & live preview
	if is_conn_editing:
		var edit_node: JunctionNode = _graph.nodes.get(_edit_junction_id)
		if edit_node != null:
			_append_connector_editor_tris(edit_node, tri_verts, tri_cols)

	if tri_verts.is_empty():
		return

	_poly_mesh.surface_begin(Mesh.PRIMITIVE_TRIANGLES)
	for i in range(tri_verts.size()):
		_poly_mesh.surface_set_color(tri_cols[i])
		_poly_mesh.surface_add_vertex(tri_verts[i])
	_poly_mesh.surface_end()
	
func _sync_connector_panel() -> void:
	if _conn_panel == null:
		return
	_conn_panel.visible = (_active_tool == ActiveTool.CONNECTOR)
	if not _conn_panel.visible:
		return

	var node: JunctionNode = _graph.nodes.get(_edit_junction_id) if not _edit_junction_id.is_empty() else null
	if node == null:
		_cp_clear_session()
		_cp_last_node_id = ""
		_conn_info_label.text = "Click any Junction or Transition to edit lane connectors"
		_btn_conn_reset.disabled = true
		if _btn_conn_autofill != null:
			_btn_conn_autofill.disabled = true
		if _btn_conn_uturn != null:
			_btn_conn_uturn.set_pressed_no_signal(false)
			_btn_conn_uturn.disabled = true
		if _cp_box != null:
			_cp_box.visible = false
		return

	if _cp_session_active and _cp_session_node_id != node.id:
		_cp_clear_session()

	var active_cnt: int = node.active_lane_connections.size()
	var total_cnt: int = node.all_lane_connections.size()
	var sharp_cnt: int = 0
	var uturn_cnt: int = 0
	for c in node.all_lane_connections:
		if bool(c.get("is_sharp_blocked", false)):
			sharp_cnt += 1
		if bool(c.get("is_u_turn", false)):
			uturn_cnt += 1
	var mode_tag: String = "CUSTOM (%d)" % node.manual_overrides.size() if node.has_manual_overrides else "DEFAULT"
	var orphan_cnt: int = node.orphan_entry_count + node.orphan_exit_count
	var orphan_tag: String = " | ORPHAN LANES: %d" % orphan_cnt if orphan_cnt > 0 else ""
	var uturn_tag: String = ", U-Turn: %d" % uturn_cnt if uturn_cnt > 0 else ""

	var c_stats: Dictionary = node.count_conflicts_by_type()
	var conflict_tag: String = " | Conflicts: %d Cross, %d Merge, %d Div" % [
		int(c_stats.get("crossing", 0)),
		int(c_stats.get("merge", 0)),
		int(c_stats.get("diverge", 0))
	]

	var comp_suffix: String = " [Compound x%d]" % node.compound_member_ids.size() if node.is_compound_host() else ""
	_conn_info_label.text = "%s%s [%s] | Active: %d / %d (Sharp -2: %d%s)%s%s" % [
		node.id, comp_suffix, mode_tag, active_cnt, total_cnt, sharp_cnt, uturn_tag, conflict_tag, orphan_tag
	]
	_btn_conn_reset.disabled = not node.has_manual_overrides
	if _btn_conn_autofill != null:
		_btn_conn_autofill.disabled = (orphan_cnt == 0 or node.all_lane_connections.is_empty())
	if _btn_conn_uturn != null:
		_btn_conn_uturn.set_pressed_no_signal(node.allow_u_turns)
		_btn_conn_uturn.disabled = (node.get_effective_port_ids().size() < 2)

	if _cp_box != null:
		_cp_box.visible = true
		_sync_cp_row(node)

func _on_conn_autofill_pressed() -> void:
	if _edit_junction_id.is_empty():
		return
	var node: JunctionNode = _graph.nodes.get(_edit_junction_id)
	if node == null or not node.has_orphan_lanes():
		return

	var added_keys: Array[String] = LaneConnectorAlgo.compute_auto_fill_gap_keys(node, _graph)
	if added_keys.is_empty():
		print("[CONNECTOR] No valid candidates available to fill orphan gaps on ", node.id)
		return

	var def_lookup: Dictionary = {}
	for conn in node.all_lane_connections:
		var ckey: String = LaneConnectorAlgo.make_connection_key(
			str(conn["from_port_id"]),
			int(conn["from_lane"]),
			str(conn["to_port_id"]),
			int(conn["to_lane"])
		)
		def_lookup[ckey] = bool(conn.get("is_default_active", false))

	_graph.push_undo_snapshot()
	for ckey in added_keys:
		node.set_connection_override(ckey, true, bool(def_lookup.get(ckey, false)))
	JunctionSolver.solve_junction(node, _graph)
	_hover_connector.clear()
	_sync_connector_panel()
	_notify_traffic_graph_changed()
	print("[CONNECTOR] Auto-filled ", added_keys.size(), " gap(s) on ", node.id,
		" (remaining orphans=", node.orphan_entry_count + node.orphan_exit_count, ")")
	_rebuild_visuals()

func _append_orphan_warning_badge_tris(
	node: JunctionNode,
	tri_verts: Array[Vector3],
	tri_cols: Array[Color],
	dimmed: bool
) -> void:
	var center: Vector2 = Geom2D.xz(node.anchor_pos)
	if node.boundary_poly.size() >= 3:
		var min_x: float = node.boundary_poly[0].x
		var max_x: float = min_x
		var min_y: float = node.boundary_poly[0].y
		var max_y: float = min_y
		for i in range(1, node.boundary_poly.size()):
			var p: Vector2 = node.boundary_poly[i]
			if p.x < min_x:
				min_x = p.x
			elif p.x > max_x:
				max_x = p.x
			if p.y < min_y:
				min_y = p.y
			elif p.y > max_y:
				max_y = p.y
		center = Vector2((min_x + max_x) * 0.5, (min_y + max_y) * 0.5)

	var alpha: float = 0.45 if dimmed else 0.96
	var col_rim := Color(0.14, 0.08, 0.06, alpha)
	var col_bg := Color(1.0, 0.58, 0.12, alpha)
	var col_mark := Color(0.12, 0.08, 0.05, alpha)

	var r_out: float = 1.65
	var r_in: float = 1.38
	var y_rim: float = 0.135
	var y_bg: float = 0.138
	var y_mark: float = 0.141

	# Outer dark triangle rim
	var o_top: Vector3 = Geom2D.to_v3(center + Vector2(0.0, -r_out), y_rim)
	var o_br: Vector3 = Geom2D.to_v3(center + Vector2(r_out * 0.92, r_out * 0.72), y_rim)
	var o_bl: Vector3 = Geom2D.to_v3(center + Vector2(-r_out * 0.92, r_out * 0.72), y_rim)
	tri_verts.append(o_top)
	tri_verts.append(o_br)
	tri_verts.append(o_bl)
	tri_cols.append(col_rim)
	tri_cols.append(col_rim)
	tri_cols.append(col_rim)

	# Inner amber warning triangle
	var i_top: Vector3 = Geom2D.to_v3(center + Vector2(0.0, -r_in), y_bg)
	var i_br: Vector3 = Geom2D.to_v3(center + Vector2(r_in * 0.90, r_in * 0.68), y_bg)
	var i_bl: Vector3 = Geom2D.to_v3(center + Vector2(-r_in * 0.90, r_in * 0.68), y_bg)
	tri_verts.append(i_top)
	tri_verts.append(i_br)
	tri_verts.append(i_bl)
	tri_cols.append(col_bg)
	tri_cols.append(col_bg)
	tri_cols.append(col_bg)

	# Exclamation bar (quad) + dot (disc)
	var bar_tl: Vector3 = Geom2D.to_v3(center + Vector2(-0.14, -0.68), y_mark)
	var bar_tr: Vector3 = Geom2D.to_v3(center + Vector2(0.14, -0.68), y_mark)
	var bar_br: Vector3 = Geom2D.to_v3(center + Vector2(0.10, 0.16), y_mark)
	var bar_bl: Vector3 = Geom2D.to_v3(center + Vector2(-0.10, 0.16), y_mark)
	tri_verts.append(bar_tl)
	tri_verts.append(bar_tr)
	tri_verts.append(bar_br)
	tri_cols.append(col_mark)
	tri_cols.append(col_mark)
	tri_cols.append(col_mark)

	tri_verts.append(bar_tl)
	tri_verts.append(bar_br)
	tri_verts.append(bar_bl)
	tri_cols.append(col_mark)
	tri_cols.append(col_mark)
	tri_cols.append(col_mark)

	_append_disc_tris(tri_verts, tri_cols, center + Vector2(0.0, 0.48), 0.16, y_mark, col_mark, 10)

func _append_diamond_tris(
	tri_verts: Array[Vector3],
	tri_cols: Array[Color],
	center: Vector2,
	radius: float,
	y: float,
	col: Color
) -> void:
	var p_top: Vector3 = Geom2D.to_v3(center + Vector2(0.0, -radius), y)
	var p_right: Vector3 = Geom2D.to_v3(center + Vector2(radius, 0.0), y)
	var p_bot: Vector3 = Geom2D.to_v3(center + Vector2(0.0, radius), y)
	var p_left: Vector3 = Geom2D.to_v3(center + Vector2(-radius, 0.0), y)

	tri_verts.append(p_top)
	tri_verts.append(p_right)
	tri_verts.append(p_bot)
	tri_cols.append(col)
	tri_cols.append(col)
	tri_cols.append(col)

	tri_verts.append(p_top)
	tri_verts.append(p_bot)
	tri_verts.append(p_left)
	tri_cols.append(col)
	tri_cols.append(col)
	tri_cols.append(col)

# --- Phase 5B: Traffic Simulation Loop, Live-Edit Sync & HUD ---



func _on_traffic_play_toggled() -> void:
	_traffic_sim.running = not _traffic_sim.running
	print("[TRAFFIC] ", "RUNNING" if _traffic_sim.running else "PAUSED", " | ", _traffic_sim.debug_summary())
	_sync_traffic_ui()

func _on_traffic_cycle_speed() -> void:
	if _traffic_sim.speed_multiplier < 1.5:
		_traffic_sim.speed_multiplier = 2.0
	elif _traffic_sim.speed_multiplier < 3.0:
		_traffic_sim.speed_multiplier = 4.0
	else:
		_traffic_sim.speed_multiplier = 1.0
	print("[TRAFFIC] Speed=%.1fx" % _traffic_sim.speed_multiplier)
	_sync_traffic_ui()

func _on_traffic_cycle_rate() -> void:
	var r: float = _traffic_sim.spawner.spawn_rate_per_sec
	if r < 1.5:
		_traffic_sim.spawner.spawn_rate_per_sec = 2.5
	elif r < 4.0:
		_traffic_sim.spawner.spawn_rate_per_sec = 6.0
	elif r < 9.0:
		_traffic_sim.spawner.spawn_rate_per_sec = 12.0
	else:
		_traffic_sim.spawner.spawn_rate_per_sec = 1.0
	print("[TRAFFIC] SpawnRate=%.1f/s" % _traffic_sim.spawner.spawn_rate_per_sec)
	_sync_traffic_ui()
	
func _physics_process(delta: float) -> void:
	if _traffic_sim.running:
		_traffic_sim.step(delta)
		if _traffic_renderer != null:
			_traffic_renderer.sync_from_sim(_traffic_sim)
		if _control_overlay != null:
			_control_overlay.tick_live_ui(delta)
		_traffic_hud_accum += delta
		if _traffic_hud_accum >= 0.2:
			_traffic_hud_accum = 0.0
			_sync_traffic_ui()

func _notify_traffic_graph_changed() -> void:
	_traffic_sim.rebuild_from_graph(_graph)
	if _traffic_renderer != null:
		_traffic_renderer.sync_from_sim(_traffic_sim)
	if _control_overlay != null:
		_control_overlay.on_graph_changed()
	if _rules_overlay != null:
		_rules_overlay.on_graph_changed()
	_sync_traffic_ui()

func _on_control_overlay_graph_modified() -> void:
	_notify_traffic_graph_changed()
	_rebuild_visuals()

func _on_rules_overlay_graph_modified() -> void:
	_notify_traffic_graph_changed()
	_rebuild_visuals()

func _draw_no_lane_change_dividers(seg: RoadSegment) -> void:
	if seg == null or seg.road_type == null or seg.allow_lane_changes:
		return
	if seg.t_cut_end <= seg.t_cut_start + 0.001:
		return
	var lanes: Array[LaneDef] = seg.road_type.lanes
	if lanes.size() < 2:
		return
	var solid_col := Color(0.98, 0.98, 1.0, 1.0)
	var steps: int = 28
	for i in range(lanes.size() - 1):
		if not lanes[i].is_drivable() or not lanes[i + 1].is_drivable():
			continue
		if lanes[i].direction != lanes[i + 1].direction:
			continue
		var div_off: float = lanes[i].right_edge()
		# Draw tight twin parallel white lines so the solid barrier reads clearly over dashed guides
		for side in [-0.055, 0.055]:
			var pts: PackedVector3Array = BezierPlacement.offset_curve_points_range(
				seg.p0, seg.p1, seg.p2, seg.p3, div_off + float(side), seg.t_cut_start, seg.t_cut_end, steps
			)
			for k in range(steps):
				var a: Vector3 = Vector3(pts[k].x, 0.085, pts[k].z)
				var b: Vector3 = Vector3(pts[k + 1].x, 0.085, pts[k + 1].z)
				_add_line(a, b, solid_col)

func _on_traffic_clear_pressed() -> void:
	_traffic_sim.clear_vehicles()
	if _traffic_renderer != null:
		_traffic_renderer.sync_from_sim(_traffic_sim)
	if _control_overlay != null:
		_control_overlay.sync_live_visuals()
	print("[TRAFFIC] Cleared all vehicles")
	_sync_traffic_ui()

func _on_traffic_reset_pressed() -> void:
	_traffic_sim.clear_vehicles()
	_traffic_sim.rebuild_from_graph(_graph)
	_traffic_sim.running = true
	if _traffic_renderer != null:
		_traffic_renderer.sync_from_sim(_traffic_sim)
	if _control_overlay != null:
		_control_overlay.sync_live_visuals()
	print("[TRAFFIC] Simulation reset & restarted")
	_sync_traffic_ui()
	
func _on_traffic_debug_toggled() -> void:
	if _traffic_renderer == null:
		return
	_traffic_renderer.show_debug_overlay = not _traffic_renderer.show_debug_overlay
	_traffic_renderer.sync_from_sim(_traffic_sim)
	print("[TRAFFIC] DebugOverlay=", _traffic_renderer.show_debug_overlay)
	_sync_traffic_ui()

func _on_traffic_limit_changed(val: float) -> void:
	_traffic_sim.spawner.max_total_spawns = int(roundf(val))
	print("[TRAFFIC] SpawnLimit=", _traffic_sim.spawner.max_total_spawns)
	_sync_traffic_ui()

func _sync_traffic_ui() -> void:
	if _btn_traffic_play == null:
		return
	_btn_traffic_play.set_pressed_no_signal(_traffic_sim.running)
	_btn_traffic_play.text = "Pause (Space)" if _traffic_sim.running else "Play (Space)"
	_btn_traffic_speed.text = "Speed: %.0fx" % _traffic_sim.speed_multiplier
	_btn_traffic_rate.text = "Spawn: %.1f/s" % _traffic_sim.spawner.spawn_rate_per_sec
	var dbg_on: bool = (_traffic_renderer != null and _traffic_renderer.show_debug_overlay)
	_btn_traffic_debug.set_pressed_no_signal(dbg_on)
	_btn_traffic_debug.text = "Debug: %s" % ("ON" if dbg_on else "OFF")
	var lim: int = _traffic_sim.spawner.max_total_spawns
	var lim_str: String = ("%d/%d" % [_traffic_sim.total_spawned, lim]) if lim > 0 else ("%d/inf" % _traffic_sim.total_spawned)
	_traffic_status_label.text = "Cars: %d | Spawned: %s | Cleared: %d | Res: %d | LC: %d" % [
		_traffic_sim.vehicles.size(),
		lim_str,
		_traffic_sim.total_cleared,
		_traffic_sim.reservations.get_active_reservation_count(),
		_traffic_sim.total_lane_changes
	]

func _set_active_tool(tool: ActiveTool) -> void:
	_active_tool = tool
	_draft_points.clear()
	_first_point_guided = false
	_draft_start_snap = null
	_invalidate_preview_cache()
	_dragging_edge = false
	_drag_preview_delta = 0
	_hover_seg_id = ""
	_hover_edge.clear()
	_cancel_connector_drag()
	_hover_conn_junction_id = ""
	_hover_lane_node.clear()
	_hover_connector.clear()
	if tool != ActiveTool.CONNECTOR:
		_edit_junction_id = ""
		_cp_clear_session()
	else:
		_refresh_cp_list()
	if _control_overlay != null:
		_control_overlay.set_tool_active(tool == ActiveTool.SIGNALS)
	if _rules_overlay != null:
		_rules_overlay.set_tool_active(tool == ActiveTool.RULES)
	_sync_tool_buttons()
	_sync_connector_panel()
	print("[TOOL] Active: ", _tool_name(tool))
	_rebuild_visuals()

func _sync_tool_buttons() -> void:
	if _btn_tool_build == null:
		return
	_btn_tool_build.button_pressed = (_active_tool == ActiveTool.BUILD)
	_btn_tool_lane_drag.button_pressed = (_active_tool == ActiveTool.LANE_DRAG)
	_btn_tool_upgrade.button_pressed = (_active_tool == ActiveTool.UPGRADE)
	_btn_tool_flip.button_pressed = (_active_tool == ActiveTool.FLIP)
	_btn_tool_demolish.button_pressed = (_active_tool == ActiveTool.DEMOLISH)
	if _btn_tool_connector != null:
		_btn_tool_connector.button_pressed = (_active_tool == ActiveTool.CONNECTOR)
	if _btn_tool_signals != null:
		_btn_tool_signals.button_pressed = (_active_tool == ActiveTool.SIGNALS)
	if _btn_tool_rules != null:
		_btn_tool_rules.button_pressed = (_active_tool == ActiveTool.RULES)
	if _btn_restrictions != null:
		_btn_restrictions.button_pressed = _restrictions_enabled
		_btn_restrictions.text = "Rules: ON" if _restrictions_enabled else "Rules: OFF"

	if _tool_status_label != null:
		var red_col := Color(1.0, 0.35, 0.35, 1.0)
		if _active_tool == ActiveTool.BUILD and _is_preview_blocked():
			_tool_status_label.text = "[BLOCKED] " + str(_preview_validation.get("reason", "Invalid placement"))
			_tool_status_label.add_theme_color_override("font_color", red_col)
			return
		if (_active_tool == ActiveTool.UPGRADE or _active_tool == ActiveTool.LANE_DRAG) and not _last_edit_block_msg.is_empty():
			_tool_status_label.text = _last_edit_block_msg
			_tool_status_label.add_theme_color_override("font_color", red_col)
			return

		_tool_status_label.remove_theme_color_override("font_color")
		match _active_tool:
			ActiveTool.BUILD:
				var m_name: String = "STRAIGHT"
				var step_hint: String = "Start -> End"
				var step_idx: int = _draft_points.size() + 1
				var needed: int = _required_clicks_for_mode()
				if placement_mode == BezierPlacement.PlacementMode.CURVE:
					m_name = "CURVE"
					step_hint = "Click Start" if step_idx == 1 else ("Click Bend Corner" if step_idx == 2 else "Click End")
				elif placement_mode == BezierPlacement.PlacementMode.S_CURVE:
					m_name = "S-CURVE"
					step_hint = "Click Start" if step_idx == 1 else ("Click Bend 1" if step_idx == 2 else ("Click Bend 2" if step_idx == 3 else "Click End"))
				else:
					step_hint = "Click Start" if step_idx == 1 else "Click End"
				_tool_status_label.text = "BUILD [%s %d/%d: %s] (1=Str, 2=Crv, 3=S-Crv, J=Overlay)" % [m_name, step_idx, needed, step_hint]
			ActiveTool.LANE_DRAG:
				_tool_status_label.text = "Active: LANE DRAG (drag a road's outer edge; opposite edge stays locked)"
			ActiveTool.UPGRADE:
				_tool_status_label.text = "Active: UPGRADE (click segment -> applies '%s')" % road_pattern
			ActiveTool.FLIP:
				_tool_status_label.text = "Active: FLIP (click segment -> reverses F/B lanes)"
			ActiveTool.DEMOLISH:
				_tool_status_label.text = "Active: DEMOLISH (click segment -> deletes it)"
			ActiveTool.CONNECTOR:
				_tool_status_label.text = "Active: CONNECTOR (click Cyan Entry -> click Amber Exit, or click a curve; Right-click cancels)"
			ActiveTool.SIGNALS:
				_tool_status_label.text = "Active: SIGNALS & SIGNS (click Junction -> click Port Badge for Sign, click curves for Phases)"
			ActiveTool.RULES:
				_tool_status_label.text = "Active: RULES (click Segment icon to toggle No-Lane-Change, or click Segment to select; Right-click deselects)"


func _tool_name(tool: ActiveTool) -> String:
	match tool:
		ActiveTool.BUILD:
			return "BUILD"
		ActiveTool.LANE_DRAG:
			return "LANE_DRAG"
		ActiveTool.UPGRADE:
			return "UPGRADE"
		ActiveTool.FLIP:
			return "FLIP"
		ActiveTool.DEMOLISH:
			return "DEMOLISH"
		ActiveTool.CONNECTOR:
			return "CONNECTOR"
		ActiveTool.SIGNALS:
			return "SIGNALS"
		ActiveTool.RULES:
			return "RULES"
	return "UNKNOWN"

func _draw_junction_debug_overlay(node: JunctionNode) -> void:
	var is_conn_edited: bool = (_active_tool == ActiveTool.CONNECTOR and node.id == _edit_junction_id)
	var is_sig_edited: bool = (_active_tool == ActiveTool.SIGNALS and _control_overlay != null and node.id == _control_overlay.get_edit_junction_id())
	var is_being_edited: bool = is_conn_edited or is_sig_edited
	var y_dbg: float = 0.08
	var poly_col: Color = Color(1.0, 0.15, 0.15, 1.0) if node.is_degenerate else Color(0.95, 0.98, 1.0, 1.0)
	if not is_being_edited:
		for poly in _get_node_polys(node):
			var pcount: int = poly.size()
			if pcount >= 3:
				for i in range(pcount):
					var a: Vector3 = Geom2D.to_v3(poly[i], y_dbg)
					var b: Vector3 = Geom2D.to_v3(poly[(i + 1) % pcount], y_dbg)
					_add_line(a, b, poly_col)

	# Draw active lane connection Beziers inside non-edited junctions
	if not is_being_edited:
		var stream_palette: Array[Color] = [
			Color(1.0, 0.62, 0.15, 1.0),
			Color(0.95, 0.35, 0.65, 1.0),
			Color(0.25, 0.95, 0.55, 1.0),
			Color(0.35, 0.85, 1.0, 1.0),
			Color(1.0, 0.92, 0.25, 1.0)
		]
		for conn_item in node.active_lane_connections:
			var conn: Dictionary = conn_item
			var p0: Vector2 = conn["p0"]
			var p1: Vector2 = conn["p1"]
			var p2: Vector2 = conn["p2"]
			var p3: Vector2 = conn["p3"]
			var is_u_turn: bool = bool(conn.get("is_u_turn", false))
			var sid: int = int(conn.get("stream_id", 1))
			var ccol: Color = Color(0.72, 0.45, 1.0, 1.0) if is_u_turn else stream_palette[posmod(sid - 1, stream_palette.size())]
			var steps: int = 22 if is_u_turn else 16
			var prev_v3: Vector3 = Geom2D.to_v3(p0, y_dbg + 0.025)
			for k in range(1, steps + 1):
				var t: float = float(k) / float(steps)
				var pt2: Vector2 = _eval_cubic_2d(p0, p1, p2, p3, t)
				var cur_v3: Vector3 = Geom2D.to_v3(pt2, y_dbg + 0.025)
				_add_line(prev_v3, cur_v3, ccol)
				prev_v3 = cur_v3

	# Cutback mouth bars (yellow) and optional curb apexes (red)
	for rec_item in node.corner_records:
		var rec: Dictionary = rec_item
		if rec.has("l_cut_a") and rec.has("r_cut_a"):
			var la: Vector3 = Geom2D.to_v3(rec["l_cut_a"], y_dbg + 0.01)
			var ra: Vector3 = Geom2D.to_v3(rec["r_cut_a"], y_dbg + 0.01)
			_add_line(la, ra, Color(1.0, 0.92, 0.15, 1.0))

		if bool(rec.get("has_apex", false)):
			var apex_2d: Vector2 = rec["apex"]
			var apex_3: Vector3 = Geom2D.to_v3(apex_2d, y_dbg + 0.02)
			var r0_a_3: Vector3 = Geom2D.to_v3(rec["r0_a"], y_dbg)
			var l0_b_3: Vector3 = Geom2D.to_v3(rec["l0_b"], y_dbg)
			_add_line(r0_a_3, apex_3, Color(0.55, 0.55, 0.6, 1.0))
			_add_line(l0_b_3, apex_3, Color(0.55, 0.55, 0.6, 1.0))
			_add_cross(apex_3, 0.45, Color(1.0, 0.2, 0.2, 1.0))

	# Ports (purple diamonds) and lane anchor arrows
	for pid in node.get_effective_port_ids():
		var port: ConnectionPort = _graph.ports.get(pid)
		if port == null:
			continue
		var p_col: Color = Color(0.85, 0.35, 1.0, 1.0) if port.offset_mode != ConnectionPort.OffsetMode.CENTER else Color(0.55, 0.45, 0.9, 1.0)
		_add_diamond(Vector3(port.world_pos.x, y_dbg + 0.01, port.world_pos.z), 0.55, p_col)

		if not is_being_edited:
			for anchor_item in port.lane_anchors:
				var a_dict: Dictionary = anchor_item
				var apos_2d: Vector2 = a_dict.get("pos", Vector2.ZERO)
				var adir_2d: Vector2 = a_dict.get("dir", Vector2.RIGHT)
				var is_in: bool = bool(a_dict.get("is_incoming", false))
				var acol: Color = Color(0.2, 0.95, 1.0, 1.0) if is_in else Color(1.0, 0.55, 0.15, 1.0)
				var base_3: Vector3 = Geom2D.to_v3(apos_2d, y_dbg + 0.02)
				var dir_3: Vector3 = Vector3(adir_2d.x, 0.0, adir_2d.y).normalized()
				var right_3: Vector3 = dir_3.cross(Vector3.UP).normalized()
				var tip_3: Vector3 = base_3 + dir_3 * 1.1
				_add_line(base_3, tip_3, acol)
				_add_line(tip_3, tip_3 - dir_3 * 0.4 - right_3 * 0.3, acol)
				_add_line(tip_3, tip_3 - dir_3 * 0.4 + right_3 * 0.3, acol)

# ------------------------------------------------------------------
# Map Save / Load Tray (user://saves/*.json)
# ------------------------------------------------------------------

func _setup_saves_tray() -> void:
	if _hud_layer == null:
		return

	_saves_tray_btn = Button.new()
	_saves_tray_btn.text = "Saves Tray"
	_saves_tray_btn.focus_mode = Control.FOCUS_NONE
	_saves_tray_btn.anchor_left = 1.0
	_saves_tray_btn.anchor_right = 1.0
	_saves_tray_btn.offset_left = -120.0
	_saves_tray_btn.offset_right = -12.0
	_saves_tray_btn.offset_top = 268.0
	_saves_tray_btn.grow_horizontal = Control.GROW_DIRECTION_BEGIN
	_saves_tray_btn.visible = true
	_saves_tray_btn.pressed.connect(_set_saves_tray_minimized.bind(false))
	_hud_layer.add_child(_saves_tray_btn)

	_saves_panel = PanelContainer.new()
	_saves_panel.anchor_left = 1.0
	_saves_panel.anchor_right = 1.0
	_saves_panel.offset_left = -228.0
	_saves_panel.offset_right = -12.0
	_saves_panel.offset_top = 268.0
	_saves_panel.grow_horizontal = Control.GROW_DIRECTION_BEGIN
	_saves_panel.visible = false
	_hud_layer.add_child(_saves_panel)

	var vb := VBoxContainer.new()
	vb.add_theme_constant_override("separation", 4)
	_saves_panel.add_child(vb)

	var hdr := HBoxContainer.new()
	vb.add_child(hdr)
	var title := Label.new()
	title.text = "Map Saves"
	title.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	hdr.add_child(title)
	var min_btn := Button.new()
	min_btn.text = "_"
	min_btn.focus_mode = Control.FOCUS_NONE
	min_btn.pressed.connect(_set_saves_tray_minimized.bind(true))
	hdr.add_child(min_btn)

	var save_row := HBoxContainer.new()
	vb.add_child(save_row)
	_save_name_edit = LineEdit.new()
	_save_name_edit.placeholder_text = "Map name..."
	_save_name_edit.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	save_row.add_child(_save_name_edit)
	var btn_save := Button.new()
	btn_save.text = "Save"
	btn_save.focus_mode = Control.FOCUS_NONE
	btn_save.pressed.connect(_on_save_map_pressed)
	save_row.add_child(btn_save)

	_saves_option = OptionButton.new()
	_saves_option.focus_mode = Control.FOCUS_NONE
	_saves_option.clip_text = true
	vb.add_child(_saves_option)

	var act_row := HBoxContainer.new()
	vb.add_child(act_row)
	var btn_load := Button.new()
	btn_load.text = "Load"
	btn_load.focus_mode = Control.FOCUS_NONE
	btn_load.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	btn_load.pressed.connect(_on_load_map_pressed)
	act_row.add_child(btn_load)
	var btn_del := Button.new()
	btn_del.text = "Del"
	btn_del.focus_mode = Control.FOCUS_NONE
	btn_del.pressed.connect(_on_delete_map_pressed)
	act_row.add_child(btn_del)
	var btn_ref := Button.new()
	btn_ref.text = "Refresh"
	btn_ref.focus_mode = Control.FOCUS_NONE
	btn_ref.pressed.connect(_refresh_saves_list.bind(""))
	act_row.add_child(btn_ref)

	_saves_status_label = Label.new()
	_saves_status_label.text = ""
	vb.add_child(_saves_status_label)

	_refresh_saves_list()


func _set_saves_tray_minimized(minimized: bool) -> void:
	if _saves_panel != null:
		_saves_panel.visible = not minimized
	if _saves_tray_btn != null:
		_saves_tray_btn.visible = minimized
	if not minimized:
		_refresh_saves_list()


func _refresh_saves_list(select_file_id: String = "") -> void:
	if _saves_option == null:
		return
	var prev_id: String = select_file_id
	if prev_id.is_empty() and _saves_option.selected >= 0 and _saves_option.selected < _saves_items.size():
		prev_id = str(_saves_items[_saves_option.selected].get("file_id", ""))

	_saves_items = NetworkSerializer.list_saves()
	_saves_option.clear()
	var sel_idx: int = -1
	for i in range(_saves_items.size()):
		var item: Dictionary = _saves_items[i]
		_saves_option.add_item(str(item.get("name", "?")), i)
		if str(item.get("file_id", "")) == prev_id:
			sel_idx = i
	if not _saves_items.is_empty():
		_saves_option.select(sel_idx if sel_idx >= 0 else 0)


func _capture_sim_settings() -> Dictionary:
	return {
		"spawn_rate_per_sec": _traffic_sim.spawner.spawn_rate_per_sec,
		"max_total_spawns": _traffic_sim.spawner.max_total_spawns,
		"speed_multiplier": _traffic_sim.speed_multiplier
	}


func _capture_camera_state() -> Dictionary:
	if _orbit_cam == null:
		return {}
	return {
		"pivot": _orbit_cam._pivot,
		"yaw": _orbit_cam._yaw,
		"pitch": _orbit_cam._pitch,
		"distance": _orbit_cam._distance
	}


func _apply_loaded_map_payload(payload: Dictionary) -> bool:
	_draft_points.clear()
	_first_point_guided = false
	_draft_start_snap = null
	_invalidate_preview_cache()
	_dragging_edge = false
	_drag_preview_delta = 0
	_hover_seg_id = ""
	_hover_edge.clear()
	_cancel_connector_drag()
	_edit_junction_id = ""
	_hover_conn_junction_id = ""
	_hover_lane_node.clear()
	_hover_connector.clear()
	_cp_clear_session()

	if not NetworkSerializer.apply_payload_to_graph(_graph, payload):
		return false

	_traffic_sim.running = false
	_traffic_sim.clear_vehicles()
	var sim_cfg: Dictionary = payload.get("sim", {}) if typeof(payload.get("sim", {})) == TYPE_DICTIONARY else {}
	if not sim_cfg.is_empty():
		_traffic_sim.spawner.spawn_rate_per_sec = maxf(0.0, float(sim_cfg.get("spawn_rate_per_sec", 2.0)))
		_traffic_sim.spawner.max_total_spawns = maxi(0, int(sim_cfg.get("max_total_spawns", 0)))
		_traffic_sim.speed_multiplier = clampf(float(sim_cfg.get("speed_multiplier", 1.0)), 0.1, 20.0)
		if _spin_traffic_limit != null:
			_spin_traffic_limit.set_value_no_signal(float(_traffic_sim.spawner.max_total_spawns))

	var cam_cfg: Dictionary = payload.get("camera", {}) if typeof(payload.get("camera", {})) == TYPE_DICTIONARY else {}
	if _orbit_cam != null and not cam_cfg.is_empty():
		_orbit_cam._pivot = cam_cfg.get("pivot", _orbit_cam._pivot)
		_orbit_cam._yaw = float(cam_cfg.get("yaw", _orbit_cam._yaw))
		_orbit_cam._pitch = float(cam_cfg.get("pitch", _orbit_cam._pitch))
		_orbit_cam._distance = clampf(
			float(cam_cfg.get("distance", _orbit_cam._distance)),
			_orbit_cam.min_distance,
			_orbit_cam.max_distance
		)
		_orbit_cam._apply()

	_validate_edit_junction()
	_sync_connector_panel()
	if _control_overlay != null:
		_control_overlay.on_graph_replaced_or_undone()
	if _rules_overlay != null:
		_rules_overlay.on_graph_replaced_or_undone()
	_notify_traffic_graph_changed()
	_rebuild_visuals()
	return true


func _on_save_map_pressed() -> void:
	var raw_name: String = _save_name_edit.text.strip_edges()
	if raw_name.is_empty():
		_saves_status_label.text = "Enter a map name"
		return
	var res: Dictionary = NetworkSerializer.save_to_file(
		_graph,
		raw_name,
		_capture_sim_settings(),
		_capture_camera_state()
	)
	if bool(res.get("ok", false)):
		_saves_status_label.text = "Saved '%s'" % str(res.get("name", raw_name))
		_refresh_saves_list(str(res.get("name", "")))
	else:
		_saves_status_label.text = "Save failed"
		print("[SAVE] Error: ", str(res.get("error", "")))


func _on_load_map_pressed() -> void:
	if _saves_option == null or _saves_items.is_empty():
		_saves_status_label.text = "No saves found"
		return
	var idx: int = _saves_option.selected
	if idx < 0 or idx >= _saves_items.size():
		return
	var entry: Dictionary = _saves_items[idx]
	var path: String = str(entry.get("path", ""))
	var res: Dictionary = NetworkSerializer.load_from_path(path)
	if not bool(res.get("ok", false)):
		_saves_status_label.text = "Load failed"
		print("[LOAD] Error: ", str(res.get("error", "")))
		return
	var payload: Dictionary = res.get("payload", {})
	if _apply_loaded_map_payload(payload):
		_saves_status_label.text = "Loaded '%s'" % str(entry.get("name", ""))
		_save_name_edit.text = str(entry.get("name", ""))
		print("[LOAD] Loaded '", str(entry.get("name", "")), "' | ", _graph.debug_summary())
	else:
		_saves_status_label.text = "Invalid save data"


func _on_delete_map_pressed() -> void:
	if _saves_option == null or _saves_items.is_empty():
		return
	var idx: int = _saves_option.selected
	if idx < 0 or idx >= _saves_items.size():
		return
	var entry: Dictionary = _saves_items[idx]
	var file_id: String = str(entry.get("file_id", ""))
	var res: Dictionary = NetworkSerializer.delete_save(file_id)
	if bool(res.get("ok", false)):
		_saves_status_label.text = "Deleted '%s'" % str(entry.get("name", ""))
	else:
		_saves_status_label.text = "Delete failed"
	_refresh_saves_list()


# ------------------------------------------------------------------
# Connector Tool Junction Presets (Save / Apply / Live Rotate & Flip)
# ------------------------------------------------------------------

func _setup_connector_preset_row() -> void:
	if _conn_panel == null or _conn_panel.get_child_count() == 0:
		return
	var c_vbox: VBoxContainer = _conn_panel.get_child(0) as VBoxContainer
	if c_vbox == null:
		return

	_cp_box = VBoxContainer.new()
	_cp_box.add_theme_constant_override("separation", 3)
	_cp_box.visible = false
	c_vbox.add_child(_cp_box)

	var row1 := HBoxContainer.new()
	row1.add_theme_constant_override("separation", 4)
	_cp_box.add_child(row1)

	var lbl := Label.new()
	lbl.text = "Preset:"
	row1.add_child(lbl)

	_cp_name_edit = LineEdit.new()
	_cp_name_edit.placeholder_text = "Name..."
	_cp_name_edit.custom_minimum_size = Vector2(96.0, 0.0)
	row1.add_child(_cp_name_edit)

	var btn_save := Button.new()
	btn_save.focus_mode = Control.FOCUS_NONE
	btn_save.text = "Save"
	btn_save.pressed.connect(_on_cp_save_pressed)
	row1.add_child(btn_save)

	_cp_option = OptionButton.new()
	_cp_option.focus_mode = Control.FOCUS_NONE
	_cp_option.custom_minimum_size = Vector2(150.0, 0.0)
	_cp_option.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	_cp_option.clip_text = true
	_cp_option.item_selected.connect(_on_cp_selected)
	row1.add_child(_cp_option)

	_cp_btn_delete = Button.new()
	_cp_btn_delete.focus_mode = Control.FOCUS_NONE
	_cp_btn_delete.text = "Del"
	_cp_btn_delete.pressed.connect(_on_cp_delete_pressed)
	row1.add_child(_cp_btn_delete)

	var row2 := HBoxContainer.new()
	row2.add_theme_constant_override("separation", 4)
	_cp_box.add_child(row2)

	_cp_scope_option = OptionButton.new()
	_cp_scope_option.focus_mode = Control.FOCUS_NONE
	_cp_scope_option.add_item("Lanes Only", 0)
	_cp_scope_option.add_item("Both", 1)
	_cp_scope_option.add_item("Signals Only", 2)
	_cp_scope_option.select(0)
	_cp_scope_option.item_selected.connect(_on_cp_scope_changed)
	row2.add_child(_cp_scope_option)

	_cp_btn_apply = Button.new()
	_cp_btn_apply.focus_mode = Control.FOCUS_NONE
	_cp_btn_apply.text = "Apply"
	_cp_btn_apply.pressed.connect(_on_cp_apply_pressed)
	row2.add_child(_cp_btn_apply)

	_cp_btn_rotate = Button.new()
	_cp_btn_rotate.focus_mode = Control.FOCUS_NONE
	_cp_btn_rotate.text = "Rotate"
	_cp_btn_rotate.pressed.connect(_on_cp_rotate_pressed)
	row2.add_child(_cp_btn_rotate)

	_cp_btn_flip = Button.new()
	_cp_btn_flip.focus_mode = Control.FOCUS_NONE
	_cp_btn_flip.text = "Flip"
	_cp_btn_flip.pressed.connect(_on_cp_flip_pressed)
	row2.add_child(_cp_btn_flip)

	_cp_status_label = Label.new()
	_cp_status_label.text = ""
	_cp_status_label.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	row2.add_child(_cp_status_label)

	_refresh_cp_list()


func _refresh_cp_list(select_file_id: String = "") -> void:
	if _cp_option == null:
		return
	var prev_id: String = select_file_id
	if prev_id.is_empty():
		var cur_entry: Dictionary = _get_selected_cp_entry()
		prev_id = str(cur_entry.get("file_id", ""))

	_cp_items = JunctionPreset.list_presets()
	_cp_option.clear()
	var sel_idx: int = -1
	for i in range(_cp_items.size()):
		var item: Dictionary = _cp_items[i]
		_cp_option.add_item(str(item.get("name", "?")), i)
		if str(item.get("file_id", "")) == prev_id:
			sel_idx = i
	if not _cp_items.is_empty():
		_cp_option.select(sel_idx if sel_idx >= 0 else 0)
	_cp_last_node_id = ""


func _get_selected_cp_entry() -> Dictionary:
	if _cp_option == null or _cp_items.is_empty():
		return {}
	var idx: int = _cp_option.selected
	if idx < 0 or idx >= _cp_items.size():
		return {}
	return _cp_items[idx]


func _cp_clear_session() -> void:
	_cp_session_active = false
	_cp_session_node_id = ""
	_cp_session_preset.clear()
	_cp_session_pre_dict.clear()
	_cp_last_applied_sig = ""


func _sync_cp_row(node: JunctionNode) -> void:
	if _cp_option == null or node == null:
		return

	var node_changed: bool = (_cp_last_node_id != node.id)
	for i in range(_cp_items.size()):
		var item: Dictionary = _cp_items[i]
		var preset_d: Dictionary = item.get("preset", {})
		var orients: Array[Dictionary] = JunctionPreset.find_valid_orientations(preset_d, node, _graph)
		var mark: String = "[ok]" if not orients.is_empty() else "[x]"
		var legs_n: int = int(item.get("leg_count", 0))
		_cp_option.set_item_text(i, "%s %s (%dL)" % [mark, str(item.get("name", "?")), legs_n])

	var entry: Dictionary = _get_selected_cp_entry()
	if entry.is_empty():
		_cp_valid_orients.clear()
		_cp_btn_apply.disabled = true
		_cp_btn_rotate.disabled = true
		_cp_btn_flip.disabled = true
		_cp_btn_delete.disabled = true
		_cp_status_label.text = _cp_status_text if not _cp_status_text.is_empty() else "No presets"
		_cp_status_text = ""
		_cp_last_node_id = node.id
		return

	var preset: Dictionary = entry.get("preset", {})
	_cp_valid_orients = JunctionPreset.find_valid_orientations(preset, node, _graph)
	if node_changed or _cp_orient_idx >= _cp_valid_orients.size():
		_cp_orient_idx = 0

	var has_fit: bool = not _cp_valid_orients.is_empty()
	_cp_btn_apply.disabled = not has_fit
	_cp_btn_rotate.disabled = (_cp_valid_orients.size() <= 1)
	_cp_btn_flip.disabled = not _cp_has_both_mirror_modes(_cp_valid_orients)
	_cp_btn_delete.disabled = false

	if has_fit:
		var o: Dictionary = _cp_valid_orients[_cp_orient_idx]
		var flip_tag: String = " Flip" if bool(o.get("mirrored", false)) else ""
		var live_tag: String = " *" if (_cp_session_active and _cp_session_node_id == node.id) else ""
		_cp_status_label.text = "Fit %d/%d%s%s" % [_cp_orient_idx + 1, _cp_valid_orients.size(), flip_tag, live_tag]
	else:
		_cp_status_label.text = _cp_status_text if not _cp_status_text.is_empty() else "No match"
	_cp_status_text = ""
	_cp_last_node_id = node.id


func _cp_has_both_mirror_modes(orients: Array[Dictionary]) -> bool:
	var saw_normal: bool = false
	var saw_mirrored: bool = false
	for o in orients:
		if bool(o.get("mirrored", false)):
			saw_mirrored = true
		else:
			saw_normal = true
	return saw_normal and saw_mirrored


func _cp_get_scope_flags() -> Dictionary:
	var idx: int = _cp_scope_option.selected if _cp_scope_option != null else 0
	if idx == 1:
		return {"lanes": true, "controls": true}
	if idx == 2:
		return {"lanes": false, "controls": true}
	return {"lanes": true, "controls": false}


func _cp_restore_pre_state(node: JunctionNode, pre_dict: Dictionary, solve_if_uturn_changed: bool) -> void:
	if node == null or pre_dict.is_empty():
		return
	var restored: JunctionNode = JunctionNode.from_dict(pre_dict)
	var uturn_changed: bool = (node.allow_u_turns != restored.allow_u_turns)
	node.manual_overrides = restored.manual_overrides.duplicate(true)
	node.has_manual_overrides = restored.has_manual_overrides
	node.port_signs = restored.port_signs.duplicate(true)
	node.allow_enter_blocked = restored.allow_enter_blocked
	node.allow_u_turns = restored.allow_u_turns
	node.lights_enabled = restored.lights_enabled
	node.signal_is_smart = restored.signal_is_smart
	node.signal_cycle_offset = restored.signal_cycle_offset
	node.has_custom_signal_plan = restored.has_custom_signal_plan
	node.always_green_conns = restored.always_green_conns.duplicate()
	node.signal_phases = restored.signal_phases.duplicate(true)
	if solve_if_uturn_changed and uturn_changed:
		JunctionSolver.solve_junction(node, _graph)


func _on_cp_save_pressed() -> void:
	var node: JunctionNode = _graph.nodes.get(_edit_junction_id) if not _edit_junction_id.is_empty() else null
	if node == null:
		return
	if node.get_effective_port_ids().size() < 2:
		_cp_status_text = "Need 2+ legs"
		_sync_cp_row(node)
		return
	var raw_name: String = _cp_name_edit.text.strip_edges()
	if raw_name.is_empty():
		_cp_status_text = "Enter name"
		_sync_cp_row(node)
		return
	var captured: Dictionary = JunctionPreset.capture_from_node(node, _graph, raw_name)
	if captured.is_empty():
		_cp_status_text = "Save failed"
		_sync_cp_row(node)
		return
	var res: Dictionary = JunctionPreset.save_preset(captured, raw_name)
	if bool(res.get("ok", false)):
		_cp_status_text = "Saved!"
		_refresh_cp_list(str(res.get("file_id", "")))
		_cp_name_edit.text = ""
		if _control_overlay != null:
			_control_overlay.refresh_presets()
	else:
		_cp_status_text = "Save err"
	_sync_cp_row(node)


func _on_cp_delete_pressed() -> void:
	var entry: Dictionary = _get_selected_cp_entry()
	if entry.is_empty():
		return
	JunctionPreset.delete_preset(str(entry.get("file_id", "")))
	_cp_clear_session()
	_refresh_cp_list()
	_cp_status_text = "Deleted"
	if _control_overlay != null:
		_control_overlay.refresh_presets()
	var node: JunctionNode = _graph.nodes.get(_edit_junction_id) if not _edit_junction_id.is_empty() else null
	if node != null:
		_sync_cp_row(node)


func _on_cp_selected(_index: int) -> void:
	_cp_clear_session()
	_cp_orient_idx = 0
	var node: JunctionNode = _graph.nodes.get(_edit_junction_id) if not _edit_junction_id.is_empty() else null
	if node != null:
		_sync_cp_row(node)


func _on_cp_scope_changed(_index: int) -> void:
	_cp_clear_session()
	var node: JunctionNode = _graph.nodes.get(_edit_junction_id) if not _edit_junction_id.is_empty() else null
	if node != null:
		_sync_cp_row(node)


func _on_cp_apply_pressed() -> void:
	var node: JunctionNode = _graph.nodes.get(_edit_junction_id) if not _edit_junction_id.is_empty() else null
	var entry: Dictionary = _get_selected_cp_entry()
	if node == null or entry.is_empty():
		return
	var preset: Dictionary = entry.get("preset", {})
	_cp_valid_orients = JunctionPreset.find_valid_orientations(preset, node, _graph)
	if _cp_valid_orients.is_empty():
		_cp_status_text = "No match"
		_sync_cp_row(node)
		return
	if _cp_orient_idx >= _cp_valid_orients.size():
		_cp_orient_idx = 0

	var scope: Dictionary = _cp_get_scope_flags()
	var cur_sig: String = var_to_str(node.to_dict())
	var reuse_session: bool = (
		_cp_session_active
		and _cp_session_node_id == node.id
		and cur_sig == _cp_last_applied_sig
	)

	if not reuse_session:
		_graph.push_undo_snapshot()
		_cp_session_pre_dict = node.to_dict().duplicate(true)
	else:
		_cp_restore_pre_state(node, _cp_session_pre_dict, not bool(scope["lanes"]))

	_cp_session_active = true
	_cp_session_node_id = node.id
	_cp_session_preset = preset.duplicate(true)
	_cp_session_apply_lanes = bool(scope["lanes"])
	_cp_session_apply_controls = bool(scope["controls"])
	_apply_cp_session_orientation(node)


func _on_cp_rotate_pressed() -> void:
	var node: JunctionNode = _graph.nodes.get(_edit_junction_id) if not _edit_junction_id.is_empty() else null
	if node == null or _cp_valid_orients.size() <= 1:
		return
	var cur_mirrored: bool = bool(_cp_valid_orients[_cp_orient_idx].get("mirrored", false))
	var next_idx: int = -1
	for step in range(1, _cp_valid_orients.size() + 1):
		var cand: int = (_cp_orient_idx + step) % _cp_valid_orients.size()
		if bool(_cp_valid_orients[cand].get("mirrored", false)) == cur_mirrored:
			next_idx = cand
			break
	if next_idx < 0:
		next_idx = (_cp_orient_idx + 1) % _cp_valid_orients.size()
	_cp_orient_idx = next_idx

	if _cp_session_active and _cp_session_node_id == node.id:
		var cur_sig: String = var_to_str(node.to_dict())
		if cur_sig != _cp_last_applied_sig:
			_graph.push_undo_snapshot()
			_cp_session_pre_dict = node.to_dict().duplicate(true)
		else:
			_cp_restore_pre_state(node, _cp_session_pre_dict, not _cp_session_apply_lanes)
		_apply_cp_session_orientation(node)
	else:
		_sync_cp_row(node)


func _on_cp_flip_pressed() -> void:
	var node: JunctionNode = _graph.nodes.get(_edit_junction_id) if not _edit_junction_id.is_empty() else null
	if node == null or not _cp_has_both_mirror_modes(_cp_valid_orients):
		return
	var target_mirrored: bool = not bool(_cp_valid_orients[_cp_orient_idx].get("mirrored", false))
	var found_idx: int = -1
	for i in range(_cp_valid_orients.size()):
		if bool(_cp_valid_orients[i].get("mirrored", false)) == target_mirrored:
			found_idx = i
			break
	if found_idx < 0:
		return
	_cp_orient_idx = found_idx

	if _cp_session_active and _cp_session_node_id == node.id:
		var cur_sig: String = var_to_str(node.to_dict())
		if cur_sig != _cp_last_applied_sig:
			_graph.push_undo_snapshot()
			_cp_session_pre_dict = node.to_dict().duplicate(true)
		else:
			_cp_restore_pre_state(node, _cp_session_pre_dict, not _cp_session_apply_lanes)
		_apply_cp_session_orientation(node)
	else:
		_sync_cp_row(node)


func _apply_cp_session_orientation(node: JunctionNode) -> void:
	if node == null or _cp_valid_orients.is_empty():
		return
	var o: Dictionary = _cp_valid_orients[_cp_orient_idx]
	var res: Dictionary = JunctionPreset.apply_to_node(
		_cp_session_preset,
		node,
		_graph,
		int(o.get("rotation", 0)),
		bool(o.get("mirrored", false)),
		_cp_session_apply_lanes,
		_cp_session_apply_controls
	)
	if bool(res.get("ok", false)):
		_cp_last_applied_sig = var_to_str(node.to_dict())
		_hover_connector.clear()
		_cancel_connector_drag()
		_sync_connector_panel()
		_notify_traffic_graph_changed()
		_rebuild_visuals()
	else:
		_cp_status_text = "Failed"
		_sync_cp_row(node)
