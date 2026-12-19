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
	DEMOLISH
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

func _ready() -> void:
	_setup_lighting_and_ground()
	_setup_camera()
	_setup_ui_trays()
	_seed_sample_network()

	_mesh_instance.mesh = _line_mesh
	var mat := StandardMaterial3D.new()
	mat.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	mat.vertex_color_use_as_albedo = true
	_mesh_instance.material_override = mat
	add_child(_mesh_instance)

	_sync_snap_buttons()
	_sync_tool_buttons()
	_log_snap_status()
	_rebuild_visuals()

func _unhandled_input(event: InputEvent) -> void:
	if event is InputEventKey and event.pressed and not event.echo:
		var k_event: InputEventKey = event
		if k_event.ctrl_pressed and k_event.keycode == KEY_Z:
			if k_event.shift_pressed:
				if _graph.redo():
					print("[REDO] ", _graph.debug_summary())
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
				print("[UNDO] Removed draft point. Remaining: ", _draft_points.size())
				_rebuild_visuals()
			elif _graph.undo():
				print("[UNDO] ", _graph.debug_summary())
				_rebuild_visuals()
			return
		elif k_event.ctrl_pressed and k_event.keycode == KEY_Y:
			if _graph.redo():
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
				KEY_1:
					placement_mode = BezierPlacement.PlacementMode.STRAIGHT
					_draft_points.clear()
					_first_point_guided = false
					print("[MODE] STRAIGHT (2 clicks: Start -> End)")
					_rebuild_visuals()
				KEY_2:
					placement_mode = BezierPlacement.PlacementMode.CURVE
					_draft_points.clear()
					_first_point_guided = false
					print("[MODE] CURVE (3 clicks: Start -> Bend -> End)")
					_rebuild_visuals()
				KEY_3:
					placement_mode = BezierPlacement.PlacementMode.S_CURVE
					_draft_points.clear()
					_first_point_guided = false
					print("[MODE] S_CURVE (4 clicks: Start -> Bend1 -> Bend2 -> End)")
					_rebuild_visuals()
				KEY_P:
					print("[GRAPH] ", _graph.debug_summary())
				KEY_TAB:
					_log_snap_status()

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
				if _current_snap.label != _last_logged_snap:
					_last_logged_snap = _current_snap.label
					print("[SNAP] ", _current_snap.label, " @ ", _current_snap.position)
			elif _active_tool == ActiveTool.LANE_DRAG:
				if _dragging_edge:
					_update_edge_drag_preview(hit_pos)
				else:
					_hover_edge = _pick_nearest_edge(hit_pos, 2.8)
					_hover_seg_id = str(_hover_edge.get("seg_id", ""))
			else:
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
					_handle_left_click(_current_snap.position)
				else:
					_handle_tool_left_click(hit_pos)
				_rebuild_visuals()

		elif not b_event.pressed and b_event.button_index == MOUSE_BUTTON_LEFT:
			if _active_tool == ActiveTool.LANE_DRAG and _dragging_edge:
				if _drag_preview_delta != 0:
					_graph.push_undo_snapshot()
					var res: Dictionary = RoadEditOps.drag_edge_lanes(
						_graph, _drag_seg_id, _drag_edge_side, _drag_preview_delta
					)
					var seg_after: RoadSegment = _graph.segments.get(_drag_seg_id)
					var new_pat: String = seg_after.road_type.pattern if (seg_after != null and seg_after.road_type != null) else "?"
					print("[LANE DRAG] Committed ", _drag_seg_id, " ok=", bool(res.get("ok", false)),
						" actual_delta=", int(res.get("actual_delta", 0)),
						" pattern=", new_pat, " | ", _graph.debug_summary())
				else:
					print("[LANE DRAG] No lane change (delta=0)")
				_dragging_edge = false
				_drag_preview_delta = 0
				_rebuild_visuals()

		elif b_event.pressed and b_event.button_index == MOUSE_BUTTON_RIGHT:
			if _active_tool == ActiveTool.LANE_DRAG and _dragging_edge:
				_dragging_edge = false
				_drag_preview_delta = 0
				print("[LANE DRAG] Cancelled")
				_rebuild_visuals()
			elif _active_tool == ActiveTool.BUILD and _draft_points.size() > 0:
				if _draft_points.size() == 1 or placement_mode == BezierPlacement.PlacementMode.STRAIGHT:
					_draft_points.clear()
					_first_point_guided = false
					print("[BUILD] Cancelled active placement")
				else:
					_draft_points.pop_back()
					if _draft_points.is_empty():
						_first_point_guided = false
					print("[BUILD] Stepped back one point. Remaining draft points: ", _draft_points.size())
				_rebuild_visuals()

func _handle_left_click(pt: Vector3) -> void:
	var clean_pt: Vector3 = Vector3(pt.x, 0.05, pt.z)
	if _draft_points.size() > 0:
		var prev: Vector3 = _draft_points[_draft_points.size() - 1]
		if prev.distance_to(clean_pt) < 1.0:
			print("[WARN] Point too close to previous point (<1.0m), ignored")
			return

	if _draft_points.is_empty():
		_first_point_guided = false
		_first_point_guide_dir = Vector3.ZERO
		if _current_snap.snap_type == SnapResult.SnapType.GUIDELINE:
			var g_vec: Vector3 = _current_snap.guide_end - _current_snap.guide_start
			g_vec.y = 0.0
			if g_vec.length_squared() > 0.0001:
				_first_point_guided = true
				_first_point_guide_dir = g_vec.normalized()
				print("[GUIDE1] Captured guideline dir for 2nd point: ", _first_point_guide_dir)

	_draft_points.append(clean_pt)
	var needed: int = _required_clicks_for_mode()
	print("[BUILD] Point ", _draft_points.size(), "/", needed, " set @ ", clean_pt)

	if _draft_points.size() == 2 and placement_mode == BezierPlacement.PlacementMode.S_CURVE:
		print("[PREVIEW] Now showing SIMPLE CURVE until 3rd click")
	elif _draft_points.size() == 3 and placement_mode == BezierPlacement.PlacementMode.S_CURVE:
		print("[PREVIEW] Now showing S-CURVE until 4th click")
	elif _draft_points.size() == 2 and placement_mode == BezierPlacement.PlacementMode.CURVE:
		print("[PREVIEW] Now showing CURVE until 3rd click")

	if _draft_points.size() < needed:
		return

	var start_pos: Vector3 = _draft_points[0]
	var end_pos: Vector3 = _draft_points[_draft_points.size() - 1]
	if start_pos.distance_to(end_pos) < 1.0:
		print("[WARN] Segment too short (<1.0m), ignored")
		_draft_points.clear()
		_first_point_guided = false
		return

	_graph.push_undo_snapshot()
	var start_id: String = _graph.ensure_node_at(start_pos)
	var end_id: String = _graph.ensure_node_at(end_pos)
	var rt: RoadType = RoadType.from_pattern(road_pattern, lane_width)
	var ctrl: Dictionary = BezierPlacement.build_from_click_points(_draft_points, placement_mode, bend_offset)
	var p0: Vector3 = ctrl.get("p0", start_pos)
	var p1: Vector3 = ctrl.get("p1", start_pos)
	var p2: Vector3 = ctrl.get("p2", end_pos)
	var p3: Vector3 = ctrl.get("p3", end_pos)

	var seg: RoadSegment = _graph.add_segment_between_nodes(start_id, end_id, p0, p1, p2, p3, rt)
	if seg != null:
		var start_node: JunctionNode = _graph.nodes.get(start_id)
		var end_node: JunctionNode = _graph.nodes.get(end_id)
		var s_kind: String = start_node.kind_label() if start_node != null else "?"
		var e_kind: String = end_node.kind_label() if end_node != null else "?"
		print("[GRAPH] Created ", seg.id, " (", start_id, "[", s_kind, "] -> ", end_id, "[", e_kind, "]) len=", snappedf(seg.get_length(), 0.01), "m pattern=", rt.pattern)
		print("[GRAPH] ", _graph.debug_summary())

	_draft_points.clear()
	_first_point_guided = false
			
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

func _setup_ui_trays() -> void:
	var layer := CanvasLayer.new()
	layer.name = "DebugHUD"
	add_child(layer)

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

	var presets: Array[String] = ["F", "B", "FF", "FFFFBBB", "BF", "FFBF"]
	for pat in presets:
		var p_btn := Button.new()
		p_btn.text = pat
		p_btn.pressed.connect(_on_select_pattern.bind(pat))
		r_vbox.add_child(p_btn)

	_custom_pattern_edit = LineEdit.new()
	_custom_pattern_edit.placeholder_text = "Custom e.g. FFB"
	_custom_pattern_edit.text = road_pattern
	r_vbox.add_child(_custom_pattern_edit)

	var apply_btn := Button.new()
	apply_btn.text = "Apply Custom"
	apply_btn.pressed.connect(_on_apply_custom_pattern)
	r_vbox.add_child(apply_btn)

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

func _set_road_tray_minimized(minimized: bool) -> void:
	_road_panel.visible = not minimized
	_road_tray_btn.visible = minimized

func _set_snap_tray_minimized(minimized: bool) -> void:
	_snap_panel.visible = not minimized
	_snap_tray_btn.visible = minimized
	
func _set_tools_tray_minimized(minimized: bool) -> void:
	_tools_panel.visible = not minimized
	_tools_tray_btn.visible = minimized

func _set_active_tool(tool: ActiveTool) -> void:
	_active_tool = tool
	_draft_points.clear()
	_first_point_guided = false
	_dragging_edge = false
	_drag_preview_delta = 0
	_hover_seg_id = ""
	_hover_edge.clear()
	_sync_tool_buttons()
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
	if _tool_status_label != null:
		match _active_tool:
			ActiveTool.BUILD:
				_tool_status_label.text = "Active: BUILD (1=Straight, 2=Curve, 3=S-Curve)"
			ActiveTool.LANE_DRAG:
				_tool_status_label.text = "Active: LANE DRAG (drag a road's outer edge; opposite edge stays locked)"
			ActiveTool.UPGRADE:
				_tool_status_label.text = "Active: UPGRADE (click segment -> applies '%s')" % road_pattern
			ActiveTool.FLIP:
				_tool_status_label.text = "Active: FLIP (click segment -> reverses F/B lanes)"
			ActiveTool.DEMOLISH:
				_tool_status_label.text = "Active: DEMOLISH (click segment -> deletes it)"
				
func _on_select_pattern(pat: String) -> void:
	road_pattern = pat
	_custom_pattern_edit.text = pat
	print("[ROAD] Selected pattern: ", road_pattern)
	_rebuild_visuals()
	_sync_tool_buttons()

func _on_apply_custom_pattern() -> void:
	var cleaned: String = _custom_pattern_edit.text.strip_edges().to_upper()
	if not cleaned.is_empty():
		road_pattern = cleaned
		print("[ROAD] Applied custom pattern: ", road_pattern)
		_rebuild_visuals()
		_sync_tool_buttons()

func _on_toggle_all() -> void:
	_snap_config.all_enabled = _btn_all.button_pressed
	_sync_snap_buttons()
	_log_snap_status()

func _on_toggle_mode(mode_key: String) -> void:
	_snap_config.all_enabled = false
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
	_sync_snap_buttons()
	_log_snap_status()

func _sync_snap_buttons() -> void:
	_btn_all.button_pressed = _snap_config.all_enabled
	_btn_all.text = "All: %s" % ("ON" if _snap_config.all_enabled else "OFF")

	var n_on: bool = _snap_config.all_enabled or _snap_config.node_enabled
	var l_on: bool = _snap_config.all_enabled or _snap_config.lane_enabled
	var s_on: bool = _snap_config.all_enabled or _snap_config.segment_enabled
	var a_on: bool = _snap_config.all_enabled or _snap_config.angle_enabled
	var g_on: bool = _snap_config.all_enabled or _snap_config.guideline_enabled

	_btn_node.button_pressed = n_on
	_btn_node.text = "Node: %s" % ("ON" if n_on else "OFF")

	_btn_lane.button_pressed = l_on
	_btn_lane.text = "Lane: %s" % ("ON" if l_on else "OFF")

	_btn_seg.button_pressed = s_on
	_btn_seg.text = "Segment: %s" % ("ON" if s_on else "OFF")

	_btn_angle.button_pressed = a_on
	_btn_angle.text = "Angle: %s" % ("ON" if a_on else "OFF")

	_btn_guide.button_pressed = g_on
	_btn_guide.text = "Guidelines: %s" % ("ON" if g_on else "OFF")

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
	return "UNKNOWN"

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
			_drag_template_width = lanes_arr[0].width if side_enum == RoadEditOps.EdgeSide.LEFT else lanes_arr[lanes_arr.size() - 1].width
			_drag_preview_delta = 0
			_dragging_edge = true
			var side_label: String = "LEFT" if side_enum == RoadEditOps.EdgeSide.LEFT else "RIGHT"
			print("[LANE DRAG] Started on ", seg_id, " ", side_label, " edge (width=", _drag_template_width, "m)")

		ActiveTool.UPGRADE:
			var picked_u: Dictionary = _pick_nearest_segment(hit_pos)
			if picked_u.is_empty():
				return
			var uid: String = str(picked_u.get("seg_id", ""))
			_graph.push_undo_snapshot()
			if RoadEditOps.upgrade_road_type(_graph, uid, road_pattern, lane_width):
				print("[UPGRADE] ", uid, " -> pattern=", road_pattern, " | ", _graph.debug_summary())

		ActiveTool.FLIP:
			var picked_f: Dictionary = _pick_nearest_segment(hit_pos)
			if picked_f.is_empty():
				return
			var fid: String = str(picked_f.get("seg_id", ""))
			_graph.push_undo_snapshot()
			if RoadEditOps.reverse_road_direction(_graph, fid):
				var fseg: RoadSegment = _graph.segments.get(fid)
				var fpat: String = fseg.road_type.pattern if (fseg != null and fseg.road_type != null) else "?"
				print("[FLIP] ", fid, " -> pattern=", fpat, " | ", _graph.debug_summary())

		ActiveTool.DEMOLISH:
			var picked_d: Dictionary = _pick_nearest_segment(hit_pos)
			if picked_d.is_empty():
				return
			var did: String = str(picked_d.get("seg_id", ""))
			_graph.push_undo_snapshot()
			if RoadEditOps.demolish_segment(_graph, did):
				_hover_seg_id = ""
				print("[DEMOLISH] Removed ", did, " | ", _graph.debug_summary())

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

func _rebuild_visuals() -> void:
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

	for s_item in _graph.segments.values():
		var seg: RoadSegment = s_item
		var p0: Vector3 = seg.p0
		var p1: Vector3 = seg.p1
		var p2: Vector3 = seg.p2
		var p3: Vector3 = seg.p3
		var rt: RoadType = seg.road_type
		var samples: int = 28

		var is_hovered: bool = (seg.id == _hover_seg_id) and (_active_tool != ActiveTool.BUILD) and (_active_tool != ActiveTool.LANE_DRAG)
		var center_col: Color = Color(1.0, 0.85, 0.25, 1.0)
		if is_hovered:
			if _active_tool == ActiveTool.DEMOLISH:
				center_col = Color(1.0, 0.2, 0.2, 1.0)
			elif _active_tool == ActiveTool.UPGRADE:
				center_col = Color(0.4, 1.0, 0.5, 1.0)
			elif _active_tool == ActiveTool.FLIP:
				center_col = Color(1.0, 0.5, 1.0, 1.0)

		var center_pts: PackedVector3Array = Bezier4.sample_points(p0, p1, p2, p3, samples)
		for i in range(samples):
			_add_line(center_pts[i], center_pts[i + 1], center_col)

		if rt != null:
			var half_w: float = rt.total_width * 0.5
			var left_edge: PackedVector3Array = BezierPlacement.offset_curve_points(p0, p1, p2, p3, -half_w, samples)
			var right_edge: PackedVector3Array = BezierPlacement.offset_curve_points(p0, p1, p2, p3, half_w, samples)
			var base_edge_col: Color = Color(0.85, 0.85, 0.85, 1.0)
			if is_hovered:
				base_edge_col = center_col

			var left_col: Color = base_edge_col
			var right_col: Color = base_edge_col
			if _active_tool == ActiveTool.LANE_DRAG and not _dragging_edge and str(_hover_edge.get("seg_id", "")) == seg.id:
				var h_side: RoadEditOps.EdgeSide = _hover_edge.get("side", RoadEditOps.EdgeSide.RIGHT) as RoadEditOps.EdgeSide
				if h_side == RoadEditOps.EdgeSide.LEFT:
					left_col = Color(0.2, 1.0, 0.4, 1.0)
				else:
					right_col = Color(0.2, 1.0, 0.4, 1.0)

			for i in range(samples):
				_add_line(left_edge[i], left_edge[i + 1], left_col)
				_add_line(right_edge[i], right_edge[i + 1], right_col)

			for l in rt.lanes:
				var lpts: PackedVector3Array = BezierPlacement.offset_curve_points(p0, p1, p2, p3, l.lateral_offset, samples)
				var is_fwd: bool = (l.direction == LaneDef.Direction.FORWARD)
				var lcol: Color = Color(0.25, 0.82, 1.0, 1.0) if is_fwd else Color(1.0, 0.4, 0.25, 1.0)
				if is_hovered and _active_tool == ActiveTool.DEMOLISH:
					lcol = Color(1.0, 0.25, 0.25, 1.0)
				for i in range(samples):
					_add_line(lpts[i], lpts[i + 1], lcol)
				_draw_lane_direction_arrows(lpts, is_fwd, lcol)

	# Edge drag live preview curve
	if _active_tool == ActiveTool.LANE_DRAG and _dragging_edge:
		var dseg: RoadSegment = _graph.segments.get(_drag_seg_id)
		if dseg != null and dseg.road_type != null:
			var half_w: float = dseg.road_type.total_width * 0.5
			var sign_side: float = 1.0 if _drag_edge_side == RoadEditOps.EdgeSide.RIGHT else -1.0
			var preview_offset: float = (half_w + float(_drag_preview_delta) * _drag_template_width) * sign_side
			var prev_pts: PackedVector3Array = BezierPlacement.offset_curve_points(dseg.p0, dseg.p1, dseg.p2, dseg.p3, preview_offset, 28)
			var pcol: Color = Color(1.0, 1.0, 1.0, 1.0)
			if _drag_preview_delta > 0:
				pcol = Color(0.2, 1.0, 0.35, 1.0)
			elif _drag_preview_delta < 0:
				pcol = Color(1.0, 0.3, 0.2, 1.0)
			for i in range(28):
				_add_line(prev_pts[i], prev_pts[i + 1], pcol)

	# Build mode draft preview & snapping crosshairs
	if _active_tool == ActiveTool.BUILD:
		if _draft_points.size() > 0:
			var preview_pts: Array[Vector3] = []
			for dp in _draft_points:
				preview_pts.append(dp)
			var cursor_pt: Vector3 = Vector3(_current_snap.position.x, 0.05, _current_snap.position.z)
			preview_pts.append(cursor_pt)
			var ctrl: Dictionary = BezierPlacement.build_from_click_points(preview_pts, placement_mode, bend_offset)
			var ppts: PackedVector3Array = Bezier4.sample_points(
				ctrl.get("p0", _draft_points[0]),
				ctrl.get("p1", _draft_points[0]),
				ctrl.get("p2", cursor_pt),
				ctrl.get("p3", cursor_pt),
				28
			)
			for i in range(28):
				_add_line(ppts[i], ppts[i + 1], Color(0.4, 1.0, 0.75, 1.0))
			for dp in _draft_points:
				_add_cross(dp, 0.8, Color(0.2, 1.0, 0.4, 1.0))

		var snap_col: Color = _snap_color(_current_snap.snap_type)
		_add_cross(_current_snap.position, 1.1, snap_col)
		if _current_snap.snap_type == SnapResult.SnapType.GUIDELINE or _current_snap.snap_type == SnapResult.SnapType.ANGLE:
			_add_line(_current_snap.guide_start, _current_snap.guide_end, snap_col)
		elif _current_snap.snap_type == SnapResult.SnapType.ANGLE_AND_GUIDELINE:
			_add_line(_current_snap.guide_start, _current_snap.guide_end, Color(0.9, 0.4, 1.0, 1.0))
			_add_line(_current_snap.guide2_start, _current_snap.guide2_end, Color(1.0, 0.5, 0.15, 1.0))

	_line_mesh.surface_end()
