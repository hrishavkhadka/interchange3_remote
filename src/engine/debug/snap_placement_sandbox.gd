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

	_poly_mesh_instance.mesh = _poly_mesh
	var poly_mat := StandardMaterial3D.new()
	poly_mat.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	poly_mat.vertex_color_use_as_albedo = true
	poly_mat.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
	poly_mat.cull_mode = BaseMaterial3D.CULL_DISABLED
	_poly_mesh_instance.material_override = poly_mat
	add_child(_poly_mesh_instance)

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
					_draft_start_snap = null
				_invalidate_preview_cache()
				_sync_tool_buttons()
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
				_refine_lane_block_snap(_current_snap, hit_pos)
				if _current_snap.label != _last_logged_snap:
					_last_logged_snap = _current_snap.label
					print("[SNAP] ", _current_snap.label, " @ ", _current_snap.position)
			elif _active_tool == ActiveTool.LANE_DRAG:
				_snap_align_valid = false
				if _dragging_edge:
					_update_edge_drag_preview(hit_pos)
				else:
					_hover_edge = _pick_nearest_edge(hit_pos, 2.8)
					_hover_seg_id = str(_hover_edge.get("seg_id", ""))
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
	_draft_start_snap = null
	_invalidate_preview_cache()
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

func _draw_junction_debug_overlay(node: JunctionNode) -> void:
	var y_dbg: float = 0.08
	var poly_col: Color = Color(1.0, 0.15, 0.15, 1.0) if node.is_degenerate else Color(0.95, 0.98, 1.0, 1.0)
	for poly in _get_node_polys(node):
		var pcount: int = poly.size()
		if pcount >= 3:
			for i in range(pcount):
				var a: Vector3 = Geom2D.to_v3(poly[i], y_dbg)
				var b: Vector3 = Geom2D.to_v3(poly[(i + 1) % pcount], y_dbg)
				_add_line(a, b, poly_col)

	# Draw compatible lane connection Beziers inside the junction
	var stream_palette: Array[Color] = [
		Color(1.0, 0.62, 0.15, 1.0),
		Color(0.95, 0.35, 0.65, 1.0),
		Color(0.25, 0.95, 0.55, 1.0),
		Color(0.35, 0.85, 1.0, 1.0),
		Color(1.0, 0.92, 0.25, 1.0)
	]
	for conn_item in node.default_lane_connections:
		var conn: Dictionary = conn_item
		var p0: Vector2 = conn["p0"]
		var p1: Vector2 = conn["p1"]
		var p2: Vector2 = conn["p2"]
		var p3: Vector2 = conn["p3"]
		var sid: int = int(conn.get("stream_id", 1))
		var ccol: Color = stream_palette[(sid - 1) % stream_palette.size()]
		var steps: int = 16
		var prev_v3: Vector3 = Geom2D.to_v3(p0, y_dbg + 0.025)
		for k in range(1, steps + 1):
			var t: float = float(k) / float(steps)
			var u: float = 1.0 - t
			var pt2: Vector2 = (u * u * u) * p0 + (3.0 * u * u * t) * p1 + (3.0 * u * t * t) * p2 + (t * t * t) * p3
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

	# Ports (purple diamonds) and lane anchor arrows at cutback mouths
	for pid in node.port_ids:
		var port: ConnectionPort = _graph.ports.get(pid)
		if port == null:
			continue
		var p_col: Color = Color(0.85, 0.35, 1.0, 1.0) if port.offset_mode != ConnectionPort.OffsetMode.CENTER else Color(0.55, 0.45, 0.9, 1.0)
		_add_diamond(Vector3(port.world_pos.x, y_dbg + 0.01, port.world_pos.z), 0.55, p_col)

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

		ActiveTool.DEMOLISH:
			var picked_d: Dictionary = _pick_nearest_segment(hit_pos)
			if picked_d.is_empty():
				return
			var did: String = str(picked_d.get("seg_id", ""))
			_graph.push_undo_snapshot()
			if RoadEditOps.demolish_segment(_graph, did):
				_hover_seg_id = ""
				print("[DEMOLISH] Removed ", did, " | ", _graph.debug_summary())

func _rebuild_junction_polygons() -> void:
	_poly_mesh.clear_surfaces()
	var tri_verts: Array[Vector3] = []
	var tri_cols: Array[Color] = []

	var has_live_preview: bool = (_active_tool == ActiveTool.BUILD and _preview_graph != null and not _preview_seg_id.is_empty())

	# 1. Existing graph polygons
	for n_item in _graph.nodes.values():
		var node: JunctionNode = n_item
		if has_live_preview and _preview_affected_nodes.has(node.id):
			continue
		var fill_col: Color = Color(0.25, 0.48, 0.78, 0.45)
		if node.is_degenerate:
			fill_col = Color(1.0, 0.15, 0.15, 0.55)
		elif node.kind == JunctionNode.NodeKind.TRANSITION:
			fill_col = Color(0.88, 0.55, 0.18, 0.42)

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
		for pnid in _preview_affected_nodes:
			var pnode: JunctionNode = _preview_graph.nodes.get(pnid)
			if pnode == null:
				continue
			var pfill: Color = Color(0.2, 0.92, 0.68, 0.45)
			if pnode.is_degenerate:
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

	if tri_verts.is_empty():
		return

	_poly_mesh.surface_begin(Mesh.PRIMITIVE_TRIANGLES)
	for i in range(tri_verts.size()):
		_poly_mesh.surface_set_color(tri_cols[i])
		_poly_mesh.surface_add_vertex(tri_verts[i])
	_poly_mesh.surface_end()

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
		str(_graph.nodes.size()),
		str(_graph.segments.size()),
		str(_draft_points.size()),
		"%.2f,%.2f" % [cursor_pt.x, cursor_pt.z],
		_current_snap.label
	]
	for dp in _draft_points:
		key_parts.append("%.2f,%.2f" % [dp.x, dp.z])
	var cache_key: String = "|".join(key_parts)
	if cache_key == _preview_cache_key and _preview_graph != null:
		return

	_preview_cache_key = cache_key
	_preview_affected_nodes.clear()
	_preview_seg_id = ""
	_preview_replaced_segs.clear()
	_preview_extra_segs.clear()

	var pgraph := RoadGraph.new()
	pgraph.from_snapshot(_graph.to_snapshot())

	var preview_pts: Array[Vector3] = []
	for dp in _draft_points:
		preview_pts.append(dp)
	preview_pts.append(cursor_pt)

	var split_history: Dictionary = {}
	var start_attach: Dictionary = _resolve_endpoint_attachment(pgraph, _draft_start_snap, preview_pts[0], split_history)
	var end_attach: Dictionary = _resolve_endpoint_attachment(pgraph, _current_snap, cursor_pt, split_history)
	var start_id: String = str(start_attach.get("node_id", ""))
	var end_id: String = str(end_attach.get("node_id", ""))
	if start_id.is_empty() or end_id.is_empty() or start_id == end_id:
		_preview_graph = null
		return

	preview_pts[0] = start_attach.get("pos", preview_pts[0])
	preview_pts[preview_pts.size() - 1] = end_attach.get("pos", cursor_pt)

	var rt: RoadType = RoadType.from_pattern(road_pattern, lane_width)
	var ctrl: Dictionary = BezierPlacement.build_from_click_points(preview_pts, placement_mode, bend_offset)
	var p0: Vector3 = ctrl.get("p0", preview_pts[0])
	var p1: Vector3 = ctrl.get("p1", preview_pts[0])
	var p2: Vector3 = ctrl.get("p2", preview_pts[preview_pts.size() - 1])
	var p3: Vector3 = ctrl.get("p3", preview_pts[preview_pts.size() - 1])

	var pseg: RoadSegment = pgraph.add_segment_between_nodes(start_id, end_id, p0, p1, p2, p3, rt)
	if pseg == null:
		_preview_graph = null
		return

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

func _draw_road_segment(draw_seg: RoadSegment, is_hovered: bool) -> void:
	if draw_seg == null:
		return
	var p0: Vector3 = draw_seg.p0
	var p1: Vector3 = draw_seg.p1
	var p2: Vector3 = draw_seg.p2
	var p3: Vector3 = draw_seg.p3
	var t0: float = draw_seg.t_cut_start
	var t1: float = draw_seg.t_cut_end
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

		for l in rt.lanes:
			var lpts: PackedVector3Array = BezierPlacement.offset_curve_points_range(p0, p1, p2, p3, l.lateral_offset, t0, t1, samples)
			var is_fwd: bool = (l.direction == LaneDef.Direction.FORWARD)
			var lcol: Color = Color(0.25, 0.82, 1.0, 1.0) if is_fwd else Color(1.0, 0.4, 0.25, 1.0)
			if is_hovered and _active_tool == ActiveTool.DEMOLISH:
				lcol = Color(1.0, 0.25, 0.25, 1.0)
			for i in range(samples):
				_add_line(lpts[i], lpts[i + 1], lcol)
			_draw_lane_direction_arrows(lpts, is_fwd, lcol)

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
				var hp: PackedVector2Array = n.boundary_poly
				for hi in range(hp.size()):
					_add_line(Geom2D.to_v3(hp[hi], 0.11), Geom2D.to_v3(hp[(hi + 1) % hp.size()], 0.11), Color(0.25, 1.0, 0.72, 1.0))

	for s_item in _graph.segments.values():
		var seg: RoadSegment = s_item
		if has_live_preview and _preview_replaced_segs.has(seg.id):
			continue
		var draw_seg: RoadSegment = seg
		if has_live_preview and _preview_graph.segments.has(seg.id):
			draw_seg = _preview_graph.segments.get(seg.id)
		var is_hovered: bool = (seg.id == _hover_seg_id) and (_active_tool != ActiveTool.BUILD) and (_active_tool != ActiveTool.LANE_DRAG)
		_draw_road_segment(draw_seg, is_hovered)

	if has_live_preview:
		for esid in _preview_extra_segs:
			var eseg: RoadSegment = _preview_graph.segments.get(esid)
			if eseg != null:
				_draw_road_segment(eseg, false)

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
		if has_live_preview:
			for pnid in _preview_affected_nodes:
				var pnode: JunctionNode = _preview_graph.nodes.get(pnid)
				if pnode != null and pnode.boundary_poly.size() >= 3:
					var pp: PackedVector2Array = pnode.boundary_poly
					var poutline: Color = Color(1.0, 0.2, 0.2, 1.0) if pnode.is_degenerate else Color(0.3, 1.0, 0.78, 1.0)
					for pi in range(pp.size()):
						_add_line(Geom2D.to_v3(pp[pi], 0.1), Geom2D.to_v3(pp[(pi + 1) % pp.size()], 0.1), poutline)

			var pseg: RoadSegment = _preview_graph.segments.get(_preview_seg_id)
			if pseg != null and pseg.road_type != null:
				var phw: float = pseg.road_type.total_width * 0.5
				var pcenter: PackedVector3Array = Bezier4.sample_points_range(pseg.p0, pseg.p1, pseg.p2, pseg.p3, pseg.t_cut_start, pseg.t_cut_end, 28)
				var pleft: PackedVector3Array = BezierPlacement.offset_curve_points_range(pseg.p0, pseg.p1, pseg.p2, pseg.p3, -phw, pseg.t_cut_start, pseg.t_cut_end, 28)
				var pright: PackedVector3Array = BezierPlacement.offset_curve_points_range(pseg.p0, pseg.p1, pseg.p2, pseg.p3, phw, pseg.t_cut_start, pseg.t_cut_end, 28)
				for i in range(28):
					_add_line(pcenter[i], pcenter[i + 1], Color(0.4, 1.0, 0.75, 1.0))
					_add_line(pleft[i], pleft[i + 1], Color(0.55, 1.0, 0.85, 1.0))
					_add_line(pright[i], pright[i + 1], Color(0.55, 1.0, 0.85, 1.0))
				for l in pseg.road_type.lanes:
					var plpts: PackedVector3Array = BezierPlacement.offset_curve_points_range(pseg.p0, pseg.p1, pseg.p2, pseg.p3, l.lateral_offset, pseg.t_cut_start, pseg.t_cut_end, 28)
					var plcol: Color = Color(0.3, 0.9, 1.0, 1.0) if l.direction == LaneDef.Direction.FORWARD else Color(1.0, 0.55, 0.35, 1.0)
					for i in range(28):
						_add_line(plpts[i], plpts[i + 1], plcol)
			for dp in _draft_points:
				_add_cross(dp, 0.8, Color(0.2, 1.0, 0.4, 1.0))
		elif _draft_points.size() > 0:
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

		if _draft_points.size() > 0 and placement_mode != BezierPlacement.PlacementMode.STRAIGHT:
			var cursor_guide: Vector3 = Vector3(_current_snap.position.x, 0.09, _current_snap.position.z)
			var guide_col := Color(1.0, 0.9, 0.25, 1.0)
			for di in range(_draft_points.size() - 1):
				_add_line(_draft_points[di], _draft_points[di + 1], guide_col)
				_add_diamond(_draft_points[di + 1], 0.55, guide_col)
			_add_line(_draft_points[_draft_points.size() - 1], cursor_guide, guide_col)

		# Visual curb-flush / lane-block alignment bracket at cursor
		if _snap_align_valid:
			var acol := Color(0.25, 1.0, 0.65, 1.0)
			var al: Vector3 = Vector3(_snap_align_left.x, 0.12, _snap_align_left.z)
			var ar: Vector3 = Vector3(_snap_align_right.x, 0.12, _snap_align_right.z)
			_add_line(al, ar, acol)
			_add_line(al - _snap_align_tangent * 1.4, al + _snap_align_tangent * 1.4, acol)
			_add_line(ar - _snap_align_tangent * 1.4, ar + _snap_align_tangent * 1.4, acol)

		var snap_col: Color = _snap_color(_current_snap.snap_type)
		_add_cross(_current_snap.position, 1.1, snap_col)
		if _current_snap.snap_type == SnapResult.SnapType.GUIDELINE or _current_snap.snap_type == SnapResult.SnapType.ANGLE:
			_add_line(_current_snap.guide_start, _current_snap.guide_end, snap_col)
		elif _current_snap.snap_type == SnapResult.SnapType.ANGLE_AND_GUIDELINE:
			_add_line(_current_snap.guide_start, _current_snap.guide_end, Color(0.9, 0.4, 1.0, 1.0))
			_add_line(_current_snap.guide2_start, _current_snap.guide2_end, Color(1.0, 0.5, 0.15, 1.0))

	_line_mesh.surface_end()
	_rebuild_junction_polygons()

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
		if seg == null or seg.road_type == null:
			continue
		var seg_len: float = seg.get_length()
		if seg_len < 0.01:
			continue
		var half_w: float = seg.road_type.total_width * 0.5
		var limit: float = half_w + extra_margin

		var steps: int = maxi(24, int(ceilf(seg_len / 2.5)))
		var prev_t: float = 0.0
		var prev_pt: Vector2 = Geom2D.xz(Bezier4.eval_point(seg.p0, seg.p1, seg.p2, seg.p3, 0.0))
		var seg_best_d: float = INF
		var seg_best_t: float = 0.0

		for i in range(1, steps + 1):
			var cur_t: float = float(i) / float(steps)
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
			var step_t: float = 1.0 / float(steps)
			var lo: float = maxf(0.0, seg_best_t - step_t)
			var hi: float = minf(1.0, seg_best_t + step_t)
			for _iter in range(6):
				var t1: float = lerpf(lo, hi, 0.3333)
				var t2: float = lerpf(lo, hi, 0.6667)
				var d1: float = flat_pt.distance_to(Geom2D.xz(Bezier4.eval_point(seg.p0, seg.p1, seg.p2, seg.p3, t1)))
				var d2: float = flat_pt.distance_to(Geom2D.xz(Bezier4.eval_point(seg.p0, seg.p1, seg.p2, seg.p3, t2)))
				if d1 < d2:
					hi = t2
					if d1 < seg_best_d:
						seg_best_d = d1
						seg_best_t = t1
				else:
					lo = t1
					if d2 < seg_best_d:
						seg_best_d = d2
						seg_best_t = t2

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
	var needed: int = _required_clicks_for_mode()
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

	_draft_points.clear()
	_first_point_guided = false
	_draft_start_snap = null
	_invalidate_preview_cache()
	_sync_tool_buttons()

func _get_node_polys(node: JunctionNode) -> Array[PackedVector2Array]:
	if node == null:
		return []
	if not node.boundary_polys.is_empty():
		return node.boundary_polys
	if node.boundary_poly.size() >= 3:
		return [node.boundary_poly]
	return []
