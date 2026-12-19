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

		match k_event.keycode:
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
			_rebuild_visuals()

	elif event is InputEventMouseButton and event.pressed:
		var b_event: InputEventMouseButton = event
		if b_event.button_index == MOUSE_BUTTON_LEFT:
			var hit: Dictionary = _raycast_ground(b_event.position)
			if bool(hit.get("valid", false)):
				var hit_pos: Vector3 = hit.get("pos", Vector3.ZERO)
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
				_rebuild_visuals()
		elif b_event.button_index == MOUSE_BUTTON_RIGHT and _draft_points.size() > 0:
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

	# --- Right Tray: Snapping Options ---
	_snap_tray_btn = Button.new()
	_snap_tray_btn.text = "Snaps Tray"
	_snap_tray_btn.position = Vector2(1060.0, 12.0)
	_snap_tray_btn.visible = false
	_snap_tray_btn.pressed.connect(_set_snap_tray_minimized.bind(false))
	layer.add_child(_snap_tray_btn)

	_snap_panel = PanelContainer.new()
	_snap_panel.position = Vector2(1060.0, 12.0)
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

func _on_select_pattern(pat: String) -> void:
	road_pattern = pat
	_custom_pattern_edit.text = pat
	print("[ROAD] Selected pattern: ", road_pattern)
	_rebuild_visuals()

func _on_apply_custom_pattern() -> void:
	var cleaned: String = _custom_pattern_edit.text.strip_edges().to_upper()
	if not cleaned.is_empty():
		road_pattern = cleaned
		print("[ROAD] Applied custom pattern: ", road_pattern)
		_rebuild_visuals()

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
		var center_pts: PackedVector3Array = Bezier4.sample_points(p0, p1, p2, p3, samples)
		for i in range(samples):
			_add_line(center_pts[i], center_pts[i + 1], Color(1.0, 0.85, 0.25, 1.0))
		if rt != null:
			for l in rt.lanes:
				var lpts: PackedVector3Array = BezierPlacement.offset_curve_points(p0, p1, p2, p3, l.lateral_offset, samples)
				var lcol: Color = Color(0.25, 0.82, 1.0, 1.0) if l.direction == LaneDef.Direction.FORWARD else Color(1.0, 0.4, 0.25, 1.0)
				for i in range(samples):
					_add_line(lpts[i], lpts[i + 1], lcol)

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
