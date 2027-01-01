class_name SegmentRulesOverlay
extends Node3D

# =============================================================================
# Phase 6C/6D: Segment Rules Overlay & Tool Panel.
#   - Rules (G) active: clickable NLC icons + speed-limit badges on all segments
#   - Rules (G) inactive: subtle speed badges on non-default speed segments
#   - Panel provides No-Lane-Change toggle + Default / Presets / -/+ Speed Limits
# =============================================================================

signal graph_modified

const DEFAULT_SPEED_KMH: int = 50
const MIN_SPEED_KMH: int = 10
const MAX_SPEED_KMH: int = 130
const SPEED_STEP_KMH: int = 10
const SPEED_PRESETS_KMH: Array[int] = [30, 50, 70, 90, 110, 130]
const ICON_PICK_RADIUS: float = 1.65

var _graph: RoadGraph = null
var _hud_layer: CanvasLayer = null

var _tool_active: bool = false
var _selected_seg_id: String = ""
var _hover_seg_id: String = ""
var _hover_nlc_seg_id: String = ""
var _hover_spd_seg_id: String = ""
var _is_syncing_ui: bool = false

var _mesh: ImmediateMesh = ImmediateMesh.new()
var _mesh_instance: MeshInstance3D = MeshInstance3D.new()
var _speed_labels: Dictionary = {} # seg_id -> Label3D

# UI References
var _panel: PanelContainer = null
var _selected_label: Label = null
var _selected_meta_label: Label = null
var _selected_box: VBoxContainer = null
var _btn_nlc_toggle: Button = null
var _nlc_note_label: Label = null
var _speed_label: Label = null
var _btn_speed_default: Button = null
var _btn_speed_presets: Dictionary = {} # kmh (int) -> Button
var _hint_label: Label = null

func setup(graph: RoadGraph, hud_layer: CanvasLayer) -> void:
	_graph = graph
	_hud_layer = hud_layer

	_mesh_instance.mesh = _mesh
	var mat := StandardMaterial3D.new()
	mat.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	mat.vertex_color_use_as_albedo = true
	mat.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
	mat.cull_mode = BaseMaterial3D.CULL_DISABLED
	_mesh_instance.material_override = mat
	add_child(_mesh_instance)

	_build_ui_panel()
	sync_visuals()

func set_tool_active(active: bool) -> void:
	_tool_active = active
	_hover_seg_id = ""
	_hover_nlc_seg_id = ""
	_hover_spd_seg_id = ""
	if not _tool_active:
		_selected_seg_id = ""
	_sync_panel()
	sync_visuals()

func on_graph_changed() -> void:
	_validate_selection()
	_sync_panel()
	sync_visuals()

func on_graph_replaced_or_undone() -> void:
	_validate_selection()
	_sync_panel()
	sync_visuals()

# =============================================================================
# 3D Mouse Interaction (Rules Tool)
# =============================================================================

func handle_mouse_motion(hit_pos: Vector3) -> void:
	if not _tool_active or _graph == null:
		return
	var prev_sig: String = "%s|%s|%s" % [_hover_seg_id, _hover_nlc_seg_id, _hover_spd_seg_id]
	var cur_2d: Vector2 = Geom2D.xz(hit_pos)

	_hover_nlc_seg_id = _pick_nlc_icon_at(cur_2d, ICON_PICK_RADIUS)
	_hover_spd_seg_id = "" if not _hover_nlc_seg_id.is_empty() else _pick_speed_icon_at(cur_2d, ICON_PICK_RADIUS)

	if not _hover_nlc_seg_id.is_empty():
		_hover_seg_id = _hover_nlc_seg_id
	elif not _hover_spd_seg_id.is_empty():
		_hover_seg_id = _hover_spd_seg_id
	else:
		_hover_seg_id = _pick_segment_at(cur_2d)

	var new_sig: String = "%s|%s|%s" % [_hover_seg_id, _hover_nlc_seg_id, _hover_spd_seg_id]
	if prev_sig != new_sig:
		sync_visuals()

func handle_left_click(hit_pos: Vector3) -> void:
	if not _tool_active or _graph == null:
		return
	var cur_2d: Vector2 = Geom2D.xz(hit_pos)

	# 1. Direct click on a segment's on-map No-Lane-Change icon -> toggle immediately
	var nlc_seg_id: String = _pick_nlc_icon_at(cur_2d, ICON_PICK_RADIUS)
	if not nlc_seg_id.is_empty():
		_selected_seg_id = nlc_seg_id
		_toggle_segment_lane_changes(nlc_seg_id)
		return

	# 2. Direct click on a segment's Speed Limit badge -> select segment for editing
	var spd_seg_id: String = _pick_speed_icon_at(cur_2d, ICON_PICK_RADIUS)
	if not spd_seg_id.is_empty():
		if _selected_seg_id != spd_seg_id:
			_selected_seg_id = spd_seg_id
			_sync_panel()
			sync_visuals()
			print("[RULES] Selected segment ", _selected_seg_id)
		return

	# 3. Otherwise select clicked segment (or deselect on empty ground)
	var hit_seg_id: String = _pick_segment_at(cur_2d)
	if hit_seg_id != _selected_seg_id:
		_selected_seg_id = hit_seg_id
		_sync_panel()
		sync_visuals()
		if _selected_seg_id.is_empty():
			print("[RULES] Deselected segment")
		else:
			print("[RULES] Selected segment ", _selected_seg_id)

func handle_right_click() -> void:
	if not _tool_active:
		return
	if not _selected_seg_id.is_empty():
		_selected_seg_id = ""
		_sync_panel()
		sync_visuals()
		print("[RULES] Deselected segment")

# =============================================================================
# Mutations (Undo/Redo Snapshot Protected)
# =============================================================================

func _toggle_segment_lane_changes(seg_id: String) -> void:
	if _graph == null:
		return
	var seg: RoadSegment = _graph.segments.get(seg_id)
	if seg == null:
		return
	_graph.push_undo_snapshot()
	seg.allow_lane_changes = not seg.allow_lane_changes
	print("[RULES] ", seg.id, " allow_lane_changes=", seg.allow_lane_changes)
	_sync_panel()
	sync_visuals()
	graph_modified.emit()

func _set_segment_speed_limit(seg_id: String, raw_kmh: int) -> void:
	if _graph == null:
		return
	var seg: RoadSegment = _graph.segments.get(seg_id)
	if seg == null:
		return
	var target: int = 0 if raw_kmh <= 0 else clampi(raw_kmh, MIN_SPEED_KMH, MAX_SPEED_KMH)
	if seg.speed_limit_kmh == target:
		_sync_panel()
		return
	_graph.push_undo_snapshot()
	seg.speed_limit_kmh = target
	print("[RULES] ", seg.id, " speed_limit_kmh=", seg.speed_limit_kmh)
	_sync_panel()
	sync_visuals()
	graph_modified.emit()

func _on_panel_nlc_toggled() -> void:
	if _is_syncing_ui or _selected_seg_id.is_empty():
		return
	var seg: RoadSegment = _graph.segments.get(_selected_seg_id)
	if seg == null:
		return
	var want_allow: bool = not _btn_nlc_toggle.button_pressed
	if seg.allow_lane_changes == want_allow:
		return
	_graph.push_undo_snapshot()
	seg.allow_lane_changes = want_allow
	print("[RULES] ", seg.id, " allow_lane_changes=", seg.allow_lane_changes)
	_sync_panel()
	sync_visuals()
	graph_modified.emit()

func _on_speed_preset_pressed(kmh: int) -> void:
	if _is_syncing_ui or _selected_seg_id.is_empty():
		return
	_set_segment_speed_limit(_selected_seg_id, kmh)

func _on_speed_step_pressed(delta_kmh: int) -> void:
	if _is_syncing_ui or _selected_seg_id.is_empty():
		return
	var seg: RoadSegment = _graph.segments.get(_selected_seg_id)
	if seg == null:
		return
	var cur: int = seg.speed_limit_kmh if seg.speed_limit_kmh > 0 else DEFAULT_SPEED_KMH
	var next_val: int = clampi(cur + delta_kmh, MIN_SPEED_KMH, MAX_SPEED_KMH)
	_set_segment_speed_limit(seg.id, next_val)

# =============================================================================
# Rules Tool Panel UI
# =============================================================================

func _build_ui_panel() -> void:
	if _hud_layer == null:
		return

	_panel = PanelContainer.new()
	_panel.anchor_top = 1.0
	_panel.anchor_bottom = 1.0
	_panel.offset_left = 12.0
	_panel.offset_top = -315.0
	_panel.offset_bottom = -12.0
	_panel.custom_minimum_size = Vector2(495.0, 0.0)
	_panel.grow_vertical = Control.GROW_DIRECTION_BEGIN
	_panel.visible = false
	_hud_layer.add_child(_panel)

	var vb := VBoxContainer.new()
	vb.add_theme_constant_override("separation", 6)
	_panel.add_child(vb)

	var title := Label.new()
	title.text = "Road Rules (G) — Segment Controls"
	vb.add_child(title)

	var legend_box := VBoxContainer.new()
	legend_box.add_theme_constant_override("separation", 2)
	vb.add_child(legend_box)

	var leg_nlc := Label.new()
	leg_nlc.text = "[||] No Lane Change — locks lanes (solid white dividers). Click map icon or toggle below."
	leg_nlc.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	legend_box.add_child(leg_nlc)

	var leg_spd := Label.new()
	leg_spd.text = "[SPD] Speed Limit — Default = 50 km/h; presets 30–130 or -/+ 10 km/h."
	leg_spd.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	legend_box.add_child(leg_spd)

	vb.add_child(HSeparator.new())

	_selected_label = Label.new()
	_selected_label.text = "Selected Segment: None"
	vb.add_child(_selected_label)

	_selected_meta_label = Label.new()
	_selected_meta_label.modulate = Color(0.78, 0.84, 0.92, 0.95)
	_selected_meta_label.text = ""
	vb.add_child(_selected_meta_label)

	_selected_box = VBoxContainer.new()
	_selected_box.add_theme_constant_override("separation", 6)
	vb.add_child(_selected_box)

	var nlc_row := HBoxContainer.new()
	_selected_box.add_child(nlc_row)

	_btn_nlc_toggle = Button.new()
	_btn_nlc_toggle.toggle_mode = true
	_btn_nlc_toggle.text = "No Lane Change: OFF"
	_btn_nlc_toggle.pressed.connect(_on_panel_nlc_toggled)
	nlc_row.add_child(_btn_nlc_toggle)

	_nlc_note_label = Label.new()
	_nlc_note_label.modulate = Color(0.86, 0.78, 0.52, 0.95)
	_nlc_note_label.text = ""
	nlc_row.add_child(_nlc_note_label)

	_speed_label = Label.new()
	_speed_label.text = "Speed Limit: Default (50 km/h)"
	_selected_box.add_child(_speed_label)

	var spd_row := HBoxContainer.new()
	spd_row.add_theme_constant_override("separation", 4)
	_selected_box.add_child(spd_row)

	_btn_speed_default = Button.new()
	_btn_speed_default.toggle_mode = true
	_btn_speed_default.text = "Default"
	_btn_speed_default.tooltip_text = "Reset segment to road default (50 km/h)"
	_btn_speed_default.pressed.connect(_on_speed_preset_pressed.bind(0))
	spd_row.add_child(_btn_speed_default)

	_btn_speed_presets.clear()
	for kmh in SPEED_PRESETS_KMH:
		var btn_p := Button.new()
		btn_p.toggle_mode = true
		btn_p.text = str(kmh)
		btn_p.tooltip_text = "Set speed limit to %d km/h" % kmh
		btn_p.pressed.connect(_on_speed_preset_pressed.bind(kmh))
		spd_row.add_child(btn_p)
		_btn_speed_presets[kmh] = btn_p

	var btn_minus := Button.new()
	btn_minus.text = "-"
	btn_minus.tooltip_text = "Decrease speed limit by %d km/h" % SPEED_STEP_KMH
	btn_minus.pressed.connect(_on_speed_step_pressed.bind(-SPEED_STEP_KMH))
	spd_row.add_child(btn_minus)

	var btn_plus := Button.new()
	btn_plus.text = "+"
	btn_plus.tooltip_text = "Increase speed limit by %d km/h" % SPEED_STEP_KMH
	btn_plus.pressed.connect(_on_speed_step_pressed.bind(SPEED_STEP_KMH))
	spd_row.add_child(btn_plus)

	_hint_label = Label.new()
	_hint_label.text = "Click [||] icon to toggle NLC | Click [SPD] or road to select | Right-click deselects"
	vb.add_child(_hint_label)

func _sync_panel() -> void:
	if _panel == null:
		return
	_panel.visible = _tool_active
	if not _tool_active:
		return

	_is_syncing_ui = true
	var seg: RoadSegment = _graph.segments.get(_selected_seg_id) if (_graph != null and not _selected_seg_id.is_empty()) else null
	if seg == null:
		_selected_label.text = "Selected Segment: None"
		_selected_meta_label.visible = false
		_selected_box.visible = false
		_is_syncing_ui = false
		return

	var pat: String = seg.road_type.pattern if seg.road_type != null else "?"
	var has_par: bool = _segment_has_parallel_same_dir_lanes(seg)
	var spd_str: String = ("Default (%d km/h)" % DEFAULT_SPEED_KMH) if seg.speed_limit_kmh <= 0 else ("%d km/h" % seg.speed_limit_kmh)

	_selected_label.text = "Selected: %s  (Pattern: %s | Length: %.1fm)" % [seg.id, pat, seg.get_length()]
	_selected_meta_label.visible = true
	_selected_meta_label.text = "Lane Changes: %s | Speed Limit: %s" % [
		"ALLOWED" if seg.allow_lane_changes else "LOCKED",
		spd_str
	]
	_selected_box.visible = true

	var is_locked: bool = not seg.allow_lane_changes
	_btn_nlc_toggle.set_pressed_no_signal(is_locked)
	_btn_nlc_toggle.text = "No Lane Change: ON (Locked)" if is_locked else "No Lane Change: OFF (Allowed)"
	_nlc_note_label.text = "" if has_par else "(1 lane/dir — applies if widened)"

	_speed_label.text = "Speed Limit: %s" % spd_str
	_btn_speed_default.set_pressed_no_signal(seg.speed_limit_kmh <= 0)
	for kmh in _btn_speed_presets.keys():
		var btn_p: Button = _btn_speed_presets[kmh]
		btn_p.set_pressed_no_signal(seg.speed_limit_kmh == int(kmh))

	_is_syncing_ui = false

# =============================================================================
# 3D Rendering (Highlights, NLC Icons & Circular Speed Limit Badges)
# =============================================================================

func sync_visuals() -> void:
	_mesh.clear_surfaces()
	var seen_labels: Dictionary = {}

	if _graph != null:
		var tri_verts: Array[Vector3] = []
		var tri_cols: Array[Color] = []

		for s_item in _graph.segments.values():
			var seg: RoadSegment = s_item
			if seg == null or seg.road_type == null:
				continue

			var anchors: Dictionary = _compute_segment_icon_anchors(seg)
			if not bool(anchors.get("valid", false)):
				continue

			if _tool_active:
				var is_sel: bool = (seg.id == _selected_seg_id)
				var is_hov: bool = (seg.id == _hover_seg_id)
				if is_sel or is_hov:
					var border_col: Color = Color(0.28, 0.86, 1.0, 0.94) if is_sel else Color(0.45, 0.96, 0.76, 0.72)
					_append_segment_outline(tri_verts, tri_cols, seg, border_col, 0.16 if is_sel else 0.12, 0.105)

				var has_par: bool = _segment_has_parallel_same_dir_lanes(seg)
				_append_nlc_icon_3d(
					tri_verts, tri_cols,
					anchors["nlc_pos"], anchors["right"], anchors["tan"],
					not seg.allow_lane_changes, has_par, seg.id == _hover_nlc_seg_id
				)
				_append_speed_badge_3d(
					tri_verts, tri_cols,
					seg.id, anchors["spd_pos"],
					seg.speed_limit_kmh, true, seg.id == _hover_spd_seg_id,
					seen_labels
				)
			elif seg.speed_limit_kmh > 0:
				# Subtle always-on badge for segments with custom speed limits
				_append_speed_badge_3d(
					tri_verts, tri_cols,
					seg.id, anchors["mid_pos"],
					seg.speed_limit_kmh, false, false,
					seen_labels
				)

		if not tri_verts.is_empty():
			_mesh.surface_begin(Mesh.PRIMITIVE_TRIANGLES)
			for i in range(tri_verts.size()):
				_mesh.surface_set_color(tri_cols[i])
				_mesh.surface_add_vertex(tri_verts[i])
			_mesh.surface_end()

	# Clean up stale Label3D nodes
	var stale_ids: Array[String] = []
	for sid_item in _speed_labels.keys():
		var sid: String = str(sid_item)
		if not seen_labels.has(sid):
			stale_ids.append(sid)
	for sid in stale_ids:
		var lbl: Label3D = _speed_labels[sid]
		_speed_labels.erase(sid)
		if is_instance_valid(lbl):
			remove_child(lbl)
			lbl.queue_free()

func _append_speed_badge_3d(
	tri_verts: Array[Vector3],
	tri_cols: Array[Color],
	seg_id: String,
	pos2: Vector2,
	speed_kmh: int,
	is_full_mode: bool,
	is_hovered: bool,
	seen_labels: Dictionary
) -> void:
	var is_custom: bool = (speed_kmh > 0)
	var display_kmh: int = speed_kmh if is_custom else DEFAULT_SPEED_KMH
	var y_base: float = 0.145
	var outer_r: float = 1.42 if is_full_mode else 1.12
	var inner_r: float = 1.12 if is_full_mode else 0.88
	var alpha: float = 1.0 if is_full_mode else 0.82

	if is_hovered:
		_append_disc_tris(tri_verts, tri_cols, pos2, outer_r + 0.34, y_base - 0.005, Color(1.0, 1.0, 1.0, 0.90), 18)

	var ring_col: Color = Color(0.95, 0.18, 0.18, 0.98 * alpha) if is_custom else Color(0.62, 0.68, 0.78, 0.88 * alpha)
	var fill_col: Color = Color(0.98, 0.98, 0.98, 0.98 * alpha)
	_append_disc_tris(tri_verts, tri_cols, pos2, outer_r, y_base, ring_col, 18)
	_append_disc_tris(tri_verts, tri_cols, pos2, inner_r, y_base + 0.005, fill_col, 18)

	var lbl: Label3D = _speed_labels.get(seg_id)
	if lbl == null or not is_instance_valid(lbl):
		lbl = Label3D.new()
		lbl.horizontal_alignment = HORIZONTAL_ALIGNMENT_CENTER
		lbl.vertical_alignment = VERTICAL_ALIGNMENT_CENTER
		lbl.font_size = 44
		lbl.outline_size = 0
		lbl.rotation = Vector3(-PI * 0.5, 0.0, 0.0)
		lbl.render_priority = 2
		add_child(lbl)
		_speed_labels[seg_id] = lbl

	lbl.text = str(display_kmh)
	lbl.pixel_size = (0.020 if display_kmh >= 100 else 0.024) if is_full_mode else (0.015 if display_kmh >= 100 else 0.018)
	lbl.modulate = Color(0.08, 0.08, 0.12, alpha)
	lbl.position = Geom2D.to_v3(pos2, y_base + 0.035)
	seen_labels[seg_id] = true

func _append_nlc_icon_3d(
	tri_verts: Array[Vector3],
	tri_cols: Array[Color],
	pos2: Vector2,
	right2: Vector2,
	tan2: Vector2,
	is_locked: bool,
	has_parallel_lanes: bool,
	is_hovered: bool
) -> void:
	var y_base: float = 0.145
	var alpha_scale: float = 1.0 if (has_parallel_lanes or is_locked or is_hovered) else 0.58

	if is_hovered:
		_append_disc_tris(tri_verts, tri_cols, pos2, 1.72, y_base - 0.005, Color(1.0, 1.0, 1.0, 0.88), 18)

	if is_locked:
		var col_red := Color(0.95, 0.18, 0.18, 0.98 * alpha_scale)
		var col_bg := Color(0.14, 0.14, 0.18, 0.96 * alpha_scale)
		var col_white := Color(0.98, 0.98, 0.98, 0.98 * alpha_scale)
		_append_disc_tris(tri_verts, tri_cols, pos2, 1.40, y_base, col_red, 18)
		_append_disc_tris(tri_verts, tri_cols, pos2, 1.12, y_base + 0.005, col_bg, 18)
		_append_quad_2d(tri_verts, tri_cols, pos2, right2, tan2, 0.12, 0.74, y_base + 0.010, col_white)
		var diag_u: Vector2 = (right2 + tan2).normalized()
		var diag_v: Vector2 = Geom2D.right_normal(diag_u)
		_append_quad_2d(tri_verts, tri_cols, pos2, diag_u, diag_v, 1.02, 0.14, y_base + 0.014, col_red)
	else:
		var col_ring := Color(0.28, 0.86, 0.92, 0.92 * alpha_scale)
		var col_bg := Color(0.12, 0.24, 0.30, 0.92 * alpha_scale)
		var col_white := Color(0.95, 0.98, 1.0, 0.95 * alpha_scale)
		_append_disc_tris(tri_verts, tri_cols, pos2, 1.36, y_base, col_ring, 18)
		_append_disc_tris(tri_verts, tri_cols, pos2, 1.14, y_base + 0.005, col_bg, 18)
		_append_quad_2d(tri_verts, tri_cols, pos2 - tan2 * 0.42, right2, tan2, 0.10, 0.24, y_base + 0.010, col_white)
		_append_quad_2d(tri_verts, tri_cols, pos2 + tan2 * 0.42, right2, tan2, 0.10, 0.24, y_base + 0.010, col_white)
		_append_quad_2d(tri_verts, tri_cols, pos2, right2, tan2, 0.68, 0.12, y_base + 0.012, col_ring)

func _append_segment_outline(
	tri_verts: Array[Vector3],
	tri_cols: Array[Color],
	seg: RoadSegment,
	col: Color,
	half_w: float,
	y: float
) -> void:
	if seg == null or seg.road_type == null or seg.is_swallowed_by_junction:
		return
	var t0: float = seg.t_cut_start
	var t1: float = seg.t_cut_end
	if t1 <= t0 + 0.001:
		return
	var edge_off: float = seg.road_type.total_width * 0.5 + 0.18
	var steps: int = 18
	var left_pts := PackedVector2Array()
	var right_pts := PackedVector2Array()
	left_pts.resize(steps + 1)
	right_pts.resize(steps + 1)
	for i in range(steps + 1):
		var t: float = lerpf(t0, t1, float(i) / float(steps))
		var p2: Vector2 = Geom2D.xz(Bezier4.eval_point(seg.p0, seg.p1, seg.p2, seg.p3, t))
		var tan2: Vector2 = Geom2D.xz(Bezier4.eval_unit_tangent(seg.p0, seg.p1, seg.p2, seg.p3, t))
		tan2 = tan2.normalized() if tan2.length_squared() > 0.000001 else Vector2.RIGHT
		var r2: Vector2 = Geom2D.right_normal(tan2)
		left_pts[i] = p2 - r2 * edge_off
		right_pts[i] = p2 + r2 * edge_off
	_append_ribbon_strip_tris(tri_verts, tri_cols, left_pts, half_w, y, col)
	_append_ribbon_strip_tris(tri_verts, tri_cols, right_pts, half_w, y, col)

# =============================================================================
# Picking & Geometry Helpers
# =============================================================================

func _validate_selection() -> void:
	if _selected_seg_id.is_empty() or _graph == null:
		return
	var seg: RoadSegment = _graph.segments.get(_selected_seg_id)
	if seg == null or seg.is_swallowed_by_junction or seg.t_cut_end <= seg.t_cut_start + 0.001:
		_selected_seg_id = ""

func _compute_segment_icon_anchors(seg: RoadSegment) -> Dictionary:
	if seg == null or seg.road_type == null or seg.is_swallowed_by_junction:
		return {"valid": false}
	if seg.t_cut_end <= seg.t_cut_start + 0.002:
		return {"valid": false}
	var t_mid: float = 0.5 * (seg.t_cut_start + seg.t_cut_end)
	var pos2: Vector2 = Geom2D.xz(Bezier4.eval_point(seg.p0, seg.p1, seg.p2, seg.p3, t_mid))
	var tan2: Vector2 = Geom2D.xz(Bezier4.eval_unit_tangent(seg.p0, seg.p1, seg.p2, seg.p3, t_mid))
	tan2 = tan2.normalized() if tan2.length_squared() > 0.000001 else Vector2.RIGHT
	var right2: Vector2 = Geom2D.right_normal(tan2)

	var vis_len: float = seg.get_length() * maxf(0.0, seg.t_cut_end - seg.t_cut_start)
	var nlc_pos: Vector2
	var spd_pos: Vector2
	if vis_len >= 6.8:
		var along_off: float = minf(1.85, vis_len * 0.25)
		nlc_pos = pos2 - tan2 * along_off
		spd_pos = pos2 + tan2 * along_off
	else:
		nlc_pos = pos2 - right2 * 1.65
		spd_pos = pos2 + right2 * 1.65

	return {
		"valid": true,
		"mid_pos": pos2,
		"nlc_pos": nlc_pos,
		"spd_pos": spd_pos,
		"tan": tan2,
		"right": right2
	}

func _pick_nlc_icon_at(pos_2d: Vector2, max_dist: float) -> String:
	var best_id: String = ""
	var best_d: float = max_dist
	for s_item in _graph.segments.values():
		var seg: RoadSegment = s_item
		var anchors: Dictionary = _compute_segment_icon_anchors(seg)
		if not bool(anchors.get("valid", false)):
			continue
		var d: float = pos_2d.distance_to(anchors["nlc_pos"])
		if d <= best_d:
			best_d = d
			best_id = seg.id
	return best_id

func _pick_speed_icon_at(pos_2d: Vector2, max_dist: float) -> String:
	var best_id: String = ""
	var best_d: float = max_dist
	for s_item in _graph.segments.values():
		var seg: RoadSegment = s_item
		var anchors: Dictionary = _compute_segment_icon_anchors(seg)
		if not bool(anchors.get("valid", false)):
			continue
		var d: float = pos_2d.distance_to(anchors["spd_pos"])
		if d <= best_d:
			best_d = d
			best_id = seg.id
	return best_id

func _pick_segment_at(pos_2d: Vector2) -> String:
	var best_id: String = ""
	var best_margin: float = INF
	for s_item in _graph.segments.values():
		var seg: RoadSegment = s_item
		if seg == null or seg.road_type == null or seg.is_swallowed_by_junction:
			continue
		var t0: float = seg.t_cut_start
		var t1: float = seg.t_cut_end
		if t1 <= t0 + 0.001:
			continue
		var half_w: float = seg.road_type.total_width * 0.5 + 1.0
		var steps: int = 16
		var prev_p: Vector2 = Geom2D.xz(Bezier4.eval_point(seg.p0, seg.p1, seg.p2, seg.p3, t0))
		var seg_d: float = INF
		for k in range(1, steps + 1):
			var cur_p: Vector2 = Geom2D.xz(Bezier4.eval_point(seg.p0, seg.p1, seg.p2, seg.p3, lerpf(t0, t1, float(k) / float(steps))))
			var ab: Vector2 = cur_p - prev_p
			var ab_sq: float = ab.length_squared()
			var u: float = clampf((pos_2d - prev_p).dot(ab) / ab_sq, 0.0, 1.0) if ab_sq > 0.000001 else 0.0
			var d: float = pos_2d.distance_to(prev_p + ab * u)
			if d < seg_d:
				seg_d = d
			prev_p = cur_p
		if seg_d <= half_w and seg_d < best_margin:
			best_margin = seg_d
			best_id = seg.id
	return best_id

static func _segment_has_parallel_same_dir_lanes(seg: RoadSegment) -> bool:
	if seg == null or seg.road_type == null or seg.road_type.lanes.size() < 2:
		return false
	for i in range(seg.road_type.lanes.size() - 1):
		var a: LaneDef = seg.road_type.lanes[i]
		var b: LaneDef = seg.road_type.lanes[i + 1]
		if a.is_drivable() and b.is_drivable() and a.direction == b.direction:
			return true
	return false

func _append_ribbon_strip_tris(
	tri_verts: Array[Vector3],
	tri_cols: Array[Color],
	pts: PackedVector2Array,
	half_w: float,
	y: float,
	col: Color
) -> void:
	var n: int = pts.size()
	if n < 2:
		return
	var prev_l: Vector3 = Vector3.ZERO
	var prev_r: Vector3 = Vector3.ZERO
	for i in range(n):
		var tan2: Vector2 = Vector2.RIGHT
		if i == 0:
			tan2 = pts[1] - pts[0]
		elif i == n - 1:
			tan2 = pts[n - 1] - pts[n - 2]
		else:
			tan2 = pts[i + 1] - pts[i - 1]
		tan2 = tan2.normalized() if tan2.length_squared() >= 0.000001 else Vector2.RIGHT
		var r2: Vector2 = Geom2D.right_normal(tan2)
		var cur_l: Vector3 = Geom2D.to_v3(pts[i] - r2 * half_w, y)
		var cur_r: Vector3 = Geom2D.to_v3(pts[i] + r2 * half_w, y)
		if i > 0:
			tri_verts.append(prev_l)
			tri_verts.append(prev_r)
			tri_verts.append(cur_r)
			tri_cols.append(col)
			tri_cols.append(col)
			tri_cols.append(col)
			tri_verts.append(prev_l)
			tri_verts.append(cur_r)
			tri_verts.append(cur_l)
			tri_cols.append(col)
			tri_cols.append(col)
			tri_cols.append(col)
		prev_l = cur_l
		prev_r = cur_r

func _append_disc_tris(
	tri_verts: Array[Vector3],
	tri_cols: Array[Color],
	center: Vector2,
	radius: float,
	y: float,
	col: Color,
	segs: int = 16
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

func _append_quad_2d(
	tri_verts: Array[Vector3],
	tri_cols: Array[Color],
	center: Vector2,
	axis_u: Vector2,
	axis_v: Vector2,
	half_u: float,
	half_v: float,
	y: float,
	col: Color
) -> void:
	var p0: Vector3 = Geom2D.to_v3(center - axis_u * half_u - axis_v * half_v, y)
	var p1: Vector3 = Geom2D.to_v3(center + axis_u * half_u - axis_v * half_v, y)
	var p2: Vector3 = Geom2D.to_v3(center + axis_u * half_u + axis_v * half_v, y)
	var p3: Vector3 = Geom2D.to_v3(center - axis_u * half_u + axis_v * half_v, y)
	tri_verts.append(p0)
	tri_verts.append(p1)
	tri_verts.append(p2)
	tri_cols.append(col)
	tri_cols.append(col)
	tri_cols.append(col)
	tri_verts.append(p0)
	tri_verts.append(p2)
	tri_verts.append(p3)
	tri_cols.append(col)
	tri_cols.append(col)
	tri_cols.append(col)
