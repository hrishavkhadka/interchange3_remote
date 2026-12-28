class_name JunctionControlOverlay
extends Node3D

# =============================================================================
# Phase 6B: Junction Control Overlay & Tray (Signs + Regular Traffic Lights).
#   - Centered, single-layer 3D Yield/Stop signs & roadside live signal heads
#   - Interactive Signals (T) picking & phase/always-green curve highlights
#   - Bottom-left Junction Control Tray with editable phase names, live active
#     phase border highlight, and panel-click deselection to live-phase preview
# =============================================================================

signal graph_modified

var _graph: RoadGraph = null
var _traffic_sim: TrafficSimulation = null
var _hud_layer: CanvasLayer = null

var _tool_active: bool = false
var _edit_junction_id: String = ""
var _hover_junction_id: String = ""
var _hover_port_id: String = ""
var _hover_conn_key: String = ""
var _edit_always_green_mode: bool = false
var _selected_phase_idx: int = -1 # -1 = deselected (highlights live active phase)

var _is_syncing_ui: bool = false
var _live_ui_accum: float = 0.0
var _last_live_phase_idx: int = -2
var _last_live_substate: int = -2

# Dedicated 3D mesh (rebuilt on graph edit or live signal tick without touching static road mesh)
var _mesh: ImmediateMesh = ImmediateMesh.new()
var _mesh_instance: MeshInstance3D = MeshInstance3D.new()

# UI References
var _panel: PanelContainer = null
var _header_label: Label = null
var _live_label: Label = null
var _warn_label: Label = null
var _btn_lights_toggle: Button = null
var _btn_smart_placeholder: Button = null
var _btn_enter_blocked: Button = null
var _port_signs_row: HBoxContainer = null
var _lights_section: VBoxContainer = null
var _spin_offset: SpinBox = null
var _btn_always_green_sel: Button = null
var _phases_scroll: ScrollContainer = null
var _phases_vbox: VBoxContainer = null
var _hint_label: Label = null

var _phase_boxes: Array[PanelContainer] = []
var _phase_sel_buttons: Array[Button] = []
var _phase_name_edits: Array[LineEdit] = []

func setup(graph: RoadGraph, traffic_sim: TrafficSimulation, hud_layer: CanvasLayer) -> void:
	_graph = graph
	_traffic_sim = traffic_sim
	_hud_layer = hud_layer

	_mesh_instance.mesh = _mesh
	var mat := StandardMaterial3D.new()
	mat.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	mat.vertex_color_use_as_albedo = true
	mat.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
	mat.cull_mode = BaseMaterial3D.CULL_DISABLED
	_mesh_instance.material_override = mat
	add_child(_mesh_instance)

	_build_ui_tray()
	sync_live_visuals()

func get_edit_junction_id() -> String:
	return _edit_junction_id if _tool_active else ""

func set_tool_active(active: bool) -> void:
	_tool_active = active
	_hover_junction_id = ""
	_hover_port_id = ""
	_hover_conn_key = ""
	if not _tool_active:
		_edit_junction_id = ""
		_selected_phase_idx = -1
		_edit_always_green_mode = false
	_sync_panel_full()
	sync_live_visuals()

func on_graph_changed() -> void:
	_validate_selection()
	_sync_panel_full()
	sync_live_visuals()

func on_graph_replaced_or_undone() -> void:
	_validate_selection()
	_sync_panel_full()
	sync_live_visuals()

func tick_live_ui(delta: float) -> void:
	sync_live_visuals()
	if not _tool_active or _edit_junction_id.is_empty():
		return
	_live_ui_accum += delta
	if _live_ui_accum >= 0.15:
		_live_ui_accum = 0.0
		_update_live_status_and_borders()

# =============================================================================
# 3D Mouse Interaction (Signals Tool)
# =============================================================================

func handle_mouse_motion(hit_pos: Vector3) -> void:
	if not _tool_active or _graph == null:
		return
	var prev_sig: String = "%s|%s|%s" % [_hover_junction_id, _hover_port_id, _hover_conn_key]
	var cur_2d: Vector2 = Geom2D.xz(hit_pos)
	var edit_node: JunctionNode = _graph.nodes.get(_edit_junction_id) if not _edit_junction_id.is_empty() else null

	_hover_junction_id = _find_editable_junction_at(hit_pos)
	_hover_port_id = ""
	_hover_conn_key = ""

	if edit_node != null:
		_hover_port_id = _pick_port_sign_badge(edit_node, cur_2d, 2.2)
		if _hover_port_id.is_empty() and edit_node.lights_enabled and _has_curve_edit_target():
			_hover_conn_key = _pick_active_connector_key(edit_node, cur_2d, 0.45)

	var new_sig: String = "%s|%s|%s" % [_hover_junction_id, _hover_port_id, _hover_conn_key]
	if prev_sig != new_sig:
		sync_live_visuals()

func handle_left_click(hit_pos: Vector3) -> void:
	if not _tool_active or _graph == null:
		return
	var cur_2d: Vector2 = Geom2D.xz(hit_pos)
	var edit_node: JunctionNode = _graph.nodes.get(_edit_junction_id) if not _edit_junction_id.is_empty() else null

	if edit_node != null:
		# 1. Click on an incoming port sign badge -> cycle NONE -> YIELD -> STOP -> NONE
		var hit_pid: String = _pick_port_sign_badge(edit_node, cur_2d, 2.2)
		if not hit_pid.is_empty():
			_cycle_port_sign(edit_node, hit_pid)
			return

		# 2. When Lights ON and a phase/Always Green box is selected: toggle connector curve
		if edit_node.lights_enabled and _has_curve_edit_target():
			var hit_ckey: String = _pick_active_connector_key(edit_node, cur_2d, 0.45)
			if not hit_ckey.is_empty():
				_toggle_connector_in_active_target(edit_node, hit_ckey)
				return

	# 3. Select another junction or deselect on empty ground
	var hit_jid: String = _find_editable_junction_at(hit_pos)
	if hit_jid != _edit_junction_id:
		_edit_junction_id = hit_jid
		var next_node: JunctionNode = _get_edit_node()
		_selected_phase_idx = 0 if (next_node != null and next_node.lights_enabled and not next_node.signal_phases.is_empty()) else -1
		_edit_always_green_mode = false
		_hover_port_id = ""
		_hover_conn_key = ""
		_sync_panel_full()
		sync_live_visuals()
		if _edit_junction_id.is_empty():
			print("[CONTROL] Deselected junction")
		else:
			print("[CONTROL] Editing junction ", _edit_junction_id)

func handle_right_click() -> void:
	if not _tool_active:
		return
	if not _edit_junction_id.is_empty():
		_edit_junction_id = ""
		_selected_phase_idx = -1
		_edit_always_green_mode = false
		_hover_port_id = ""
		_hover_conn_key = ""
		_sync_panel_full()
		sync_live_visuals()
		print("[CONTROL] Deselected junction")

func _has_curve_edit_target() -> bool:
	return _edit_always_green_mode or _selected_phase_idx >= 0

# =============================================================================
# Mutations (All Undo/Redo Snapshot Protected)
# =============================================================================

func _cycle_port_sign(node: JunctionNode, port_id: String) -> void:
	_graph.push_undo_snapshot()
	var new_sign: int = node.cycle_port_sign(port_id)
	print("[CONTROL] ", node.id, " port ", port_id, " sign -> ", JunctionNode.sign_label(new_sign))
	_sync_panel_full()
	graph_modified.emit()

func _toggle_connector_in_active_target(node: JunctionNode, conn_key: String) -> void:
	if _edit_always_green_mode:
		_graph.push_undo_snapshot()
		var added: bool = node.toggle_conn_always_green(conn_key)
		print("[CONTROL] ", node.id, " Always Green ", conn_key, " => ", ("ON" if added else "OFF"))
		_sync_panel_full()
		graph_modified.emit()
		return

	if _selected_phase_idx < 0 or _selected_phase_idx >= node.signal_phases.size():
		return
	var idx: int = _selected_phase_idx
	_graph.push_undo_snapshot()
	var in_phase: bool = node.toggle_conn_in_phase(idx, conn_key)
	print("[CONTROL] ", node.id, " Phase ", idx + 1, " ", conn_key, " => ", ("ON" if in_phase else "OFF"))
	_sync_panel_full()
	graph_modified.emit()

func _on_lights_toggled() -> void:
	if _is_syncing_ui:
		return
	var node: JunctionNode = _get_edit_node()
	if node == null:
		return
	_graph.push_undo_snapshot()
	node.set_lights_enabled(_btn_lights_toggle.button_pressed)
	_selected_phase_idx = 0 if (node.lights_enabled and not node.signal_phases.is_empty()) else -1
	_edit_always_green_mode = false
	print("[CONTROL] ", node.id, " Lights=", node.lights_enabled, " phases=", node.signal_phases.size())
	_sync_panel_full()
	graph_modified.emit()

func _on_enter_blocked_toggled() -> void:
	if _is_syncing_ui:
		return
	var node: JunctionNode = _get_edit_node()
	if node == null:
		return
	_graph.push_undo_snapshot()
	node.allow_enter_blocked = _btn_enter_blocked.button_pressed
	print("[CONTROL] ", node.id, " allow_enter_blocked=", node.allow_enter_blocked)
	_sync_panel_full()
	graph_modified.emit()

func _on_apply_preset(preset: int) -> void:
	var node: JunctionNode = _get_edit_node()
	if node == null or not node.lights_enabled:
		return
	_graph.push_undo_snapshot()
	node.apply_signal_preset(preset)
	_selected_phase_idx = 0 if not node.signal_phases.is_empty() else -1
	_edit_always_green_mode = false
	var pname: String = "Cycle Entries" if preset == JunctionNode.SignalPreset.CYCLE_ENTRIES else "Cycle Exits"
	print("[CONTROL] ", node.id, " applied preset ", pname, " (", node.signal_phases.size(), " phases)")
	_sync_panel_full()
	graph_modified.emit()

func _on_apply_unconflicted_always_green() -> void:
	var node: JunctionNode = _get_edit_node()
	if node == null or not node.lights_enabled:
		return
	_graph.push_undo_snapshot()
	var added: int = node.apply_unconflicted_always_green()
	print("[CONTROL] ", node.id, " added ", added, " unconflicted connector(s) to Always Green")
	_sync_panel_full()
	graph_modified.emit()

func _on_offset_changed(val: float) -> void:
	if _is_syncing_ui:
		return
	var node: JunctionNode = _get_edit_node()
	if node == null:
		return
	if is_equal_approx(node.signal_cycle_offset, val):
		return
	_graph.push_undo_snapshot()
	node.signal_cycle_offset = maxf(0.0, val)
	graph_modified.emit()

func _on_select_always_green_mode() -> void:
	if _btn_always_green_sel != null and _btn_always_green_sel.button_pressed:
		_edit_always_green_mode = true
		_selected_phase_idx = -1
	else:
		_edit_always_green_mode = false
		_selected_phase_idx = -1
	_hover_conn_key = ""
	_refresh_phase_box_styles()
	_update_hint_text()
	sync_live_visuals()

func _on_phase_sel_button_pressed(idx: int, btn: Button) -> void:
	if btn != null and not btn.button_pressed:
		_deselect_phase_box()
	else:
		_select_phase_in_place(idx)

func _select_phase_in_place(idx: int) -> void:
	var node: JunctionNode = _get_edit_node()
	if node == null or idx < 0 or idx >= node.signal_phases.size():
		return
	if not _edit_always_green_mode and _selected_phase_idx == idx:
		return
	_edit_always_green_mode = false
	_selected_phase_idx = idx
	_hover_conn_key = ""
	_refresh_phase_box_styles()
	_update_hint_text()
	sync_live_visuals()

func _deselect_phase_box(release_ui_focus: bool = true) -> void:
	if release_ui_focus:
		var vp: Viewport = get_viewport()
		if vp != null:
			var focus_owner: Control = vp.gui_get_focus_owner()
			if focus_owner != null and _panel != null and _panel.is_ancestor_of(focus_owner):
				focus_owner.release_focus()
	if _selected_phase_idx == -1 and not _edit_always_green_mode:
		return
	_selected_phase_idx = -1
	_edit_always_green_mode = false
	_hover_conn_key = ""
	_refresh_phase_box_styles()
	_update_hint_text()
	sync_live_visuals()

func _on_panel_gui_input(event: InputEvent) -> void:
	if event is InputEventMouseButton:
		var mb: InputEventMouseButton = event
		if mb.pressed and mb.button_index == MOUSE_BUTTON_LEFT:
			_deselect_phase_box(true)

func _on_phase_box_gui_input(event: InputEvent, idx: int, box: PanelContainer) -> void:
	if event is InputEventMouseButton:
		var mb: InputEventMouseButton = event
		if mb.pressed and mb.button_index == MOUSE_BUTTON_LEFT:
			_select_phase_in_place(idx)
			box.accept_event()

func _on_phase_name_submitted(new_text: String, idx: int, edit: LineEdit) -> void:
	_commit_phase_name(new_text, idx, edit)
	if edit != null:
		edit.release_focus()

func _on_phase_name_focus_exited(idx: int, edit: LineEdit) -> void:
	if edit != null:
		_commit_phase_name(edit.text, idx, edit)

func _commit_phase_name(raw_text: String, idx: int, edit: LineEdit) -> void:
	if _is_syncing_ui:
		return
	var node: JunctionNode = _get_edit_node()
	if node == null or idx < 0 or idx >= node.signal_phases.size():
		return
	var cleaned: String = raw_text.strip_edges()
	if cleaned.is_empty():
		cleaned = "Phase %d" % (idx + 1)
	var cur_name: String = str(node.signal_phases[idx].get("name", ""))
	if cur_name == cleaned:
		if edit != null and edit.text != cleaned:
			edit.text = cleaned
		return
	_graph.push_undo_snapshot()
	node.rename_signal_phase(idx, cleaned)
	if edit != null:
		edit.text = cleaned
	_update_live_status_and_borders()
	graph_modified.emit()

func _on_phase_buffer_changed(val: float, idx: int) -> void:
	if _is_syncing_ui:
		return
	var node: JunctionNode = _get_edit_node()
	if node == null or idx < 0 or idx >= node.signal_phases.size():
		return
	var phase: Dictionary = node.signal_phases[idx]
	if is_equal_approx(float(phase.get("start_buffer", 0.0)), val):
		return
	_graph.push_undo_snapshot()
	phase["start_buffer"] = maxf(0.0, val)
	node.has_custom_signal_plan = true
	graph_modified.emit()

func _on_phase_duration_changed(val: float, idx: int) -> void:
	if _is_syncing_ui:
		return
	var node: JunctionNode = _get_edit_node()
	if node == null or idx < 0 or idx >= node.signal_phases.size():
		return
	var phase: Dictionary = node.signal_phases[idx]
	if is_equal_approx(float(phase.get("phase_duration", 7.0)), val):
		return
	_graph.push_undo_snapshot()
	phase["phase_duration"] = maxf(0.5, val)
	node.has_custom_signal_plan = true
	graph_modified.emit()

func _on_move_phase(idx: int, delta: int) -> void:
	var node: JunctionNode = _get_edit_node()
	if node == null:
		return
	_graph.push_undo_snapshot()
	_selected_phase_idx = node.move_signal_phase(idx, delta)
	_edit_always_green_mode = false
	_sync_panel_full()
	graph_modified.emit()

func _on_remove_phase(idx: int) -> void:
	var node: JunctionNode = _get_edit_node()
	if node == null:
		return
	_graph.push_undo_snapshot()
	node.remove_signal_phase(idx)
	if node.signal_phases.is_empty():
		_selected_phase_idx = -1
	elif _selected_phase_idx >= 0:
		_selected_phase_idx = clampi(_selected_phase_idx, 0, node.signal_phases.size() - 1)
	_sync_panel_full()
	graph_modified.emit()

func _on_add_phase() -> void:
	var node: JunctionNode = _get_edit_node()
	if node == null or not node.lights_enabled:
		return
	_graph.push_undo_snapshot()
	_selected_phase_idx = node.add_signal_phase()
	_edit_always_green_mode = false
	_sync_panel_full()
	graph_modified.emit()

# =============================================================================
# Junction Control Tray UI
# =============================================================================

func _build_ui_tray() -> void:
	if _hud_layer == null:
		return

	_panel = PanelContainer.new()
	_panel.anchor_top = 1.0
	_panel.anchor_bottom = 1.0
	_panel.offset_left = 12.0
	_panel.offset_top = -360.0
	_panel.offset_bottom = -12.0
	_panel.custom_minimum_size = Vector2(500.0, 0.0)
	_panel.grow_vertical = Control.GROW_DIRECTION_BEGIN
	_panel.visible = false
	_panel.gui_input.connect(_on_panel_gui_input)
	_hud_layer.add_child(_panel)

	var root_vb := VBoxContainer.new()
	root_vb.add_theme_constant_override("separation", 5)
	_panel.add_child(root_vb)

	# Header row
	var hdr_row := HBoxContainer.new()
	root_vb.add_child(hdr_row)

	_header_label = Label.new()
	_header_label.text = "Click a Junction to configure Signs & Lights"
	_header_label.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	hdr_row.add_child(_header_label)

	_btn_lights_toggle = Button.new()
	_btn_lights_toggle.toggle_mode = true
	_btn_lights_toggle.text = "Lights: OFF"
	_btn_lights_toggle.pressed.connect(_on_lights_toggled)
	hdr_row.add_child(_btn_lights_toggle)

	_btn_smart_placeholder = Button.new()
	_btn_smart_placeholder.text = "Smart (Soon)"
	_btn_smart_placeholder.disabled = true
	_btn_smart_placeholder.tooltip_text = "Smart adaptive traffic lights (future tier)"
	hdr_row.add_child(_btn_smart_placeholder)

	_live_label = Label.new()
	_live_label.text = ""
	root_vb.add_child(_live_label)

	# Port signs quick-strip + Keep-Clear Override toggle
	var sign_row_wrap := HBoxContainer.new()
	root_vb.add_child(sign_row_wrap)
	var sign_lbl := Label.new()
	sign_lbl.text = "Signs:"
	sign_row_wrap.add_child(sign_lbl)
	_port_signs_row = HBoxContainer.new()
	_port_signs_row.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	sign_row_wrap.add_child(_port_signs_row)

	_btn_enter_blocked = Button.new()
	_btn_enter_blocked.toggle_mode = true
	_btn_enter_blocked.text = "Keep-Clear: ON"
	_btn_enter_blocked.tooltip_text = "Toggle whether vehicles may enter this junction when the exit lane is backed up"
	_btn_enter_blocked.pressed.connect(_on_enter_blocked_toggled)
	sign_row_wrap.add_child(_btn_enter_blocked)

	# Lights configuration section
	_lights_section = VBoxContainer.new()
	_lights_section.add_theme_constant_override("separation", 4)
	root_vb.add_child(_lights_section)

	var preset_row := HBoxContainer.new()
	_lights_section.add_child(preset_row)

	var btn_ce := Button.new()
	btn_ce.text = "Cycle Entries"
	btn_ce.pressed.connect(_on_apply_preset.bind(JunctionNode.SignalPreset.CYCLE_ENTRIES))
	preset_row.add_child(btn_ce)

	var btn_cx := Button.new()
	btn_cx.text = "Cycle Exits"
	btn_cx.pressed.connect(_on_apply_preset.bind(JunctionNode.SignalPreset.CYCLE_EXITS))
	preset_row.add_child(btn_cx)

	var btn_ag_auto := Button.new()
	btn_ag_auto.text = "Free -> Always Green"
	btn_ag_auto.tooltip_text = "Add all active connectors with zero blocking conflicts to Always Green"
	btn_ag_auto.pressed.connect(_on_apply_unconflicted_always_green)
	preset_row.add_child(btn_ag_auto)

	var off_row := HBoxContainer.new()
	_lights_section.add_child(off_row)

	var off_lbl := Label.new()
	off_lbl.text = "Cycle Offset (s):"
	off_row.add_child(off_lbl)

	_spin_offset = SpinBox.new()
	_spin_offset.min_value = 0.0
	_spin_offset.max_value = 120.0
	_spin_offset.step = 0.5
	_spin_offset.custom_minimum_size = Vector2(72.0, 0.0)
	_spin_offset.value_changed.connect(_on_offset_changed)
	_spin_offset.get_line_edit().focus_entered.connect(_deselect_phase_box.bind(false))
	off_row.add_child(_spin_offset)

	_warn_label = Label.new()
	_warn_label.modulate = Color(1.0, 0.55, 0.2, 1.0)
	_warn_label.text = ""
	off_row.add_child(_warn_label)

	# Always Green box (pinned ABOVE phases)
	_btn_always_green_sel = Button.new()
	_btn_always_green_sel.toggle_mode = true
	_btn_always_green_sel.text = "Always Green (0)"
	_btn_always_green_sel.pressed.connect(_on_select_always_green_mode)
	_lights_section.add_child(_btn_always_green_sel)

	# Scrollable phases list
	_phases_scroll = ScrollContainer.new()
	_phases_scroll.custom_minimum_size = Vector2(480.0, 150.0)
	_phases_scroll.horizontal_scroll_mode = ScrollContainer.SCROLL_MODE_DISABLED
	_phases_scroll.gui_input.connect(_on_panel_gui_input)
	_lights_section.add_child(_phases_scroll)

	_phases_vbox = VBoxContainer.new()
	_phases_vbox.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	_phases_vbox.add_theme_constant_override("separation", 4)
	_phases_scroll.add_child(_phases_vbox)

	var add_row := HBoxContainer.new()
	_lights_section.add_child(add_row)
	var btn_add_phase := Button.new()
	btn_add_phase.text = "+ Add Phase"
	btn_add_phase.pressed.connect(_on_add_phase)
	add_row.add_child(btn_add_phase)

	_hint_label = Label.new()
	_hint_label.text = "Click a road sign to cycle Sign | Right-click deselects"
	root_vb.add_child(_hint_label)

func _sync_panel_full() -> void:
	if _panel == null:
		return
	_panel.visible = _tool_active
	if not _tool_active:
		return

	_is_syncing_ui = true
	_phase_boxes.clear()
	_phase_sel_buttons.clear()
	_phase_name_edits.clear()
	_last_live_phase_idx = -2
	_last_live_substate = -2

	var node: JunctionNode = _get_edit_node()
	if node == null:
		_header_label.text = "Signals & Signs: Click any Junction"
		_btn_lights_toggle.visible = false
		_btn_smart_placeholder.visible = false
		_btn_enter_blocked.visible = false
		_live_label.visible = false
		_lights_section.visible = false
		_clear_container_children(_port_signs_row)
		_hint_label.text = "Click any Junction or Transition to edit Signs & Traffic Lights"
		_is_syncing_ui = false
		return

	_header_label.text = "Control: %s (%d legs)" % [node.id, node.port_ids.size()]
	_btn_lights_toggle.visible = true
	_btn_smart_placeholder.visible = true
	_btn_lights_toggle.set_pressed_no_signal(node.lights_enabled)
	_btn_lights_toggle.text = "Lights: ON" if node.lights_enabled else "Lights: OFF"
	_btn_enter_blocked.visible = true
	_btn_enter_blocked.set_pressed_no_signal(node.allow_enter_blocked)
	_btn_enter_blocked.text = "Keep-Clear: OFF" if node.allow_enter_blocked else "Keep-Clear: ON"
	_live_label.visible = node.lights_enabled

	# Rebuild port sign quick buttons (only incoming ports)
	_clear_container_children(_port_signs_row)
	var p_num: int = 1
	for pid in node.port_ids:
		if not _port_has_incoming_lanes(pid):
			continue
		var st: int = node.get_port_sign(pid)
		var btn := Button.new()
		btn.text = "P%d:%s" % [p_num, JunctionNode.sign_label(st)]
		btn.tooltip_text = "Port %s — click to cycle NONE -> YIELD -> STOP" % pid
		btn.pressed.connect(_cycle_port_sign.bind(node, pid))
		_port_signs_row.add_child(btn)
		p_num += 1

	_lights_section.visible = node.lights_enabled
	if node.lights_enabled:
		_spin_offset.set_value_no_signal(node.signal_cycle_offset)
		var unassigned: Array[String] = node.get_unassigned_signal_conns()
		_warn_label.text = ("! %d unassigned" % unassigned.size()) if not unassigned.is_empty() else ""

		if node.signal_phases.is_empty():
			_selected_phase_idx = -1
		elif _selected_phase_idx >= node.signal_phases.size():
			_selected_phase_idx = node.signal_phases.size() - 1

		# Rebuild phase boxes
		_clear_container_children(_phases_vbox)
		for i in range(node.signal_phases.size()):
			var phase: Dictionary = node.signal_phases[i]
			var box := PanelContainer.new()
			box.size_flags_horizontal = Control.SIZE_EXPAND_FILL
			box.gui_input.connect(_on_phase_box_gui_input.bind(i, box))
			_phases_vbox.add_child(box)
			_phase_boxes.append(box)

			var row := HBoxContainer.new()
			row.add_theme_constant_override("separation", 4)
			box.add_child(row)

			var p_conns: Array = phase.get("active_conns", [])
			var is_sel: bool = (not _edit_always_green_mode) and (i == _selected_phase_idx)

			var btn_sel := Button.new()
			btn_sel.toggle_mode = true
			btn_sel.set_pressed_no_signal(is_sel)
			btn_sel.custom_minimum_size = Vector2(64.0, 0.0)
			btn_sel.text = "%s#%d (%d)" % [">> " if is_sel else "", i + 1, p_conns.size()]
			btn_sel.tooltip_text = "Select Phase %d to toggle curves (click again to view live phase)" % (i + 1)
			btn_sel.pressed.connect(_on_phase_sel_button_pressed.bind(i, btn_sel))
			row.add_child(btn_sel)
			_phase_sel_buttons.append(btn_sel)

			var name_edit := LineEdit.new()
			name_edit.text = str(phase.get("name", "Phase %d" % (i + 1)))
			name_edit.placeholder_text = "Phase name"
			name_edit.custom_minimum_size = Vector2(105.0, 0.0)
			name_edit.size_flags_horizontal = Control.SIZE_EXPAND_FILL
			name_edit.focus_entered.connect(_select_phase_in_place.bind(i))
			name_edit.text_submitted.connect(_on_phase_name_submitted.bind(i, name_edit))
			name_edit.focus_exited.connect(_on_phase_name_focus_exited.bind(i, name_edit))
			row.add_child(name_edit)
			_phase_name_edits.append(name_edit)

			var l_buf := Label.new()
			l_buf.text = "Buf"
			row.add_child(l_buf)

			var sp_buf := SpinBox.new()
			sp_buf.min_value = 0.0
			sp_buf.max_value = 30.0
			sp_buf.step = 0.5
			sp_buf.custom_minimum_size = Vector2(62.0, 0.0)
			sp_buf.set_value_no_signal(float(phase.get("start_buffer", JunctionNode.DEFAULT_PHASE_START_BUFFER)))
			sp_buf.value_changed.connect(_on_phase_buffer_changed.bind(i))
			sp_buf.get_line_edit().focus_entered.connect(_select_phase_in_place.bind(i))
			row.add_child(sp_buf)

			var l_dur := Label.new()
			l_dur.text = "Dur"
			row.add_child(l_dur)

			var sp_dur := SpinBox.new()
			sp_dur.min_value = 0.5
			sp_dur.max_value = 60.0
			sp_dur.step = 0.5
			sp_dur.custom_minimum_size = Vector2(62.0, 0.0)
			sp_dur.set_value_no_signal(float(phase.get("phase_duration", JunctionNode.DEFAULT_PHASE_DURATION)))
			sp_dur.value_changed.connect(_on_phase_duration_changed.bind(i))
			sp_dur.get_line_edit().focus_entered.connect(_select_phase_in_place.bind(i))
			row.add_child(sp_dur)

			var btn_up := Button.new()
			btn_up.text = "^"
			btn_up.disabled = (i == 0)
			btn_up.pressed.connect(_on_move_phase.bind(i, -1))
			row.add_child(btn_up)

			var btn_dn := Button.new()
			btn_dn.text = "v"
			btn_dn.disabled = (i == node.signal_phases.size() - 1)
			btn_dn.pressed.connect(_on_move_phase.bind(i, 1))
			row.add_child(btn_dn)

			var btn_del := Button.new()
			btn_del.text = "X"
			btn_del.pressed.connect(_on_remove_phase.bind(i))
			row.add_child(btn_del)

		_refresh_phase_box_styles()

	_update_hint_text()
	_update_live_status_and_borders()
	_is_syncing_ui = false

func _update_hint_text() -> void:
	if _hint_label == null:
		return
	var node: JunctionNode = _get_edit_node()
	if node == null:
		_hint_label.text = "Click any Junction or Transition to edit Signs & Traffic Lights"
	elif not node.lights_enabled:
		_hint_label.text = "Click road sign (or buttons above) to cycle NONE -> YIELD -> STOP"
	elif _has_curve_edit_target():
		_hint_label.text = "Click curves to toggle | Click panel background to deselect & view live phase"
	else:
		_hint_label.text = "Viewing LIVE active phase | Click any phase box or Always Green to edit curves"

func _refresh_phase_box_styles() -> void:
	var node: JunctionNode = _get_edit_node()
	if node == null or not node.lights_enabled:
		return

	var live_idx: int = -1
	var live_sub: int = TrafficSignalController.PhaseSubstate.INACTIVE
	if _traffic_sim != null:
		var info: Dictionary = _traffic_sim.signals.get_node_runtime_info(node.id)
		if bool(info.get("signalized", false)):
			live_idx = int(info.get("phase_idx", -1))
			live_sub = int(info.get("substate", TrafficSignalController.PhaseSubstate.INACTIVE))

	_last_live_phase_idx = live_idx
	_last_live_substate = live_sub

	if _btn_always_green_sel != null:
		_btn_always_green_sel.set_pressed_no_signal(_edit_always_green_mode)
		_btn_always_green_sel.text = "%sAlways Green (%d)" % [
			">> " if _edit_always_green_mode else "",
			node.always_green_conns.size()
		]

	for i in range(_phase_boxes.size()):
		if i >= node.signal_phases.size():
			break
		var box: PanelContainer = _phase_boxes[i]
		var is_sel: bool = (not _edit_always_green_mode) and (i == _selected_phase_idx)
		var is_live: bool = (i == live_idx)

		var sb := StyleBoxFlat.new()
		sb.corner_radius_top_left = 4
		sb.corner_radius_top_right = 4
		sb.corner_radius_bottom_left = 4
		sb.corner_radius_bottom_right = 4
		sb.content_margin_left = 5
		sb.content_margin_right = 5
		sb.content_margin_top = 3
		sb.content_margin_bottom = 3

		if is_sel:
			sb.bg_color = Color(0.18, 0.30, 0.44, 0.92)
		elif is_live:
			sb.bg_color = Color(0.12, 0.22, 0.16, 0.86)
		else:
			sb.bg_color = Color(0.14, 0.16, 0.20, 0.72)

		if is_live:
			sb.border_color = Color(1.0, 0.78, 0.18, 1.0) if live_sub == TrafficSignalController.PhaseSubstate.START_BUFFER else Color(0.18, 0.96, 0.42, 1.0)
			sb.set_border_width_all(3)
		elif is_sel:
			sb.border_color = Color(0.45, 0.84, 1.0, 0.96)
			sb.set_border_width_all(2)
		else:
			sb.border_color = Color(0.32, 0.36, 0.44, 0.65)
			sb.set_border_width_all(1)

		box.add_theme_stylebox_override("panel", sb)

		if i < _phase_sel_buttons.size():
			var p_conns: Array = node.signal_phases[i].get("active_conns", [])
			var btn: Button = _phase_sel_buttons[i]
			btn.set_pressed_no_signal(is_sel)
			btn.text = "%s#%d (%d)" % [">> " if is_sel else "", i + 1, p_conns.size()]

func _update_live_status_and_borders() -> void:
	if _live_label == null or not _live_label.visible or _traffic_sim == null:
		return
	var node: JunctionNode = _get_edit_node()
	if node == null or not node.lights_enabled:
		return
	var info: Dictionary = _traffic_sim.signals.get_node_runtime_info(node.id)
	if not bool(info.get("signalized", false)):
		_live_label.text = "Live: No active phases"
		if _last_live_phase_idx != -1:
			_refresh_phase_box_styles()
		return
	var p_idx: int = int(info.get("phase_idx", 0))
	var sub: int = int(info.get("substate", TrafficSignalController.PhaseSubstate.INACTIVE))
	var sub_str: String = "BUFFER" if sub == TrafficSignalController.PhaseSubstate.START_BUFFER else "GREEN"
	var p_name: String = "Phase %d" % (p_idx + 1)
	if p_idx >= 0 and p_idx < node.signal_phases.size():
		p_name = str(node.signal_phases[p_idx].get("name", p_name))
	_live_label.text = "Live: %s [%s %.1f/%.1fs] | Cycle: %.1fs" % [
		p_name, sub_str, float(info.get("phase_elapsed", 0.0)),
		float(info.get("phase_total", 0.0)), float(info.get("total_cycle", 0.0))
	]
	if p_idx != _last_live_phase_idx or sub != _last_live_substate:
		_refresh_phase_box_styles()

# =============================================================================
# 3D Rendering (Centered Signs, Live Signal Heads, and Phase Ribbons)
# =============================================================================

func sync_live_visuals() -> void:
	_mesh.clear_surfaces()
	if _graph == null:
		return

	var tri_verts: Array[Vector3] = []
	var tri_cols: Array[Color] = []

	for n_item in _graph.nodes.values():
		var node: JunctionNode = n_item
		if node == null:
			continue
		if node.kind != JunctionNode.NodeKind.JUNCTION and node.kind != JunctionNode.NodeKind.TRANSITION:
			continue

		var is_edited: bool = _tool_active and (node.id == _edit_junction_id)

		# 1. Hovered junction outline in Signals mode
		if _tool_active and node.id == _hover_junction_id and not is_edited:
			_append_node_border_tris(node, tri_verts, tri_cols, Color(0.28, 0.92, 0.72, 0.85), 0.14, 0.082)

		# 1b. Subtle amber center X marker when Keep-Clear Override (allow_enter_blocked) is enabled
		if node.allow_enter_blocked:
			var center2: Vector2 = Geom2D.xz(node.anchor_pos)
			var d_a: Vector2 = Vector2(0.70710678, 0.70710678)
			var d_b: Vector2 = Vector2(-0.70710678, 0.70710678)
			var x_col: Color = Color(1.0, 0.78, 0.16, 0.85 if _tool_active else 0.42)
			_append_quad_2d(tri_verts, tri_cols, center2, d_a, d_b, 1.45, 0.16, 0.080, x_col)
			_append_quad_2d(tri_verts, tri_cols, center2, d_b, d_a, 1.45, 0.16, 0.080, x_col)

		# 2. Always-visible centered Port Signs (plus clickable empty slots on the edited junction)
		for pid in node.port_ids:
			var st: int = node.get_port_sign(pid)
			var is_hov_port: bool = is_edited and (pid == _hover_port_id)
			if st == JunctionNode.SignType.NONE and not is_edited:
				continue
			var badge_info: Dictionary = _compute_port_sign_anchor(pid)
			if not bool(badge_info.get("valid", false)):
				continue
			var pos2: Vector2 = badge_info["pos"]
			_append_sign_3d(tri_verts, tri_cols, pos2, st, is_hov_port)

		# 3. Always-visible Live Traffic Light Heads & Per-Lane Stop Bars
		if node.lights_enabled and _traffic_sim != null:
			_append_node_traffic_lights_3d(node, tri_verts, tri_cols)

		# 4. Edit-mode Junction Border + Phase / Always-Green / Live-Phase Connector Ribbons
		if is_edited:
			_append_edited_junction_overlay(node, tri_verts, tri_cols)

	if tri_verts.is_empty():
		return

	_mesh.surface_begin(Mesh.PRIMITIVE_TRIANGLES)
	for i in range(tri_verts.size()):
		_mesh.surface_set_color(tri_cols[i])
		_mesh.surface_add_vertex(tri_verts[i])
	_mesh.surface_end()

func _append_edited_junction_overlay(
	node: JunctionNode,
	tri_verts: Array[Vector3],
	tri_cols: Array[Color]
) -> void:
	var border_col: Color = Color(0.25, 0.96, 0.58, 0.92) if node.lights_enabled else Color(1.0, 0.78, 0.25, 0.90)
	_append_node_border_tris(node, tri_verts, tri_cols, border_col, 0.16, 0.084)

	var sel_set: Dictionary = {}
	var ag_set: Dictionary = {}
	var unassigned_set: Dictionary = {}
	var live_preview_mode: bool = false
	var live_in_buffer: bool = false

	if node.lights_enabled:
		for ag_ck in node.always_green_conns:
			ag_set[ag_ck] = true
		for un_ck in node.get_unassigned_signal_conns():
			unassigned_set[un_ck] = true

		if _edit_always_green_mode:
			sel_set = ag_set
		elif _selected_phase_idx >= 0 and _selected_phase_idx < node.signal_phases.size():
			var raw_c: Array = node.signal_phases[_selected_phase_idx].get("active_conns", [])
			for c_item in raw_c:
				sel_set[str(c_item)] = true
		else:
			# Deselected state: highlight connectors belonging to the CURRENT LIVE ACTIVE PHASE
			live_preview_mode = true
			if _traffic_sim != null:
				var info: Dictionary = _traffic_sim.signals.get_node_runtime_info(node.id)
				if bool(info.get("signalized", false)):
					var live_idx: int = int(info.get("phase_idx", -1))
					live_in_buffer = (int(info.get("substate", TrafficSignalController.PhaseSubstate.INACTIVE)) == TrafficSignalController.PhaseSubstate.START_BUFFER)
					if live_idx >= 0 and live_idx < node.signal_phases.size():
						var raw_live: Array = node.signal_phases[live_idx].get("active_conns", [])
						for c_item in raw_live:
							sel_set[str(c_item)] = true

	for conn in node.active_lane_connections:
		var ckey: String = LaneConnectorAlgo.make_connection_key(
			str(conn["from_port_id"]), int(conn["from_lane"]),
			str(conn["to_port_id"]), int(conn["to_lane"])
		)
		var is_hov: bool = (not live_preview_mode) and (ckey == _hover_conn_key)
		var col: Color = Color(0.45, 0.62, 0.78, 0.42)
		var hw: float = 0.13
		var y: float = 0.098
		var chev: bool = false

		if node.lights_enabled:
			var in_sel: bool = sel_set.has(ckey)
			var in_ag: bool = ag_set.has(ckey)
			var is_unassigned: bool = unassigned_set.has(ckey)

			if is_hov:
				col = Color(1.0, 0.30, 0.30, 0.96) if in_sel else Color(0.32, 1.0, 0.72, 0.98)
				hw = 0.23
				y = 0.112
				chev = true
			elif live_preview_mode:
				if in_ag:
					col = Color(0.18, 0.96, 0.88, 0.94)
					hw = 0.19
					y = 0.107
					chev = true
				elif in_sel:
					col = Color(1.0, 0.78, 0.18, 0.92) if live_in_buffer else Color(0.16, 0.96, 0.42, 0.95)
					hw = 0.19
					y = 0.106
					chev = true
				elif is_unassigned:
					col = Color(1.0, 0.38, 0.14, 0.78)
					hw = 0.15
					y = 0.102
					chev = true
				else:
					col = Color(0.48, 0.54, 0.62, 0.26)
					hw = 0.11
					y = 0.096
			elif in_sel:
				col = Color(0.18, 0.96, 0.88, 0.94) if _edit_always_green_mode else Color(0.16, 0.96, 0.42, 0.94)
				hw = 0.19
				y = 0.106
				chev = true
			elif in_ag:
				col = Color(0.18, 0.85, 0.85, 0.55)
				hw = 0.14
				y = 0.102
				chev = true
			elif is_unassigned:
				col = Color(1.0, 0.38, 0.14, 0.88)
				hw = 0.16
				y = 0.104
				chev = true
			else:
				col = Color(0.48, 0.54, 0.62, 0.30)
				hw = 0.11
				y = 0.096
		else:
			var has_conf: bool = not node.get_connector_conflicts(ckey, true).is_empty()
			col = Color(0.95, 0.72, 0.30, 0.52) if has_conf else Color(0.30, 0.85, 0.65, 0.52)
			hw = 0.13
			chev = true

		_append_bezier_ribbon_tris(
			tri_verts, tri_cols,
			conn["p0"], conn["p1"], conn["p2"], conn["p3"],
			hw, y, col, col, 16, chev
		)

func _append_node_traffic_lights_3d(
	node: JunctionNode,
	tri_verts: Array[Vector3],
	tri_cols: Array[Color]
) -> void:
	# Group live GREEN/RED signal counts by (port_id, lane_index) and by port_id
	var lane_green: Dictionary = {}
	var lane_red: Dictionary = {}
	var port_green: Dictionary = {}
	var port_red: Dictionary = {}

	for conn in node.active_lane_connections:
		var f_pid: String = str(conn["from_port_id"])
		var f_lane: int = int(conn["from_lane"])
		var ckey: String = LaneConnectorAlgo.make_connection_key(
			f_pid, f_lane, str(conn["to_port_id"]), int(conn["to_lane"])
		)
		var st: int = _traffic_sim.signals.get_signal_state(ckey)
		var lkey: String = "%s|%d" % [f_pid, f_lane]
		if st == TrafficSignalController.SignalState.GREEN:
			lane_green[lkey] = int(lane_green.get(lkey, 0)) + 1
			port_green[f_pid] = int(port_green.get(f_pid, 0)) + 1
		elif st == TrafficSignalController.SignalState.RED:
			lane_red[lkey] = int(lane_red.get(lkey, 0)) + 1
			port_red[f_pid] = int(port_red.get(f_pid, 0)) + 1

	var col_green := Color(0.10, 1.0, 0.36, 0.96)
	var col_red := Color(1.0, 0.16, 0.16, 0.96)
	var col_housing := Color(0.10, 0.11, 0.14, 0.96)

	for pid in node.port_ids:
		var port: ConnectionPort = _graph.ports.get(pid)
		if port == null:
			continue
		var has_in: bool = false
		var right2: Vector2 = port.right_dir
		var out2: Vector2 = port.out_dir

		# Per-lane glowing stop-bar light strip right at each incoming lane anchor
		for a_item in port.lane_anchors:
			var a_dict: Dictionary = a_item
			if not bool(a_dict.get("is_incoming", false)):
				continue
			has_in = true
			var lidx: int = int(a_dict.get("lane_index", 0))
			var apos: Vector2 = a_dict.get("pos", Vector2.ZERO)
			var lkey: String = "%s|%d" % [pid, lidx]
			var ng: int = int(lane_green.get(lkey, 0))
			var nr: int = int(lane_red.get(lkey, 0))
			if ng == 0 and nr == 0:
				continue

			var bar_center: Vector2 = apos + out2 * 0.45
			if ng > 0 and nr > 0:
				_append_quad_2d(tri_verts, tri_cols, bar_center - right2 * 0.55, right2, out2, 0.55, 0.26, 0.128, col_green)
				_append_quad_2d(tri_verts, tri_cols, bar_center + right2 * 0.55, right2, out2, 0.55, 0.26, 0.128, col_red)
			else:
				var scol: Color = col_green if ng > 0 else col_red
				_append_quad_2d(tri_verts, tri_cols, bar_center, right2, out2, 1.15, 0.26, 0.128, scol)

		if not has_in:
			continue

		# Roadside traffic-light post + glowing lens housing at port curb
		var curb_info: Dictionary = _compute_port_curb_anchor(pid)
		if not bool(curb_info.get("valid", false)):
			continue
		var post_2d: Vector2 = curb_info["pos"]
		_append_vertical_post(tri_verts, tri_cols, post_2d, 0.05, 2.75, 0.10, col_housing)
		_append_disc_tris(tri_verts, tri_cols, post_2d, 0.62, 2.78, col_housing, 14)

		var pg: int = int(port_green.get(pid, 0))
		var pr: int = int(port_red.get(pid, 0))
		var top_col: Color = col_green if (pg > 0 and pr == 0) else (col_red if pr > 0 else Color(0.35, 0.35, 0.40, 0.9))
		if pg > 0 and pr > 0:
			_append_disc_tris(tri_verts, tri_cols, post_2d - right2 * 0.24, 0.26, 2.82, col_green, 12)
			_append_disc_tris(tri_verts, tri_cols, post_2d + right2 * 0.24, 0.26, 2.82, col_red, 12)
		else:
			_append_disc_tris(tri_verts, tri_cols, post_2d, 0.44, 2.82, top_col, 14)

func _append_sign_3d(
	tri_verts: Array[Vector3],
	tri_cols: Array[Color],
	pos2: Vector2,
	sign_type: int,
	is_hovered: bool
) -> void:
	# Single flat ground badge centered on the road leg (no duplicate stacked sign)
	if is_hovered:
		_append_disc_tris(tri_verts, tri_cols, pos2, 1.85, 0.130, Color(1.0, 1.0, 1.0, 0.86), 20)

	if sign_type == JunctionNode.SignType.NONE:
		var slot_col := Color(0.48, 0.58, 0.70, 0.72) if is_hovered else Color(0.30, 0.36, 0.46, 0.52)
		_append_disc_tris(tri_verts, tri_cols, pos2, 1.18, 0.134, slot_col, 18)
		return

	if sign_type == JunctionNode.SignType.STOP:
		var col_red := Color(0.96, 0.14, 0.16, 0.98)
		var col_white := Color(0.98, 0.98, 0.98, 0.98)
		_append_regular_poly(tri_verts, tri_cols, pos2, 1.52, 8, PI / 8.0, 0.134, col_white)
		_append_regular_poly(tri_verts, tri_cols, pos2, 1.30, 8, PI / 8.0, 0.138, col_red)
		_append_quad_2d(tri_verts, tri_cols, pos2, Vector2.RIGHT, Vector2.DOWN, 0.76, 0.18, 0.142, col_white)
	elif sign_type == JunctionNode.SignType.YIELD:
		var col_red := Color(0.96, 0.18, 0.16, 0.98)
		var col_white := Color(0.98, 0.96, 0.92, 0.98)
		_append_regular_poly(tri_verts, tri_cols, pos2, 1.72, 3, PI * 0.5, 0.134, col_red)
		_append_regular_poly(tri_verts, tri_cols, pos2, 1.08, 3, PI * 0.5, 0.139, col_white)

# =============================================================================
# Picking & Geometry Helpers
# =============================================================================

func _get_edit_node() -> JunctionNode:
	if _graph == null or _edit_junction_id.is_empty():
		return null
	return _graph.nodes.get(_edit_junction_id)

func _validate_selection() -> void:
	if _edit_junction_id.is_empty() or _graph == null:
		return
	var node: JunctionNode = _graph.nodes.get(_edit_junction_id)
	if node == null or (node.kind != JunctionNode.NodeKind.JUNCTION and node.kind != JunctionNode.NodeKind.TRANSITION):
		_edit_junction_id = ""
		_selected_phase_idx = -1
		_edit_always_green_mode = false
		_hover_port_id = ""
		_hover_conn_key = ""
	elif not node.lights_enabled or node.signal_phases.is_empty():
		_selected_phase_idx = -1
		_edit_always_green_mode = false
	elif _selected_phase_idx >= node.signal_phases.size():
		_selected_phase_idx = node.signal_phases.size() - 1

func _port_has_incoming_lanes(port_id: String) -> bool:
	var port: ConnectionPort = _graph.ports.get(port_id)
	if port == null:
		return false
	for a_item in port.lane_anchors:
		if bool((a_item as Dictionary).get("is_incoming", false)):
			return true
	return false

func _compute_port_sign_anchor(port_id: String) -> Dictionary:
	# Place sign in the middle of the road/leg just behind the cutback mouth
	var port: ConnectionPort = _graph.ports.get(port_id)
	if port == null:
		return {"valid": false}
	var seg: RoadSegment = _graph.segments.get(port.segment_id)
	if seg == null or seg.road_type == null:
		return {"valid": false}
	if not _port_has_incoming_lanes(port_id):
		return {"valid": false}

	var mouth_center_3d: Vector3 = Bezier4.eval_point(seg.p0, seg.p1, seg.p2, seg.p3, port.t_cut)
	var tan_3d: Vector3 = Bezier4.eval_unit_tangent(seg.p0, seg.p1, seg.p2, seg.p3, port.t_cut)
	var away_2d: Vector2 = Geom2D.xz(tan_3d) if port.is_start else -Geom2D.xz(tan_3d)
	if away_2d.length_squared() < 0.000001:
		away_2d = port.out_dir
	else:
		away_2d = away_2d.normalized()

	var rem_len: float = maxf(0.0, seg.get_length() - port.cutback_dist)
	var back_offset: float = minf(2.4, maxf(1.0, rem_len * 0.35))
	var sign_pos: Vector2 = Geom2D.xz(mouth_center_3d) + away_2d * back_offset
	return {"valid": true, "pos": sign_pos}

func _compute_port_curb_anchor(port_id: String) -> Dictionary:
	# Roadside curb position for 3D traffic light posts (outside the driving lanes)
	var port: ConnectionPort = _graph.ports.get(port_id)
	if port == null:
		return {"valid": false}
	var seg: RoadSegment = _graph.segments.get(port.segment_id)
	if seg == null or seg.road_type == null:
		return {"valid": false}

	var best_in_pos: Vector2 = Vector2.ZERO
	var best_proj: float = -INF
	var found: bool = false
	var curb_dir: Vector2 = -port.right_dir # Right-hand roadside for incoming traffic

	for a_item in port.lane_anchors:
		var a_dict: Dictionary = a_item
		if not bool(a_dict.get("is_incoming", false)):
			continue
		var apos: Vector2 = a_dict.get("pos", Vector2.ZERO)
		var p_val: float = apos.dot(curb_dir)
		if not found or p_val > best_proj:
			found = true
			best_proj = p_val
			best_in_pos = apos

	if not found:
		return {"valid": false}
	var post_pos: Vector2 = best_in_pos + curb_dir * 2.35 - port.out_dir * 0.25
	return {"valid": true, "pos": post_pos}

func _pick_port_sign_badge(node: JunctionNode, pos_2d: Vector2, max_dist: float) -> String:
	var best_pid: String = ""
	var best_d: float = max_dist
	for pid in node.port_ids:
		var info: Dictionary = _compute_port_sign_anchor(pid)
		if not bool(info.get("valid", false)):
			continue
		var d: float = pos_2d.distance_to(info["pos"])
		if d <= best_d:
			best_d = d
			best_pid = pid
	return best_pid

func _pick_active_connector_key(node: JunctionNode, pos_2d: Vector2, max_dist: float) -> String:
	var best_ckey: String = ""
	var best_d: float = max_dist
	for conn in node.active_lane_connections:
		var p0: Vector2 = conn["p0"]
		var p1: Vector2 = conn["p1"]
		var p2: Vector2 = conn["p2"]
		var p3: Vector2 = conn["p3"]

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
			var d: float = pos_2d.distance_to(prev_pt + ab * u)
			if d < curve_d:
				curve_d = d
			prev_pt = cur_pt

		if curve_d <= best_d:
			best_d = curve_d
			best_ckey = LaneConnectorAlgo.make_connection_key(
				str(conn["from_port_id"]), int(conn["from_lane"]),
				str(conn["to_port_id"]), int(conn["to_lane"])
			)
	return best_ckey

func _find_editable_junction_at(world_pos: Vector3) -> String:
	var flat_pt: Vector2 = Geom2D.xz(world_pos)
	for n_item in _graph.nodes.values():
		var node: JunctionNode = n_item
		if node.kind != JunctionNode.NodeKind.JUNCTION and node.kind != JunctionNode.NodeKind.TRANSITION:
			continue
		if node.active_lane_connections.is_empty():
			continue
		for poly in _get_node_polys(node):
			if poly.size() >= 3 and Geometry2D.is_point_in_polygon(flat_pt, poly):
				return node.id

	var best_id: String = ""
	var best_d: float = 1.5
	for n_item in _graph.nodes.values():
		var node: JunctionNode = n_item
		if node.kind != JunctionNode.NodeKind.JUNCTION and node.kind != JunctionNode.NodeKind.TRANSITION:
			continue
		if node.active_lane_connections.is_empty():
			continue
		for poly in _get_node_polys(node):
			if poly.size() >= 3:
				var d: float = Geom2D.point_to_polygon_edge_distance(flat_pt, poly)
				if d <= best_d:
					best_d = d
					best_id = node.id
	return best_id

static func _get_node_polys(node: JunctionNode) -> Array[PackedVector2Array]:
	if node == null:
		return []
	if not node.boundary_polys.is_empty():
		return node.boundary_polys
	if node.boundary_poly.size() >= 3:
		return [node.boundary_poly]
	return []

static func _eval_cubic_2d(p0: Vector2, p1: Vector2, p2: Vector2, p3: Vector2, t: float) -> Vector2:
	var u: float = 1.0 - t
	return (u * u * u) * p0 + (3.0 * u * u * t) * p1 + (3.0 * u * t * t) * p2 + (t * t * t) * p3

static func _clear_container_children(container: Node) -> void:
	if container == null:
		return
	for ch in container.get_children():
		container.remove_child(ch)
		ch.queue_free()

func _append_node_border_tris(
	node: JunctionNode,
	tri_verts: Array[Vector3],
	tri_cols: Array[Color],
	col: Color,
	half_w: float,
	y: float
) -> void:
	for poly in _get_node_polys(node):
		var pcount: int = poly.size()
		if pcount < 3:
			continue
		var closed := PackedVector2Array()
		closed.resize(pcount + 1)
		for i in range(pcount):
			closed[i] = poly[i]
		closed[pcount] = poly[0]
		_append_ribbon_strip_tris(tri_verts, tri_cols, closed, half_w, y, col, col, false)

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
		tan2 = tan2.normalized() if tan2.length_squared() >= 0.000001 else Vector2.RIGHT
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
			var bl: Vector3 = Geom2D.to_v3(p_mid - dir2 * 0.28 - r2 * (half_w * 2.1), y + 0.003)
			var br: Vector3 = Geom2D.to_v3(p_mid - dir2 * 0.28 + r2 * (half_w * 2.1), y + 0.003)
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
	segs: int = 16
) -> void:
	_append_regular_poly(tri_verts, tri_cols, center, radius, segs, 0.0, y, col)

func _append_regular_poly(
	tri_verts: Array[Vector3],
	tri_cols: Array[Color],
	center: Vector2,
	radius: float,
	sides: int,
	angle_offset: float,
	y: float,
	col: Color
) -> void:
	var c3: Vector3 = Geom2D.to_v3(center, y)
	for i in range(sides):
		var a0: float = angle_offset + TAU * float(i) / float(sides)
		var a1: float = angle_offset + TAU * float(i + 1) / float(sides)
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

func _append_vertical_post(
	tri_verts: Array[Vector3],
	tri_cols: Array[Color],
	center: Vector2,
	y0: float,
	y1: float,
	half_r: float,
	col: Color
) -> void:
	for axis in [Vector2(1.0, 0.0), Vector2(0.0, 1.0)]:
		var a2: Vector2 = center - axis * half_r
		var b2: Vector2 = center + axis * half_r
		var bl: Vector3 = Geom2D.to_v3(a2, y0)
		var br: Vector3 = Geom2D.to_v3(b2, y0)
		var tr: Vector3 = Geom2D.to_v3(b2, y1)
		var tl: Vector3 = Geom2D.to_v3(a2, y1)
		tri_verts.append(bl)
		tri_verts.append(br)
		tri_verts.append(tr)
		tri_cols.append(col)
		tri_cols.append(col)
		tri_cols.append(col)
		tri_verts.append(bl)
		tri_verts.append(tr)
		tri_verts.append(tl)
		tri_cols.append(col)
		tri_cols.append(col)
		tri_cols.append(col)
