class_name JunctionControlOverlay
extends Node3D

# =============================================================================
# Phase 6B: Junction Control Overlay & Tray (Signs + Regular Traffic Lights).
# Keeps snap_placement_sandbox.gd lean by encapsulating:
#   - Always-visible 3D Yield/Stop signs & live Red/Green signal heads
#   - Interactive Signals (T) tool picking & phase/always-green curve highlights
#   - Bottom-left Junction Control Tray UI with Undo/Redo snapshot support
# =============================================================================

signal graph_modified
signal presets_changed

var _graph: RoadGraph = null
var _traffic_sim: TrafficSimulation = null
var _hud_layer: CanvasLayer = null

var _tool_active: bool = false
var _edit_junction_id: String = ""
var _hover_junction_id: String = ""
var _hover_port_id: String = ""
var _hover_conn_key: String = ""
var _edit_always_green_mode: bool = false
var _selected_phase_idx: int = -1

var _is_syncing_ui: bool = false
var _live_ui_accum: float = 0.0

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
var _btn_u_turns: Button = null
var _port_signs_row: HBoxContainer = null
var _lights_section: VBoxContainer = null
var _spin_offset: SpinBox = null
var _btn_always_green_sel: Button = null
var _phases_vbox: VBoxContainer = null
var _hint_label: Label = null
var _phase_box_panels: Array[PanelContainer] = []

# Junction Presets UI & live Rotate/Flip session
var _jp_box: VBoxContainer = null
var _jp_name_edit: LineEdit = null
var _jp_option: OptionButton = null
var _jp_scope_option: OptionButton = null
var _jp_btn_apply: Button = null
var _jp_btn_rotate: Button = null
var _jp_btn_flip: Button = null
var _jp_btn_delete: Button = null
var _jp_status_label: Label = null

var _jp_items: Array[Dictionary] = []
var _jp_valid_orients: Array[Dictionary] = []
var _jp_orient_idx: int = 0
var _jp_last_node_id: String = ""
var _jp_status_text: String = ""

var _jp_session_active: bool = false
var _jp_session_node_id: String = ""
var _jp_session_preset: Dictionary = {}
var _jp_session_pre_dict: Dictionary = {}
var _jp_last_applied_sig: String = ""
var _jp_session_apply_lanes: bool = true
var _jp_session_apply_controls: bool = true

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
		_clear_jp_session()
	else:
		_refresh_jp_list()
	_sync_panel_full()
	sync_live_visuals()

func on_graph_changed() -> void:
	_validate_selection()
	_sync_panel_full()
	sync_live_visuals()

func on_graph_replaced_or_undone() -> void:
	_clear_jp_session()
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
		_update_live_status_label()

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
		var can_edit_curves: bool = edit_node.lights_enabled and (_edit_always_green_mode or _selected_phase_idx >= 0)
		if _hover_port_id.is_empty() and can_edit_curves:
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

		# 2. When Lights ON & a phase or Always Green is selected: click active connector curve to toggle
		if edit_node.lights_enabled and (_edit_always_green_mode or _selected_phase_idx >= 0):
			var hit_ckey: String = _pick_active_connector_key(edit_node, cur_2d, 0.45)
			if not hit_ckey.is_empty():
				_toggle_connector_in_active_target(edit_node, hit_ckey)
				return

	# 3. Select another junction or deselect on empty ground
	var hit_jid: String = _find_editable_junction_at(hit_pos)
	if hit_jid != _edit_junction_id:
		_edit_junction_id = hit_jid
		_selected_phase_idx = -1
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
		_hover_port_id = ""
		_hover_conn_key = ""
		_sync_panel_full()
		sync_live_visuals()
		print("[CONTROL] Deselected junction")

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
	_graph.push_undo_snapshot()
	var in_phase: bool = node.toggle_conn_in_phase(_selected_phase_idx, conn_key)
	print("[CONTROL] ", node.id, " Phase ", _selected_phase_idx + 1, " ", conn_key, " => ", ("ON" if in_phase else "OFF"))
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
	_selected_phase_idx = -1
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
	print("[CONTROL] ", node.id, " EnterBlocked=", node.allow_enter_blocked)
	_sync_panel_full()
	graph_modified.emit()

func _on_apply_preset(preset: int) -> void:
	var node: JunctionNode = _get_edit_node()
	if node == null or not node.lights_enabled:
		return
	_graph.push_undo_snapshot()
	node.apply_signal_preset(preset)
	_selected_phase_idx = -1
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
	_edit_always_green_mode = not _edit_always_green_mode
	if _edit_always_green_mode:
		_selected_phase_idx = -1
	_sync_panel_full()
	sync_live_visuals()

func _on_select_phase(idx: int) -> void:
	if (not _edit_always_green_mode) and (_selected_phase_idx == idx):
		_selected_phase_idx = -1
	else:
		_edit_always_green_mode = false
		_selected_phase_idx = idx
	_sync_panel_full()
	sync_live_visuals()

func _on_u_turns_toggled() -> void:
	if _is_syncing_ui:
		return
	var node: JunctionNode = _get_edit_node()
	if node == null:
		return
	_graph.push_undo_snapshot()
	node.allow_u_turns = _btn_u_turns.button_pressed
	JunctionSolver.solve_junction(node, _graph)
	print("[CONTROL] ", node.id, " UTurns=", node.allow_u_turns)
	_sync_panel_full()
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
	if _selected_phase_idx == idx:
		_selected_phase_idx = -1
	elif _selected_phase_idx > idx:
		_selected_phase_idx -= 1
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

func _on_panel_gui_input(event: InputEvent) -> void:
	if event is InputEventMouseButton:
		var mb: InputEventMouseButton = event
		if mb.pressed and mb.button_index == MOUSE_BUTTON_LEFT:
			var vp: Viewport = _panel.get_viewport()
			if vp != null:
				var fo: Control = vp.gui_get_focus_owner()
				if fo != null:
					fo.release_focus()
			if _edit_always_green_mode or _selected_phase_idx != -1:
				_edit_always_green_mode = false
				_selected_phase_idx = -1
				_sync_panel_full()
				sync_live_visuals()

func _on_phase_name_submitted(new_text: String, le: LineEdit, idx: int) -> void:
	_commit_phase_name(idx, new_text, le)
	if is_instance_valid(le):
		le.release_focus()

func _on_phase_name_focus_exited(le: LineEdit, idx: int) -> void:
	if is_instance_valid(le):
		_commit_phase_name(idx, le.text, le)

func _commit_phase_name(idx: int, raw_text: String, le: LineEdit) -> void:
	if _is_syncing_ui:
		return
	var node: JunctionNode = _get_edit_node()
	if node == null or idx < 0 or idx >= node.signal_phases.size():
		return
	var clean: String = raw_text.strip_edges()
	if clean.is_empty():
		clean = "Phase %d" % (idx + 1)
	var phase: Dictionary = node.signal_phases[idx]
	if str(phase.get("name", "")) == clean:
		if is_instance_valid(le) and le.text != clean:
			le.text = clean
		return
	_graph.push_undo_snapshot()
	phase["name"] = clean
	node.has_custom_signal_plan = true
	if is_instance_valid(le):
		le.text = clean
	_update_live_status_label()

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
	_panel.offset_top = -395.0
	_panel.offset_bottom = -12.0
	_panel.custom_minimum_size = Vector2(495.0, 0.0)
	_panel.grow_vertical = Control.GROW_DIRECTION_BEGIN
	_panel.visible = false
	_panel.gui_input.connect(_on_panel_gui_input)
	_hud_layer.add_child(_panel)

	var root_vb := VBoxContainer.new()
	root_vb.add_theme_constant_override("separation", 4)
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
	_btn_lights_toggle.focus_mode = Control.FOCUS_NONE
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

	# Port signs strip
	var sign_row_wrap := HBoxContainer.new()
	root_vb.add_child(sign_row_wrap)
	var sign_lbl := Label.new()
	sign_lbl.text = "Signs:"
	sign_row_wrap.add_child(sign_lbl)
	_port_signs_row = HBoxContainer.new()
	_port_signs_row.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	sign_row_wrap.add_child(_port_signs_row)

	# Junction rule toggles row
	var opts_row := HBoxContainer.new()
	opts_row.add_theme_constant_override("separation", 6)
	root_vb.add_child(opts_row)

	_btn_enter_blocked = Button.new()
	_btn_enter_blocked.toggle_mode = true
	_btn_enter_blocked.focus_mode = Control.FOCUS_NONE
	_btn_enter_blocked.text = "Enter Blocked: OFF"
	_btn_enter_blocked.tooltip_text = "Keep-Clear Override: allow vehicles to enter this junction even when exit lane is backed up"
	_btn_enter_blocked.pressed.connect(_on_enter_blocked_toggled)
	opts_row.add_child(_btn_enter_blocked)

	_btn_u_turns = Button.new()
	_btn_u_turns.toggle_mode = true
	_btn_u_turns.focus_mode = Control.FOCUS_NONE
	_btn_u_turns.text = "U-Turns: OFF"
	_btn_u_turns.tooltip_text = "Allow same-leg U-turns on two-way roads (persists if a 3rd road is demolished; not used on 1-leg dead ends)"
	_btn_u_turns.pressed.connect(_on_u_turns_toggled)
	opts_row.add_child(_btn_u_turns)

	# Lights configuration section
	_lights_section = VBoxContainer.new()
	_lights_section.add_theme_constant_override("separation", 4)
	root_vb.add_child(_lights_section)

	var preset_row := HBoxContainer.new()
	_lights_section.add_child(preset_row)

	var btn_ce := Button.new()
	btn_ce.focus_mode = Control.FOCUS_NONE
	btn_ce.text = "Cycle Entries"
	btn_ce.pressed.connect(_on_apply_preset.bind(JunctionNode.SignalPreset.CYCLE_ENTRIES))
	preset_row.add_child(btn_ce)

	var btn_cx := Button.new()
	btn_cx.focus_mode = Control.FOCUS_NONE
	btn_cx.text = "Cycle Exits"
	btn_cx.pressed.connect(_on_apply_preset.bind(JunctionNode.SignalPreset.CYCLE_EXITS))
	preset_row.add_child(btn_cx)

	var btn_ag_auto := Button.new()
	btn_ag_auto.focus_mode = Control.FOCUS_NONE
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
	off_row.add_child(_spin_offset)

	_warn_label = Label.new()
	_warn_label.modulate = Color(1.0, 0.55, 0.2, 1.0)
	_warn_label.text = ""
	off_row.add_child(_warn_label)

	# Always Green box (pinned ABOVE phases)
	_btn_always_green_sel = Button.new()
	_btn_always_green_sel.toggle_mode = true
	_btn_always_green_sel.focus_mode = Control.FOCUS_NONE
	_btn_always_green_sel.text = "Always Green (0)"
	_btn_always_green_sel.pressed.connect(_on_select_always_green_mode)
	_lights_section.add_child(_btn_always_green_sel)

	# Scrollable phases list
	var scroll := ScrollContainer.new()
	scroll.custom_minimum_size = Vector2(475.0, 96.0)
	scroll.horizontal_scroll_mode = ScrollContainer.SCROLL_MODE_DISABLED
	_lights_section.add_child(scroll)

	_phases_vbox = VBoxContainer.new()
	_phases_vbox.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	_phases_vbox.add_theme_constant_override("separation", 4)
	scroll.add_child(_phases_vbox)

	var add_row := HBoxContainer.new()
	_lights_section.add_child(add_row)
	var btn_add_phase := Button.new()
	btn_add_phase.focus_mode = Control.FOCUS_NONE
	btn_add_phase.text = "+ Add Phase"
	btn_add_phase.pressed.connect(_on_add_phase)
	add_row.add_child(btn_add_phase)

	# Reusable Junction Presets section
	_jp_box = VBoxContainer.new()
	_jp_box.add_theme_constant_override("separation", 3)
	root_vb.add_child(_jp_box)

	var jp_row1 := HBoxContainer.new()
	jp_row1.add_theme_constant_override("separation", 4)
	_jp_box.add_child(jp_row1)

	var jp_lbl := Label.new()
	jp_lbl.text = "Preset:"
	jp_row1.add_child(jp_lbl)

	_jp_name_edit = LineEdit.new()
	_jp_name_edit.placeholder_text = "Name..."
	_jp_name_edit.custom_minimum_size = Vector2(96.0, 0.0)
	jp_row1.add_child(_jp_name_edit)

	var jp_btn_save := Button.new()
	jp_btn_save.focus_mode = Control.FOCUS_NONE
	jp_btn_save.text = "Save"
	jp_btn_save.pressed.connect(_on_jp_save_pressed)
	jp_row1.add_child(jp_btn_save)

	_jp_option = OptionButton.new()
	_jp_option.focus_mode = Control.FOCUS_NONE
	_jp_option.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	_jp_option.clip_text = true
	_jp_option.item_selected.connect(_on_jp_selected)
	jp_row1.add_child(_jp_option)

	_jp_btn_delete = Button.new()
	_jp_btn_delete.focus_mode = Control.FOCUS_NONE
	_jp_btn_delete.text = "Del"
	_jp_btn_delete.pressed.connect(_on_jp_delete_pressed)
	jp_row1.add_child(_jp_btn_delete)

	var jp_row2 := HBoxContainer.new()
	jp_row2.add_theme_constant_override("separation", 4)
	_jp_box.add_child(jp_row2)

	_jp_scope_option = OptionButton.new()
	_jp_scope_option.focus_mode = Control.FOCUS_NONE
	_jp_scope_option.add_item("Both", 0)
	_jp_scope_option.add_item("Signals Only", 1)
	_jp_scope_option.add_item("Lanes Only", 2)
	_jp_scope_option.select(0)
	_jp_scope_option.item_selected.connect(_on_jp_scope_changed)
	jp_row2.add_child(_jp_scope_option)

	_jp_btn_apply = Button.new()
	_jp_btn_apply.focus_mode = Control.FOCUS_NONE
	_jp_btn_apply.text = "Apply"
	_jp_btn_apply.pressed.connect(_on_jp_apply_pressed)
	jp_row2.add_child(_jp_btn_apply)

	_jp_btn_rotate = Button.new()
	_jp_btn_rotate.focus_mode = Control.FOCUS_NONE
	_jp_btn_rotate.text = "Rotate"
	_jp_btn_rotate.pressed.connect(_on_jp_rotate_pressed)
	jp_row2.add_child(_jp_btn_rotate)

	_jp_btn_flip = Button.new()
	_jp_btn_flip.focus_mode = Control.FOCUS_NONE
	_jp_btn_flip.text = "Flip"
	_jp_btn_flip.pressed.connect(_on_jp_flip_pressed)
	jp_row2.add_child(_jp_btn_flip)

	_jp_status_label = Label.new()
	_jp_status_label.text = ""
	_jp_status_label.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	jp_row2.add_child(_jp_status_label)

	_hint_label = Label.new()
	_hint_label.text = "Click a port badge to cycle Sign | Right-click deselects"
	root_vb.add_child(_hint_label)

	_refresh_jp_list()

func _sync_panel_full() -> void:
	if _panel == null:
		return
	_panel.visible = _tool_active
	if not _tool_active:
		return

	_is_syncing_ui = true
	_phase_box_panels.clear()

	var node: JunctionNode = _get_edit_node()
	if node == null:
		_clear_jp_session()
		_jp_last_node_id = ""
		_header_label.text = "Signals & Signs: Click any Junction"
		_btn_lights_toggle.visible = false
		_btn_smart_placeholder.visible = false
		_btn_enter_blocked.visible = false
		_btn_u_turns.visible = false
		_live_label.visible = false
		_lights_section.visible = false
		if _jp_box != null:
			_jp_box.visible = false
		_clear_container_children(_port_signs_row)
		_hint_label.text = "Click any Junction or Transition to edit Signs, Keep-Clear, U-Turns & Lights"
		_is_syncing_ui = false
		return

	if _jp_session_active and _jp_session_node_id != node.id:
		_clear_jp_session()

	var eff_ports: Array[String] = node.get_effective_port_ids()
	var comp_tag: String = " [Compound x%d]" % node.compound_member_ids.size() if node.is_compound_host() else ""
	_header_label.text = "Control: %s (%d legs)%s" % [node.id, eff_ports.size(), comp_tag]
	_btn_lights_toggle.visible = true
	_btn_smart_placeholder.visible = true
	_btn_enter_blocked.visible = true
	_btn_u_turns.visible = true
	_btn_lights_toggle.set_pressed_no_signal(node.lights_enabled)
	_btn_lights_toggle.text = "Lights: ON" if node.lights_enabled else "Lights: OFF"
	_btn_enter_blocked.set_pressed_no_signal(node.allow_enter_blocked)
	_btn_enter_blocked.text = "Enter Blocked: ON" if node.allow_enter_blocked else "Enter Blocked: OFF"
	_btn_u_turns.set_pressed_no_signal(node.allow_u_turns)
	_btn_u_turns.text = "U-Turns: ON" if node.allow_u_turns else "U-Turns: OFF"
	_live_label.visible = node.lights_enabled

	# Rebuild port sign quick buttons (only incoming ports)
	_clear_container_children(_port_signs_row)
	var p_num: int = 1
	for pid in eff_ports:
		if not _port_has_incoming_lanes(pid):
			continue
		var st: int = node.get_port_sign(pid)
		var btn := Button.new()
		btn.focus_mode = Control.FOCUS_NONE
		btn.text = "P%d:%s" % [p_num, JunctionNode.sign_label(st)]
		btn.tooltip_text = "Port %s - click to cycle NONE -> YIELD -> STOP" % pid
		btn.pressed.connect(_cycle_port_sign.bind(node, pid))
		_port_signs_row.add_child(btn)
		p_num += 1

	_lights_section.visible = node.lights_enabled
	if node.lights_enabled:
		_spin_offset.set_value_no_signal(node.signal_cycle_offset)
		var unassigned: Array[String] = node.get_unassigned_signal_conns()
		_warn_label.text = ("! %d unassigned" % unassigned.size()) if not unassigned.is_empty() else ""

		_btn_always_green_sel.set_pressed_no_signal(_edit_always_green_mode)
		_btn_always_green_sel.text = "%sAlways Green (%d)" % [
			">> " if _edit_always_green_mode else "",
			node.always_green_conns.size()
		]

		_clear_container_children(_phases_vbox)
		if _selected_phase_idx >= node.signal_phases.size():
			_selected_phase_idx = -1

		for i in range(node.signal_phases.size()):
			var phase: Dictionary = node.signal_phases[i]
			var box := PanelContainer.new()
			box.size_flags_horizontal = Control.SIZE_EXPAND_FILL
			_phases_vbox.add_child(box)
			_phase_box_panels.append(box)

			var row := HBoxContainer.new()
			box.add_child(row)

			var p_conns: Array = phase.get("active_conns", [])
			var is_sel: bool = (not _edit_always_green_mode) and (i == _selected_phase_idx)
			var btn_sel := Button.new()
			btn_sel.toggle_mode = true
			btn_sel.focus_mode = Control.FOCUS_NONE
			btn_sel.set_pressed_no_signal(is_sel)
			btn_sel.text = "%s#%d (%d)" % [">> " if is_sel else "", i + 1, p_conns.size()]
			btn_sel.tooltip_text = "Select to edit connectors for this phase (click again or click panel to view live)"
			btn_sel.pressed.connect(_on_select_phase.bind(i))
			row.add_child(btn_sel)

			var le_name := LineEdit.new()
			le_name.text = str(phase.get("name", "Phase %d" % (i + 1)))
			le_name.size_flags_horizontal = Control.SIZE_EXPAND_FILL
			le_name.custom_minimum_size = Vector2(92.0, 0.0)
			le_name.placeholder_text = "Phase %d" % (i + 1)
			le_name.text_submitted.connect(_on_phase_name_submitted.bind(le_name, i))
			le_name.focus_exited.connect(_on_phase_name_focus_exited.bind(le_name, i))
			row.add_child(le_name)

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
			row.add_child(sp_dur)

			var btn_up := Button.new()
			btn_up.focus_mode = Control.FOCUS_NONE
			btn_up.text = "^"
			btn_up.disabled = (i == 0)
			btn_up.pressed.connect(_on_move_phase.bind(i, -1))
			row.add_child(btn_up)

			var btn_dn := Button.new()
			btn_dn.focus_mode = Control.FOCUS_NONE
			btn_dn.text = "v"
			btn_dn.disabled = (i == node.signal_phases.size() - 1)
			btn_dn.pressed.connect(_on_move_phase.bind(i, 1))
			row.add_child(btn_dn)

			var btn_del := Button.new()
			btn_del.focus_mode = Control.FOCUS_NONE
			btn_del.text = "X"
			btn_del.pressed.connect(_on_remove_phase.bind(i))
			row.add_child(btn_del)

		if _edit_always_green_mode or _selected_phase_idx >= 0:
			_hint_label.text = "Editing curves: click curves to toggle | Click panel background for Live view"
		else:
			_hint_label.text = "Live view: showing active game phase | Click any phase # to edit curves"
	else:
		_hint_label.text = "Click road badge (or buttons above) to cycle NONE -> YIELD -> STOP"

	if _jp_box != null:
		_jp_box.visible = true
		_sync_jp_row(node)

	_update_live_status_label()
	_is_syncing_ui = false

func _update_live_status_label() -> void:
	if _live_label == null or not _live_label.visible or _traffic_sim == null:
		return
	var node: JunctionNode = _get_edit_node()
	if node == null or not node.lights_enabled:
		return
	var info: Dictionary = _traffic_sim.signals.get_node_runtime_info(node.id)
	_refresh_phase_box_borders(info)
	if not bool(info.get("signalized", false)):
		_live_label.text = "Live: No active phases"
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

func _refresh_phase_box_borders(info: Dictionary) -> void:
	var is_sig: bool = bool(info.get("signalized", false))
	var live_idx: int = int(info.get("phase_idx", -1)) if is_sig else -1
	var sub: int = int(info.get("substate", TrafficSignalController.PhaseSubstate.INACTIVE))

	for i in range(_phase_box_panels.size()):
		var box: PanelContainer = _phase_box_panels[i]
		if not is_instance_valid(box):
			continue
		var is_sel: bool = (not _edit_always_green_mode) and (i == _selected_phase_idx)
		if i == live_idx:
			if sub == TrafficSignalController.PhaseSubstate.START_BUFFER:
				box.add_theme_stylebox_override("panel", _make_phase_box_style(
					Color(0.24, 0.19, 0.08, 0.88), Color(1.0, 0.80, 0.18, 1.0), 2, Color(1.0, 0.72, 0.12, 0.65), 5
				))
			else:
				box.add_theme_stylebox_override("panel", _make_phase_box_style(
					Color(0.08, 0.24, 0.14, 0.88), Color(0.18, 1.0, 0.45, 1.0), 2, Color(0.12, 1.0, 0.40, 0.72), 6
				))
		elif is_sel:
			box.add_theme_stylebox_override("panel", _make_phase_box_style(
				Color(0.10, 0.17, 0.26, 0.85), Color(0.32, 0.76, 1.0, 0.95), 2, Color(0.22, 0.68, 1.0, 0.35), 3
			))
		else:
			box.add_theme_stylebox_override("panel", _make_phase_box_style(
				Color(0.12, 0.13, 0.16, 0.70), Color(0.28, 0.31, 0.38, 0.60), 1, Color(0.0, 0.0, 0.0, 0.0), 0
			))

static func _make_phase_box_style(
	bg_col: Color,
	border_col: Color,
	border_w: int,
	glow_col: Color,
	glow_size: int
) -> StyleBoxFlat:
	var sb := StyleBoxFlat.new()
	sb.bg_color = bg_col
	sb.border_color = border_col
	sb.set_border_width_all(border_w)
	sb.set_corner_radius_all(4)
	sb.content_margin_left = 4.0
	sb.content_margin_right = 4.0
	sb.content_margin_top = 3.0
	sb.content_margin_bottom = 3.0
	if glow_size > 0:
		sb.shadow_color = glow_col
		sb.shadow_size = glow_size
	return sb

# =============================================================================
# 3D Rendering (Signs, Live Signal Heads, and Edit-Mode Phase Ribbons)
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

		# 2. Always-visible Port Signs (plus clickable empty slots on the edited junction)
		for pid in node.get_effective_port_ids():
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

		# 4. Edit-mode Junction Border + Phase / Always-Green Connector Ribbons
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
	var live_view_mode: bool = (not _edit_always_green_mode) and (_selected_phase_idx < 0)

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
		elif live_view_mode and _traffic_sim != null:
			var info: Dictionary = _traffic_sim.signals.get_node_runtime_info(node.id)
			if bool(info.get("signalized", false)):
				var live_idx: int = int(info.get("phase_idx", -1))
				var sub: int = int(info.get("substate", TrafficSignalController.PhaseSubstate.INACTIVE))
				if sub == TrafficSignalController.PhaseSubstate.ACTIVE_GREEN and live_idx >= 0 and live_idx < node.signal_phases.size():
					var raw_live: Array = node.signal_phases[live_idx].get("active_conns", [])
					for c_item in raw_live:
						sel_set[str(c_item)] = true

	for conn in node.active_lane_connections:
		var ckey: String = LaneConnectorAlgo.make_connection_key(
			str(conn["from_port_id"]), int(conn["from_lane"]),
			str(conn["to_port_id"]), int(conn["to_lane"])
		)
		var is_hov: bool = (not live_view_mode) and (ckey == _hover_conn_key)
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
			elif in_sel:
				col = Color(0.18, 0.96, 0.88, 0.94) if _edit_always_green_mode else Color(0.14, 1.0, 0.42, 0.96)
				hw = 0.20
				y = 0.106
				chev = true
			elif in_ag:
				col = Color(0.16, 0.95, 0.86, 0.92) if live_view_mode else Color(0.18, 0.85, 0.85, 0.55)
				hw = 0.18 if live_view_mode else 0.14
				y = 0.104 if live_view_mode else 0.102
				chev = true
			elif is_unassigned:
				col = Color(1.0, 0.38, 0.14, 0.88)
				hw = 0.16
				y = 0.104
				chev = true
			else:
				col = Color(0.70, 0.24, 0.26, 0.30) if live_view_mode else Color(0.48, 0.54, 0.62, 0.30)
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

	for pid in node.get_effective_port_ids():
		var port: ConnectionPort = _graph.ports.get(pid)
		if port == null:
			continue
		var seg: RoadSegment = _graph.segments.get(port.get_effective_segment_id())
		if seg == null or seg.road_type == null:
			continue

		var is_start_eff: bool = port.effective_is_start if not port.effective_segment_id.is_empty() else port.is_start
		var cut_center: Vector2 = Geom2D.xz(Bezier4.eval_point(seg.p0, seg.p1, seg.p2, seg.p3, port.t_cut))
		var tan3: Vector3 = Bezier4.eval_unit_tangent(seg.p0, seg.p1, seg.p2, seg.p3, port.t_cut)
		var out2: Vector2 = Geom2D.xz(tan3)
		if not is_start_eff:
			out2 = -out2
		out2 = out2.normalized() if out2.length_squared() > 0.000001 else port.out_dir
		var right2: Vector2 = Geom2D.right_normal(out2)

		var has_in: bool = false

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

		# 3D roadside traffic-light post placed at the right-hand curb of the leg
		var curb_dir: Vector2 = -right2
		var post_2d: Vector2 = cut_center + curb_dir * (seg.road_type.total_width * 0.5 + 1.1) + out2 * 0.65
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
	var y_base: float = 0.132
	if is_hovered:
		_append_disc_tris(tri_verts, tri_cols, pos2, 1.78, y_base - 0.005, Color(1.0, 1.0, 1.0, 0.85), 18)

	if sign_type == JunctionNode.SignType.NONE:
		var slot_col := Color(0.48, 0.56, 0.68, 0.72) if is_hovered else Color(0.30, 0.36, 0.46, 0.52)
		_append_disc_tris(tri_verts, tri_cols, pos2, 1.25, y_base, slot_col, 16)
		return

	if sign_type == JunctionNode.SignType.STOP:
		var col_red := Color(0.96, 0.14, 0.16, 0.98)
		var col_white := Color(0.98, 0.98, 0.98, 0.98)
		_append_regular_poly(tri_verts, tri_cols, pos2, 1.48, 8, PI / 8.0, y_base, col_white)
		_append_regular_poly(tri_verts, tri_cols, pos2, 1.28, 8, PI / 8.0, y_base + 0.006, col_red)
		_append_quad_2d(tri_verts, tri_cols, pos2, Vector2.RIGHT, Vector2.DOWN, 0.74, 0.18, y_base + 0.012, col_white)
	elif sign_type == JunctionNode.SignType.YIELD:
		var col_red := Color(0.96, 0.18, 0.16, 0.98)
		var col_white := Color(0.98, 0.96, 0.92, 0.98)
		_append_regular_poly(tri_verts, tri_cols, pos2, 1.62, 3, PI * 0.5, y_base, col_red)
		_append_regular_poly(tri_verts, tri_cols, pos2, 1.02, 3, PI * 0.5, y_base + 0.008, col_white)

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
	if node != null and node.is_compound_secondary() and not node.compound_host_id.is_empty():
		_edit_junction_id = node.compound_host_id
		node = _graph.nodes.get(_edit_junction_id)
		_hover_port_id = ""
		_hover_conn_key = ""
	if (
		node == null
		or node.is_swallowed_by_junction
		or node.is_compound_secondary()
		or (node.kind != JunctionNode.NodeKind.JUNCTION and node.kind != JunctionNode.NodeKind.TRANSITION)
	):
		_edit_junction_id = ""
		_hover_port_id = ""
		_hover_conn_key = ""

func _port_has_incoming_lanes(port_id: String) -> bool:
	var port: ConnectionPort = _graph.ports.get(port_id)
	if port == null:
		return false
	for a_item in port.lane_anchors:
		if bool((a_item as Dictionary).get("is_incoming", false)):
			return true
	return false

func _compute_port_sign_anchor(port_id: String) -> Dictionary:
	var port: ConnectionPort = _graph.ports.get(port_id)
	if port == null or not _port_has_incoming_lanes(port_id):
		return {"valid": false}
	var seg: RoadSegment = _graph.segments.get(port.get_effective_segment_id())
	if seg == null or seg.road_type == null:
		return {"valid": false}

	var is_start_eff: bool = port.effective_is_start if not port.effective_segment_id.is_empty() else port.is_start
	var cut_center: Vector2 = Geom2D.xz(Bezier4.eval_point(seg.p0, seg.p1, seg.p2, seg.p3, port.t_cut))
	var tan3: Vector3 = Bezier4.eval_unit_tangent(seg.p0, seg.p1, seg.p2, seg.p3, port.t_cut)
	var out2: Vector2 = Geom2D.xz(tan3)
	if not is_start_eff:
		out2 = -out2
	out2 = out2.normalized() if out2.length_squared() > 0.000001 else port.out_dir

	return {"valid": true, "pos": cut_center + out2 * 2.1}

func _pick_port_sign_badge(node: JunctionNode, pos_2d: Vector2, max_dist: float) -> String:
	var best_pid: String = ""
	var best_d: float = max_dist
	for pid in node.get_effective_port_ids():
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
	# Two crossed vertical planes so the post is visible from every orbit angle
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

# ------------------------------------------------------------------
# Reusable Junction Presets (Save / Apply / Live Rotate & Flip)
# ------------------------------------------------------------------

func refresh_presets() -> void:
	_refresh_jp_list()
	var node: JunctionNode = _get_edit_node()
	if node != null and _jp_box != null:
		_sync_jp_row(node)


func _refresh_jp_list(select_file_id: String = "") -> void:
	if _jp_option == null:
		return
	var prev_id: String = select_file_id
	if prev_id.is_empty():
		var cur_entry: Dictionary = _get_selected_jp_entry()
		prev_id = str(cur_entry.get("file_id", ""))

	_jp_items = JunctionPreset.list_presets()
	_jp_option.clear()
	var sel_idx: int = -1
	for i in range(_jp_items.size()):
		var item: Dictionary = _jp_items[i]
		_jp_option.add_item(str(item.get("name", "?")), i)
		if str(item.get("file_id", "")) == prev_id:
			sel_idx = i

	if not _jp_items.is_empty():
		_jp_option.select(sel_idx if sel_idx >= 0 else 0)
	_jp_last_node_id = ""


func _get_selected_jp_entry() -> Dictionary:
	if _jp_option == null or _jp_items.is_empty():
		return {}
	var idx: int = _jp_option.selected
	if idx < 0 or idx >= _jp_items.size():
		return {}
	return _jp_items[idx]


func _clear_jp_session() -> void:
	_jp_session_active = false
	_jp_session_node_id = ""
	_jp_session_preset.clear()
	_jp_session_pre_dict.clear()
	_jp_last_applied_sig = ""


func _sync_jp_row(node: JunctionNode) -> void:
	if _jp_option == null or node == null or _graph == null:
		return

	# Refresh dropdown labels with [ok] / [x] compatibility markers when junction changes
	var node_changed: bool = (_jp_last_node_id != node.id)
	for i in range(_jp_items.size()):
		var item: Dictionary = _jp_items[i]
		var preset_d: Dictionary = item.get("preset", {})
		var orients: Array[Dictionary] = JunctionPreset.find_valid_orientations(preset_d, node, _graph)
		var mark: String = "[ok]" if not orients.is_empty() else "[x]"
		var legs_n: int = int(item.get("leg_count", 0))
		_jp_option.set_item_text(i, "%s %s (%dL)" % [mark, str(item.get("name", "?")), legs_n])

	var entry: Dictionary = _get_selected_jp_entry()
	if entry.is_empty():
		_jp_valid_orients.clear()
		_jp_btn_apply.disabled = true
		_jp_btn_rotate.disabled = true
		_jp_btn_flip.disabled = true
		_jp_btn_delete.disabled = true
		_jp_status_label.text = _jp_status_text if not _jp_status_text.is_empty() else "No presets"
		_jp_last_node_id = node.id
		return

	var preset: Dictionary = entry.get("preset", {})
	_jp_valid_orients = JunctionPreset.find_valid_orientations(preset, node, _graph)
	if node_changed or _jp_orient_idx >= _jp_valid_orients.size():
		_jp_orient_idx = 0

	var has_fit: bool = not _jp_valid_orients.is_empty()
	_jp_btn_apply.disabled = not has_fit
	_jp_btn_rotate.disabled = (_jp_valid_orients.size() <= 1)
	_jp_btn_flip.disabled = not _has_both_mirror_modes(_jp_valid_orients)
	_jp_btn_delete.disabled = false

	if has_fit:
		var o: Dictionary = _jp_valid_orients[_jp_orient_idx]
		var flip_tag: String = " Flip" if bool(o.get("mirrored", false)) else ""
		var live_tag: String = " *" if (_jp_session_active and _jp_session_node_id == node.id) else ""
		_jp_status_label.text = "Fit %d/%d%s%s" % [_jp_orient_idx + 1, _jp_valid_orients.size(), flip_tag, live_tag]
	else:
		_jp_status_label.text = _jp_status_text if not _jp_status_text.is_empty() else "No match"
	_jp_status_text = ""
	_jp_last_node_id = node.id


func _has_both_mirror_modes(orients: Array[Dictionary]) -> bool:
	var saw_normal: bool = false
	var saw_mirrored: bool = false
	for o in orients:
		if bool(o.get("mirrored", false)):
			saw_mirrored = true
		else:
			saw_normal = true
	return saw_normal and saw_mirrored


func _get_jp_scope_flags() -> Dictionary:
	var idx: int = _jp_scope_option.selected if _jp_scope_option != null else 0
	if idx == 1:
		return {"lanes": false, "controls": true}
	if idx == 2:
		return {"lanes": true, "controls": false}
	return {"lanes": true, "controls": true}


func _restore_jp_pre_state(node: JunctionNode, pre_dict: Dictionary, solve_if_uturn_changed: bool) -> void:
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
	if solve_if_uturn_changed and uturn_changed and _graph != null:
		JunctionSolver.solve_junction(node, _graph)


func _on_jp_save_pressed() -> void:
	var node: JunctionNode = _get_edit_node()
	if node == null or _graph == null:
		return
	if node.get_effective_port_ids().size() < 2:
		_jp_status_text = "Need 2+ legs"
		_sync_jp_row(node)
		return
	var raw_name: String = _jp_name_edit.text.strip_edges()
	if raw_name.is_empty():
		_jp_status_text = "Enter name"
		_sync_jp_row(node)
		return
	var captured: Dictionary = JunctionPreset.capture_from_node(node, _graph, raw_name)
	if captured.is_empty():
		_jp_status_text = "Save failed"
		_sync_jp_row(node)
		return
	var res: Dictionary = JunctionPreset.save_preset(captured, raw_name)
	if bool(res.get("ok", false)):
		_jp_status_text = "Saved!"
		_refresh_jp_list(str(res.get("file_id", "")))
		_jp_name_edit.text = ""
		presets_changed.emit()
	else:
		_jp_status_text = "Save err"
	_sync_jp_row(node)


func _on_jp_delete_pressed() -> void:
	var entry: Dictionary = _get_selected_jp_entry()
	if entry.is_empty():
		return
	var file_id: String = str(entry.get("file_id", ""))
	JunctionPreset.delete_preset(file_id)
	_clear_jp_session()
	_refresh_jp_list()
	_jp_status_text = "Deleted"
	presets_changed.emit()
	var node: JunctionNode = _get_edit_node()
	if node != null:
		_sync_jp_row(node)


func _on_jp_selected(_index: int) -> void:
	_clear_jp_session()
	_jp_orient_idx = 0
	var node: JunctionNode = _get_edit_node()
	if node != null:
		_sync_jp_row(node)


func _on_jp_scope_changed(_index: int) -> void:
	_clear_jp_session()
	var node: JunctionNode = _get_edit_node()
	if node != null:
		_sync_jp_row(node)


func _on_jp_apply_pressed() -> void:
	var node: JunctionNode = _get_edit_node()
	var entry: Dictionary = _get_selected_jp_entry()
	if node == null or _graph == null or entry.is_empty():
		return
	var preset: Dictionary = entry.get("preset", {})
	_jp_valid_orients = JunctionPreset.find_valid_orientations(preset, node, _graph)
	if _jp_valid_orients.is_empty():
		_jp_status_text = "No match"
		_sync_jp_row(node)
		return
	if _jp_orient_idx >= _jp_valid_orients.size():
		_jp_orient_idx = 0

	var scope: Dictionary = _get_jp_scope_flags()
	var cur_sig: String = var_to_str(node.to_dict())
	var reuse_session: bool = (
		_jp_session_active
		and _jp_session_node_id == node.id
		and cur_sig == _jp_last_applied_sig
	)

	if not reuse_session:
		_graph.push_undo_snapshot()
		_jp_session_pre_dict = node.to_dict().duplicate(true)
	else:
		_restore_jp_pre_state(node, _jp_session_pre_dict, not bool(scope["lanes"]))

	_jp_session_active = true
	_jp_session_node_id = node.id
	_jp_session_preset = preset.duplicate(true)
	_jp_session_apply_lanes = bool(scope["lanes"])
	_jp_session_apply_controls = bool(scope["controls"])
	_apply_jp_session_orientation(node)


func _on_jp_rotate_pressed() -> void:
	var node: JunctionNode = _get_edit_node()
	if node == null or _jp_valid_orients.size() <= 1:
		return
	var cur_mirrored: bool = bool(_jp_valid_orients[_jp_orient_idx].get("mirrored", false))
	var next_idx: int = -1
	for step in range(1, _jp_valid_orients.size() + 1):
		var cand: int = (_jp_orient_idx + step) % _jp_valid_orients.size()
		if bool(_jp_valid_orients[cand].get("mirrored", false)) == cur_mirrored:
			next_idx = cand
			break
	if next_idx < 0:
		next_idx = (_jp_orient_idx + 1) % _jp_valid_orients.size()
	_jp_orient_idx = next_idx

	if _jp_session_active and _jp_session_node_id == node.id:
		var cur_sig: String = var_to_str(node.to_dict())
		if cur_sig != _jp_last_applied_sig:
			_graph.push_undo_snapshot()
			_jp_session_pre_dict = node.to_dict().duplicate(true)
		else:
			_restore_jp_pre_state(node, _jp_session_pre_dict, not _jp_session_apply_lanes)
		_apply_jp_session_orientation(node)
	else:
		_sync_jp_row(node)


func _on_jp_flip_pressed() -> void:
	var node: JunctionNode = _get_edit_node()
	if node == null or not _has_both_mirror_modes(_jp_valid_orients):
		return
	var target_mirrored: bool = not bool(_jp_valid_orients[_jp_orient_idx].get("mirrored", false))
	var found_idx: int = -1
	for i in range(_jp_valid_orients.size()):
		if bool(_jp_valid_orients[i].get("mirrored", false)) == target_mirrored:
			found_idx = i
			break
	if found_idx < 0:
		return
	_jp_orient_idx = found_idx

	if _jp_session_active and _jp_session_node_id == node.id:
		var cur_sig: String = var_to_str(node.to_dict())
		if cur_sig != _jp_last_applied_sig:
			_graph.push_undo_snapshot()
			_jp_session_pre_dict = node.to_dict().duplicate(true)
		else:
			_restore_jp_pre_state(node, _jp_session_pre_dict, not _jp_session_apply_lanes)
		_apply_jp_session_orientation(node)
	else:
		_sync_jp_row(node)


func _apply_jp_session_orientation(node: JunctionNode) -> void:
	if node == null or _graph == null or _jp_valid_orients.is_empty():
		return
	var o: Dictionary = _jp_valid_orients[_jp_orient_idx]
	var res: Dictionary = JunctionPreset.apply_to_node(
		_jp_session_preset,
		node,
		_graph,
		int(o.get("rotation", 0)),
		bool(o.get("mirrored", false)),
		_jp_session_apply_lanes,
		_jp_session_apply_controls
	)
	if bool(res.get("ok", false)):
		_jp_last_applied_sig = var_to_str(node.to_dict())
		var skipped: int = int(res.get("skipped_signal_conns", 0))
		if skipped > 0:
			print("[PRESET] Note: skipped ", skipped, " signal connections inactive on ", node.id)
		graph_modified.emit()
	else:
		_jp_status_text = "Failed"
		_sync_jp_row(node)
