class_name JunctionNode
extends RefCounted

enum NodeKind {
	ORPHAN,
	ENDPOINT,
	CONTINUATION,
	TRANSITION,
	JUNCTION
}

enum SignType {
	NONE,
	YIELD,
	STOP
}

enum SignalPreset {
	CYCLE_ENTRIES,
	CYCLE_EXITS
}

const DEFAULT_PHASE_START_BUFFER: float = 0.0
const DEFAULT_PHASE_DURATION: float = 7.0

# Persistent graph fields
var id: String = ""
var anchor_pos: Vector3 = Vector3.ZERO
var port_ids: Array[String] = []
var has_manual_overrides: bool = false
var manual_overrides: Dictionary = {} # conn_key ("from_port|from_lane|to_port|to_lane") -> bool

# Persistent Phase 6 junction control fields (serialized; skipped by live runtime clocks)
var port_signs: Dictionary = {}           # port_id (String) -> SignType (int); absent == NONE
var allow_enter_blocked: bool = false
var allow_u_turns: bool = false
var lights_enabled: bool = false
var signal_is_smart: bool = false         # Placeholder for future Smart Traffic Lights tier
var signal_cycle_offset: float = 0.0
var has_custom_signal_plan: bool = false
var control_topology_sig: String = ""
var always_green_conns: Array[String] = [] # Active conn_keys that stay green across all phases
var signal_phases: Array[Dictionary] = []  # [{name, active_conns: Array[String], start_buffer, phase_duration}]

# Computed solver fields (populated by JunctionSolver)
var kind: NodeKind = NodeKind.ORPHAN
var boundary_poly: PackedVector2Array = PackedVector2Array()
var boundary_polys: Array[PackedVector2Array] = []
var corner_records: Array[Dictionary] = []
var is_degenerate: bool = false
var all_lane_connections: Array[Dictionary] = []
var default_lane_connections: Array[Dictionary] = []
var active_lane_connections: Array[Dictionary] = []
var orphan_entry_count: int = 0
var orphan_exit_count: int = 0

# Computed conflict & reservation lookup fields (populated by ConflictDetector via JunctionSolver)
var lane_conflicts: Array[Dictionary] = []
var connector_conflicts: Dictionary = {} # conn_key -> Array[Dictionary] (sorted by my_s_enter)
var connector_lengths: Dictionary = {}   # conn_key -> float (meters)

# Derived close-node spill-over & compound-junction fields (unserialized; populated by JunctionSolver)
var is_swallowed_by_junction: bool = false
var compound_cluster_id: String = ""
var compound_host_id: String = ""
var compound_member_ids: Array[String] = []
var compound_internal_segment_ids: Array[String] = []
var effective_port_ids: Array[String] = []

func is_compound_secondary() -> bool:
	return not compound_cluster_id.is_empty() and not compound_host_id.is_empty() and compound_host_id != id

func is_compound_host() -> bool:
	return not compound_cluster_id.is_empty() and compound_host_id == id and compound_member_ids.size() > 1

func get_effective_port_ids() -> Array[String]:
	if is_compound_secondary():
		return []
	return effective_port_ids if not effective_port_ids.is_empty() else port_ids

func kind_label() -> String:
	match kind:
		NodeKind.ORPHAN:
			return "ORPHAN"
		NodeKind.ENDPOINT:
			return "ENDPOINT"
		NodeKind.CONTINUATION:
			return "CONTINUATION"
		NodeKind.TRANSITION:
			return "TRANSITION"
		NodeKind.JUNCTION:
			return "JUNCTION"
	return "UNKNOWN"

static func sign_label(sign_type: int) -> String:
	match sign_type:
		SignType.YIELD:
			return "YIELD"
		SignType.STOP:
			return "STOP"
	return "NONE"

func has_orphan_lanes() -> bool:
	return (orphan_entry_count + orphan_exit_count) > 0

func get_connector_conflicts(conn_key: String, blocking_only: bool = true) -> Array[Dictionary]:
	var out: Array[Dictionary] = []
	var raw_list: Array = connector_conflicts.get(conn_key, [])
	for item in raw_list:
		var rec: Dictionary = item
		if blocking_only and not bool(rec.get("blocks_reservation", false)):
			continue
		out.append(rec)
	return out

# Checks whether `conn_key` conflicts with any currently reserved connector in `reserved_conns`.
# Accepts either a {conn_key: true} set, a {conn_key: ref_count} map, or a {conn_key: Array[vehicle_ids]} map.
# Returns the earliest blocking conflict along `conn_key`, or {} if clear to proceed.
func get_first_blocked_conflict(conn_key: String, reserved_conns: Dictionary) -> Dictionary:
	if reserved_conns.is_empty():
		return {}
	var raw_list: Array = connector_conflicts.get(conn_key, [])
	for item in raw_list:
		var rec: Dictionary = item
		if not bool(rec.get("blocks_reservation", false)):
			continue
		var other_key: String = str(rec.get("other_conn_key", ""))
		if not reserved_conns.has(other_key):
			continue
		var val: Variant = reserved_conns[other_key]
		if (val is bool and val) \
				or (val is int and val > 0) \
				or (val is Array and not val.is_empty()):
			return rec
	return {}

func count_conflicts_by_type() -> Dictionary:
	var c_cross: int = 0
	var c_merge: int = 0
	var c_div: int = 0
	for rec in lane_conflicts:
		match int(rec.get("type", -1)):
			ConflictDetector.ConflictType.CROSSING:
				c_cross += 1
			ConflictDetector.ConflictType.MERGE:
				c_merge += 1
			ConflictDetector.ConflictType.DIVERGE:
				c_div += 1
	return {
		"crossing": c_cross,
		"merge": c_merge,
		"diverge": c_div,
		"total": lane_conflicts.size()
	}

func set_connection_override(conn_key: String, want_active: bool, is_default_active: bool) -> void:
	if want_active == is_default_active:
		manual_overrides.erase(conn_key)
	else:
		manual_overrides[conn_key] = want_active
	has_manual_overrides = not manual_overrides.is_empty()

func toggle_manual_lane_connection(
	from_port_id: String,
	from_lane: int,
	to_port_id: String,
	to_lane: int
) -> bool:
	var ckey: String = LaneConnectorAlgo.make_connection_key(from_port_id, from_lane, to_port_id, to_lane)
	for conn in all_lane_connections:
		if str(conn.get("from_port_id", "")) == from_port_id \
				and int(conn.get("from_lane", -1)) == from_lane \
				and str(conn.get("to_port_id", "")) == to_port_id \
				and int(conn.get("to_lane", -1)) == to_lane:
			var cur_active: bool = bool(conn.get("is_active", false))
			var is_def: bool = bool(conn.get("is_default_active", false))
			var want_active: bool = not cur_active
			set_connection_override(ckey, want_active, is_def)
			return want_active
	return false

func reset_to_default_connections() -> void:
	has_manual_overrides = false
	manual_overrides.clear()

# =============================================================================
# Phase 6: Port Signs (NONE / YIELD / STOP)
# =============================================================================

func get_port_sign(port_id: String) -> int:
	return int(port_signs.get(port_id, SignType.NONE))

func set_port_sign(port_id: String, sign_type: int) -> void:
	if port_id.is_empty():
		return
	if sign_type == SignType.NONE:
		port_signs.erase(port_id)
	else:
		port_signs[port_id] = clampi(sign_type, SignType.NONE, SignType.STOP)

func cycle_port_sign(port_id: String) -> int:
	var cur: int = get_port_sign(port_id)
	var nxt: int = SignType.NONE
	match cur:
		SignType.NONE:
			nxt = SignType.YIELD
		SignType.YIELD:
			nxt = SignType.STOP
		_:
			nxt = SignType.NONE
	set_port_sign(port_id, nxt)
	return nxt

# =============================================================================
# Phase 6: Regular Traffic Light Configuration
# =============================================================================

func get_active_conn_keys() -> Array[String]:
	var out: Array[String] = []
	for conn in active_lane_connections:
		var ckey: String = LaneConnectorAlgo.make_connection_key(
			str(conn.get("from_port_id", "")),
			int(conn.get("from_lane", 0)),
			str(conn.get("to_port_id", "")),
			int(conn.get("to_lane", 0))
		)
		out.append(ckey)
	return out

func _build_active_conn_set() -> Dictionary:
	var out: Dictionary = {}
	for ckey in get_active_conn_keys():
		out[ckey] = true
	return out

func count_active_entry_ports() -> int:
	var seen: Dictionary = {}
	for conn in active_lane_connections:
		var f_pid: String = str(conn.get("from_port_id", ""))
		if not f_pid.is_empty():
			seen[f_pid] = true
	return seen.size()

func count_active_exit_ports() -> int:
	var seen: Dictionary = {}
	for conn in active_lane_connections:
		var t_pid: String = str(conn.get("to_port_id", ""))
		if not t_pid.is_empty():
			seen[t_pid] = true
	return seen.size()

func set_lights_enabled(enabled: bool) -> void:
	lights_enabled = enabled
	if lights_enabled and signal_phases.is_empty():
		apply_default_signal_preset()

func apply_default_signal_preset() -> void:
	var n_entries: int = count_active_entry_ports()
	var n_exits: int = count_active_exit_ports()
	if n_entries <= n_exits:
		apply_signal_preset(SignalPreset.CYCLE_ENTRIES)
	else:
		apply_signal_preset(SignalPreset.CYCLE_EXITS)

func apply_signal_preset(preset: int) -> void:
	var groups: Dictionary = {} # port_id -> Array[String]
	var ordered_ports: Array[String] = []
	for pid in port_ids:
		if not ordered_ports.has(pid):
			ordered_ports.append(pid)

	for conn in active_lane_connections:
		var f_pid: String = str(conn.get("from_port_id", ""))
		var f_lane: int = int(conn.get("from_lane", 0))
		var t_pid: String = str(conn.get("to_port_id", ""))
		var t_lane: int = int(conn.get("to_lane", 0))
		var ckey: String = LaneConnectorAlgo.make_connection_key(f_pid, f_lane, t_pid, t_lane)
		var g_pid: String = f_pid if preset == SignalPreset.CYCLE_ENTRIES else t_pid
		if not groups.has(g_pid):
			groups[g_pid] = [] as Array[String]
			if not ordered_ports.has(g_pid):
				ordered_ports.append(g_pid)
		(groups[g_pid] as Array[String]).append(ckey)

	signal_phases.clear()
	var prefix: String = "Entry" if preset == SignalPreset.CYCLE_ENTRIES else "Exit"
	var p_num: int = 1
	for pid in ordered_ports:
		if not groups.has(pid):
			continue
		var conns: Array[String] = groups[pid]
		if conns.is_empty():
			continue
		signal_phases.append({
			"name": "%s %d" % [prefix, p_num],
			"active_conns": conns,
			"start_buffer": DEFAULT_PHASE_START_BUFFER,
			"phase_duration": DEFAULT_PHASE_DURATION
		})
		p_num += 1
	has_custom_signal_plan = false

func add_signal_phase(
	phase_name: String = "",
	start_buffer: float = DEFAULT_PHASE_START_BUFFER,
	phase_duration: float = DEFAULT_PHASE_DURATION
) -> int:
	var final_name: String = phase_name.strip_edges()
	if final_name.is_empty():
		final_name = "Phase %d" % (signal_phases.size() + 1)
	var empty_conns: Array[String] = []
	signal_phases.append({
		"name": final_name,
		"active_conns": empty_conns,
		"start_buffer": maxf(0.0, start_buffer),
		"phase_duration": maxf(0.1, phase_duration)
	})
	has_custom_signal_plan = true
	return signal_phases.size() - 1

func remove_signal_phase(idx: int) -> void:
	if idx < 0 or idx >= signal_phases.size():
		return
	signal_phases.remove_at(idx)
	has_custom_signal_plan = true

func move_signal_phase(idx: int, delta: int) -> int:
	var target: int = idx + delta
	if idx < 0 or idx >= signal_phases.size():
		return idx
	if target < 0 or target >= signal_phases.size() or target == idx:
		return idx
	var moved: Dictionary = signal_phases[idx]
	signal_phases.remove_at(idx)
	signal_phases.insert(target, moved)
	has_custom_signal_plan = true
	return target

func toggle_conn_in_phase(idx: int, conn_key: String) -> bool:
	if idx < 0 or idx >= signal_phases.size():
		return false
	var phase: Dictionary = signal_phases[idx]
	var conns: Array[String] = phase.get("active_conns", [] as Array[String])
	var existing_i: int = conns.find(conn_key)
	if existing_i >= 0:
		conns.remove_at(existing_i)
		phase["active_conns"] = conns
		has_custom_signal_plan = true
		return false
	# Only allow adding currently active connectors to a traffic phase
	var active_set: Dictionary = _build_active_conn_set()
	if not active_set.has(conn_key):
		return false
	conns.append(conn_key)
	phase["active_conns"] = conns
	has_custom_signal_plan = true
	return true

func toggle_conn_always_green(conn_key: String) -> bool:
	var existing_i: int = always_green_conns.find(conn_key)
	if existing_i >= 0:
		always_green_conns.remove_at(existing_i)
		has_custom_signal_plan = true
		return false
	var active_set: Dictionary = _build_active_conn_set()
	if not active_set.has(conn_key):
		return false
	always_green_conns.append(conn_key)
	has_custom_signal_plan = true
	return true

# Collective action: adds all active connectors with zero blocking conflicts into `always_green_conns`.
func apply_unconflicted_always_green() -> int:
	var added: int = 0
	for ckey in get_active_conn_keys():
		if not get_connector_conflicts(ckey, true).is_empty():
			continue
		if not always_green_conns.has(ckey):
			always_green_conns.append(ckey)
			added += 1
	if added > 0:
		has_custom_signal_plan = true
	return added

# Returns active connectors that are not in `always_green_conns` and not in any phase.
func get_unassigned_signal_conns() -> Array[String]:
	if not lights_enabled:
		return [] as Array[String]
	var covered: Dictionary = {}
	for ag_key in always_green_conns:
		covered[ag_key] = true
	for phase in signal_phases:
		var conns: Array = phase.get("active_conns", [])
		for c_item in conns:
			covered[str(c_item)] = true
	var missing: Array[String] = []
	for ckey in get_active_conn_keys():
		if not covered.has(ckey):
			missing.append(ckey)
	return missing

func get_total_signal_cycle_sec() -> float:
	var total: float = 0.0
	for phase in signal_phases:
		total += maxf(0.0, float(phase.get("start_buffer", DEFAULT_PHASE_START_BUFFER)))
		total += maxf(0.1, float(phase.get("phase_duration", DEFAULT_PHASE_DURATION)))
	return total

# Safely prunes deleted ports and inactive connectors from signs, always-green, and phases.
# Regenerates default presets only if `lights_enabled == true` and `not has_custom_signal_plan`.
func prune_control_config(valid_port_ids: Array[String] = []) -> void:
	# Preserve a compound secondary node's saved config non-destructively in case it un-fuses later
	if is_compound_secondary():
		return
	var check_ports: Array[String] = get_effective_port_ids() if valid_port_ids.is_empty() else valid_port_ids
	var valid_port_set: Dictionary = {}
	for pid in check_ports:
		valid_port_set[pid] = true

	var stale_ports: Array[String] = []
	for p_item in port_signs.keys():
		var pid: String = str(p_item)
		var st: int = int(port_signs[p_item])
		if not valid_port_set.has(pid) or st == SignType.NONE:
			stale_ports.append(pid)
	for pid in stale_ports:
		port_signs.erase(pid)

	var active_set: Dictionary = _build_active_conn_set()
	var kept_ag: Array[String] = []
	for ckey in always_green_conns:
		if active_set.has(ckey) and not kept_ag.has(ckey):
			kept_ag.append(ckey)
	always_green_conns = kept_ag

	if lights_enabled and not has_custom_signal_plan:
		if active_set.is_empty():
			signal_phases.clear()
		else:
			apply_default_signal_preset()
		return

	var kept_phases: Array[Dictionary] = []
	for phase in signal_phases:
		var raw_conns: Array = phase.get("active_conns", [])
		var kept_conns: Array[String] = []
		var had_removed: bool = false
		for c_item in raw_conns:
			var ckey: String = str(c_item)
			if active_set.has(ckey):
				if not kept_conns.has(ckey):
					kept_conns.append(ckey)
			else:
				had_removed = true
		# Preserve intentionally blank newly-added phases, but drop phases emptied by topology deletion
		if had_removed and kept_conns.is_empty():
			continue
		kept_phases.append({
			"name": str(phase.get("name", "Phase")),
			"active_conns": kept_conns,
			"start_buffer": maxf(0.0, float(phase.get("start_buffer", DEFAULT_PHASE_START_BUFFER))),
			"phase_duration": maxf(0.1, float(phase.get("phase_duration", DEFAULT_PHASE_DURATION)))
		})
	signal_phases = kept_phases

# =============================================================================
# Serialization (Deep-Copied for Safe Undo/Redo Snapshots)
# =============================================================================

static func from_dict(d: Dictionary) -> JunctionNode:
	var n := JunctionNode.new()
	n.id = str(d.get("id", ""))
	n.anchor_pos = d.get("anchor_pos", Vector3.ZERO)
	var raw_pids: Array = d.get("port_ids", [])
	for pid_item in raw_pids:
		n.port_ids.append(str(pid_item))
	var raw_ov: Dictionary = d.get("manual_overrides", {})
	for k_item in raw_ov.keys():
		n.manual_overrides[str(k_item)] = bool(raw_ov[k_item])
	n.has_manual_overrides = not n.manual_overrides.is_empty()

	var raw_signs: Dictionary = d.get("port_signs", {})
	for s_item in raw_signs.keys():
		var st: int = int(raw_signs[s_item])
		if st != SignType.NONE:
			n.port_signs[str(s_item)] = clampi(st, SignType.NONE, SignType.STOP)

	n.allow_enter_blocked = bool(d.get("allow_enter_blocked", false))
	n.allow_u_turns = bool(d.get("allow_u_turns", false))
	n.lights_enabled = bool(d.get("lights_enabled", false))
	n.signal_is_smart = bool(d.get("signal_is_smart", false))
	n.signal_cycle_offset = maxf(0.0, float(d.get("signal_cycle_offset", 0.0)))
	n.has_custom_signal_plan = bool(d.get("has_custom_signal_plan", false))

	var raw_ag: Array = d.get("always_green_conns", [])
	for ag_item in raw_ag:
		n.always_green_conns.append(str(ag_item))

	var raw_phases: Array = d.get("signal_phases", [])
	for p_item in raw_phases:
		var p: Dictionary = p_item
		var conns: Array[String] = []
		var raw_conns: Array = p.get("active_conns", [])
		for c_item in raw_conns:
			conns.append(str(c_item))
		n.signal_phases.append({
			"name": str(p.get("name", "Phase")),
			"active_conns": conns,
			"start_buffer": maxf(0.0, float(p.get("start_buffer", DEFAULT_PHASE_START_BUFFER))),
			"phase_duration": maxf(0.1, float(p.get("phase_duration", DEFAULT_PHASE_DURATION)))
		})
	return n

func to_dict() -> Dictionary:
	var pids: Array[String] = []
	for pid in port_ids:
		pids.append(pid)
	var overrides_copy: Dictionary = {}
	for k_item in manual_overrides.keys():
		overrides_copy[str(k_item)] = bool(manual_overrides[k_item])

	var signs_copy: Dictionary = {}
	for s_item in port_signs.keys():
		var st: int = int(port_signs[s_item])
		if st != SignType.NONE:
			signs_copy[str(s_item)] = st

	var ag_copy: Array[String] = []
	for ckey in always_green_conns:
		ag_copy.append(ckey)

	var phases_copy: Array[Dictionary] = []
	for phase in signal_phases:
		var conns_copy: Array[String] = []
		var raw_conns: Array = phase.get("active_conns", [])
		for c_item in raw_conns:
			conns_copy.append(str(c_item))
		phases_copy.append({
			"name": str(phase.get("name", "Phase")),
			"active_conns": conns_copy,
			"start_buffer": maxf(0.0, float(phase.get("start_buffer", DEFAULT_PHASE_START_BUFFER))),
			"phase_duration": maxf(0.1, float(phase.get("phase_duration", DEFAULT_PHASE_DURATION)))
		})

	return {
		"id": id,
		"anchor_pos": anchor_pos,
		"port_ids": pids,
		"has_manual_overrides": has_manual_overrides,
		"manual_overrides": overrides_copy,
		"port_signs": signs_copy,
		"allow_enter_blocked": allow_enter_blocked,
		"allow_u_turns": allow_u_turns,
		"lights_enabled": lights_enabled,
		"signal_is_smart": signal_is_smart,
		"signal_cycle_offset": signal_cycle_offset,
		"has_custom_signal_plan": has_custom_signal_plan,
		"always_green_conns": ag_copy,
		"signal_phases": phases_copy
	}

func reset_signals_to_default_preset() -> void:
	always_green_conns.clear()
	signal_phases.clear()
	has_custom_signal_plan = false
	if not lights_enabled:
		return
	var in_ports: Dictionary = {}
	var out_ports: Dictionary = {}
	for conn in active_lane_connections:
		in_ports[str(conn["from_port_id"])] = true
		out_ports[str(conn["to_port_id"])] = true
	var preset: int = SignalPreset.CYCLE_ENTRIES if in_ports.size() <= out_ports.size() else SignalPreset.CYCLE_EXITS
	apply_signal_preset(preset)
	has_custom_signal_plan = false
