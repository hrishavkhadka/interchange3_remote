class_name TrafficSignalController
extends RefCounted

# =============================================================================
# Decoupled Runtime Traffic Signal Controller (Phase 6 — Pure RefCounted).
# Lives strictly outside RoadGraph.to_snapshot(). Advances per-junction clocks
# for junctions with `lights_enabled == true` and maintains an O(1) dictionary
# `conn_key -> SignalState` updated only when a phase or start-buffer flips.
# =============================================================================

enum SignalState {
	NONE,
	GREEN,
	RED
}

enum PhaseSubstate {
	INACTIVE,
	START_BUFFER,
	ACTIVE_GREEN
}

var _runtime_by_node: Dictionary = {}      # node_id (String) -> Dictionary
var _signalized_node_ids: Array[String] = []
var _conn_state: Dictionary = {}           # conn_key (String) -> SignalState (int)

func rebuild(graph: RoadGraph) -> void:
	# Preserve live cycle clocks across unrelated live road edits
	var prev_clocks: Dictionary = {}
	for nid_item in _runtime_by_node.keys():
		var nid: String = str(nid_item)
		var old_rt: Dictionary = _runtime_by_node[nid]
		prev_clocks[nid] = float(old_rt.get("cycle_clock", 0.0))

	_runtime_by_node.clear()
	_signalized_node_ids.clear()
	_conn_state.clear()

	if graph == null:
		return

	for n_item in graph.nodes.values():
		var node: JunctionNode = n_item
		if node == null:
			continue
		node.prune_control_config()
		if node.active_lane_connections.is_empty():
			continue
		if not node.lights_enabled or node.signal_phases.is_empty():
			continue

		var all_conns: Array[String] = node.get_active_conn_keys()
		var active_set: Dictionary = {}
		for ck in all_conns:
			active_set[ck] = true

		var always_green_set: Dictionary = {}
		for ag_ck in node.always_green_conns:
			if active_set.has(ag_ck):
				always_green_set[ag_ck] = true

		var phases_rt: Array[Dictionary] = []
		var total_cycle: float = 0.0
		for phase in node.signal_phases:
			var p_set: Dictionary = {}
			var raw_conns: Array = phase.get("active_conns", [])
			for c_item in raw_conns:
				var ck: String = str(c_item)
				if active_set.has(ck):
					p_set[ck] = true
			var sb: float = maxf(0.0, float(phase.get("start_buffer", JunctionNode.DEFAULT_PHASE_START_BUFFER)))
			var pd: float = maxf(0.1, float(phase.get("phase_duration", JunctionNode.DEFAULT_PHASE_DURATION)))
			var p_total: float = sb + pd
			total_cycle += p_total
			phases_rt.append({
				"active_set": p_set,
				"start_buffer": sb,
				"phase_duration": pd,
				"total": p_total
			})

		if total_cycle <= 0.0 or phases_rt.is_empty():
			continue

		var cycle_offset: float = maxf(0.0, node.signal_cycle_offset)
		var prev_clk: float = float(prev_clocks.get(node.id, 0.0))
		var cycle_clock: float = fposmod(prev_clk, total_cycle)
		var eff_t: float = fposmod(cycle_clock - cycle_offset, total_cycle)
		var resolved: Dictionary = _resolve_phase_at_time(phases_rt, eff_t)

		var rt: Dictionary = {
			"all_conns": all_conns,
			"always_green_set": always_green_set,
			"phases": phases_rt,
			"total_cycle": total_cycle,
			"cycle_offset": cycle_offset,
			"cycle_clock": cycle_clock,
			"phase_idx": int(resolved["phase_idx"]),
			"substate": int(resolved["substate"]),
			"phase_elapsed": float(resolved["phase_elapsed"])
		}
		_runtime_by_node[node.id] = rt
		_signalized_node_ids.append(node.id)
		_apply_node_conn_states(rt)

func clear_all() -> void:
	for nid in _signalized_node_ids:
		var rt: Dictionary = _runtime_by_node[nid]
		var total_cycle: float = float(rt["total_cycle"])
		var cycle_offset: float = float(rt["cycle_offset"])
		rt["cycle_clock"] = 0.0
		var eff_t: float = fposmod(-cycle_offset, total_cycle)
		var resolved: Dictionary = _resolve_phase_at_time(rt["phases"], eff_t)
		rt["phase_idx"] = int(resolved["phase_idx"])
		rt["substate"] = int(resolved["substate"])
		rt["phase_elapsed"] = float(resolved["phase_elapsed"])
		_apply_node_conn_states(rt)

func step(dt: float) -> void:
	if dt <= 0.0 or _signalized_node_ids.is_empty():
		return
	for nid in _signalized_node_ids:
		var rt: Dictionary = _runtime_by_node[nid]
		var total_cycle: float = float(rt["total_cycle"])
		var new_clk: float = fposmod(float(rt["cycle_clock"]) + dt, total_cycle)
		rt["cycle_clock"] = new_clk
		var eff_t: float = fposmod(new_clk - float(rt["cycle_offset"]), total_cycle)
		var resolved: Dictionary = _resolve_phase_at_time(rt["phases"], eff_t)
		var new_idx: int = int(resolved["phase_idx"])
		var new_sub: int = int(resolved["substate"])
		rt["phase_elapsed"] = float(resolved["phase_elapsed"])
		if new_idx != int(rt["phase_idx"]) or new_sub != int(rt["substate"]):
			rt["phase_idx"] = new_idx
			rt["substate"] = new_sub
			_apply_node_conn_states(rt)

# O(1) lookup consumed per-vehicle during approach & reservation evaluation.
func get_signal_state(conn_key: String) -> int:
	return int(_conn_state.get(conn_key, SignalState.NONE))

func is_node_signalized(node_id: String) -> bool:
	return _runtime_by_node.has(node_id)

func get_signalized_node_count() -> int:
	return _signalized_node_ids.size()

# Read-only runtime snapshot for sandbox HUD highlighting and tests.
func get_node_runtime_info(node_id: String) -> Dictionary:
	if not _runtime_by_node.has(node_id):
		return {
			"signalized": false,
			"phase_idx": -1,
			"phase_count": 0,
			"substate": PhaseSubstate.INACTIVE,
			"phase_elapsed": 0.0,
			"phase_total": 0.0,
			"cycle_clock": 0.0,
			"total_cycle": 0.0
		}
	var rt: Dictionary = _runtime_by_node[node_id]
	var phases: Array = rt["phases"]
	var p_idx: int = int(rt["phase_idx"])
	var p_total: float = float((phases[p_idx] as Dictionary)["total"]) if (p_idx >= 0 and p_idx < phases.size()) else 0.0
	return {
		"signalized": true,
		"phase_idx": p_idx,
		"phase_count": phases.size(),
		"substate": int(rt["substate"]),
		"phase_elapsed": float(rt["phase_elapsed"]),
		"phase_total": p_total,
		"cycle_clock": float(rt["cycle_clock"]),
		"total_cycle": float(rt["total_cycle"])
	}

func get_active_green_conns_for_node(node_id: String) -> Array[String]:
	var out: Array[String] = []
	if not _runtime_by_node.has(node_id):
		return out
	var rt: Dictionary = _runtime_by_node[node_id]
	var all_conns: Array = rt["all_conns"]
	for c_item in all_conns:
		var ck: String = str(c_item)
		if int(_conn_state.get(ck, SignalState.NONE)) == SignalState.GREEN:
			out.append(ck)
	return out

# =============================================================================
# Internal Helpers
# =============================================================================

func _resolve_phase_at_time(phases_rt: Array, eff_t: float) -> Dictionary:
	var cursor: float = 0.0
	for i in range(phases_rt.size()):
		var p: Dictionary = phases_rt[i]
		var sb: float = float(p["start_buffer"])
		var p_total: float = float(p["total"])
		if eff_t < cursor + p_total or i == phases_rt.size() - 1:
			var local_t: float = maxf(0.0, eff_t - cursor)
			var sub: int = PhaseSubstate.START_BUFFER if (sb > 0.0 and local_t < sb) else PhaseSubstate.ACTIVE_GREEN
			return {
				"phase_idx": i,
				"substate": sub,
				"phase_elapsed": local_t
			}
		cursor += p_total
	return {
		"phase_idx": 0,
		"substate": PhaseSubstate.INACTIVE,
		"phase_elapsed": 0.0
	}

func _apply_node_conn_states(rt: Dictionary) -> void:
	var all_conns: Array = rt["all_conns"]
	var ag_set: Dictionary = rt["always_green_set"]
	var sub: int = int(rt["substate"])
	if sub == PhaseSubstate.ACTIVE_GREEN:
		var phases: Array = rt["phases"]
		var p_idx: int = int(rt["phase_idx"])
		var p_set: Dictionary = (phases[p_idx] as Dictionary)["active_set"]
		for c_item in all_conns:
			var ck: String = str(c_item)
			_conn_state[ck] = SignalState.GREEN if (ag_set.has(ck) or p_set.has(ck)) else SignalState.RED
	else:
		for c_item in all_conns:
			var ck: String = str(c_item)
			_conn_state[ck] = SignalState.GREEN if ag_set.has(ck) else SignalState.RED
