class_name JunctionPreset
extends RefCounted

const SCHEMA_VERSION: int = 1
const DEFAULT_PRESETS_DIR: String = "user://presets"


# ------------------------------------------------------------------
# Logical Layout Inspection (Clockwise Legs + Driver-View Lanes)
# ------------------------------------------------------------------

# Builds a location-independent ordered list of legs for a junction:
#   legs[leg_idx] = {
#     "port_id": String,
#     "in_lanes": Array[int],   # raw lane_index values sorted left-to-right from driver view
#     "out_lanes": Array[int],  # raw lane_index values sorted left-to-right from driver view
#     "in_count": int,
#     "out_count": int
#   }
static func describe_junction_layout(node: JunctionNode, graph: RoadGraph) -> Array[Dictionary]:
	var out: Array[Dictionary] = []
	if node == null or graph == null:
		return out

	var entries: Array[Dictionary] = []
	for pid in node.get_effective_port_ids():
		var port: ConnectionPort = graph.ports.get(pid)
		if port == null:
			continue
		var pos_2d: Vector2 = Geom2D.xz(port.world_pos)
		var out_dir: Vector2 = port.out_dir
		if out_dir.length_squared() < 1e-6:
			out_dir = Vector2.RIGHT
		else:
			out_dir = out_dir.normalized()
		entries.append({
			"port": port,
			"port_id": pid,
			"pos_2d": pos_2d,
			"out_dir": out_dir,
			"sort_key": 0.0
		})

	var n: int = entries.size()
	if n == 0:
		return out

	if n > 1:
		var centroid: Vector2 = Vector2.ZERO
		for entry in entries:
			centroid += entry["pos_2d"] as Vector2
		centroid /= float(n)

		var r_ports: float = 0.0
		for entry in entries:
			var d: float = (entry["pos_2d"] as Vector2).distance_to(centroid)
			if d > r_ports:
				r_ports = d

		var probe_dist: float = r_ports + 4.0
		for entry in entries:
			var probe: Vector2 = (entry["pos_2d"] as Vector2) + (entry["out_dir"] as Vector2) * probe_dist
			var rel: Vector2 = probe - centroid
			entry["sort_key"] = fposmod(atan2(rel.y, rel.x), TAU)

		entries.sort_custom(Callable(JunctionPreset, "_cmp_sort_key"))

	for entry in entries:
		var port: ConnectionPort = entry["port"]
		var in_lanes: Array[int] = _sorted_driver_lanes(port, true)
		var out_lanes: Array[int] = _sorted_driver_lanes(port, false)
		out.append({
			"port_id": str(entry["port_id"]),
			"in_lanes": in_lanes,
			"out_lanes": out_lanes,
			"in_count": in_lanes.size(),
			"out_count": out_lanes.size()
		})

	return out


static func _sorted_driver_lanes(port: ConnectionPort, want_incoming: bool) -> Array[int]:
	var out_dir: Vector2 = port.out_dir
	if out_dir.length_squared() < 1e-6:
		out_dir = Vector2.RIGHT
	else:
		out_dir = out_dir.normalized()

	var origin_2d: Vector2 = Geom2D.xz(port.world_pos)
	var travel_ref: Vector2 = -out_dir if want_incoming else out_dir
	var driver_right: Vector2 = Geom2D.right_normal(travel_ref)

	var items: Array[Dictionary] = []
	for a_item in port.lane_anchors:
		var a_dict: Dictionary = a_item
		if bool(a_dict.get("is_incoming", false)) != want_incoming:
			continue
		var pos_2d: Vector2 = a_dict.get("pos", Vector2.ZERO)
		var lat_key: float = (pos_2d - origin_2d).dot(driver_right)
		items.append({
			"lane_index": int(a_dict.get("lane_index", 0)),
			"lat_key": lat_key
		})

	items.sort_custom(Callable(JunctionPreset, "_cmp_lat_key"))

	var indices: Array[int] = []
	for item in items:
		indices.append(int(item["lane_index"]))
	return indices


static func format_signature(legs_sig: Array) -> String:
	if legs_sig.is_empty():
		return "0 legs"
	var parts: Array[String] = []
	for leg_item in legs_sig:
		var leg: Dictionary = leg_item
		parts.append("%d/%d" % [int(leg.get("in", 0)), int(leg.get("out", 0))])
	return "%d legs [%s]" % [legs_sig.size(), ", ".join(parts)]


# ------------------------------------------------------------------
# Capture (Save Junction -> Location-Independent Blueprint)
# ------------------------------------------------------------------

static func capture_from_node(
	node: JunctionNode,
	graph: RoadGraph,
	preset_name: String,
	description: String = ""
) -> Dictionary:
	if node == null or graph == null:
		return {}

	var layout: Array[Dictionary] = describe_junction_layout(node, graph)
	if layout.size() < 2:
		return {}

	# Build reverse lookup maps: port_id -> leg_idx, and raw lane_index -> driver-view slot index
	var port_to_leg: Dictionary = {}
	var port_in_slot: Dictionary = {}
	var port_out_slot: Dictionary = {}
	var legs_sig: Array[Dictionary] = []

	for leg_idx in range(layout.size()):
		var leg: Dictionary = layout[leg_idx]
		var pid: String = str(leg["port_id"])
		port_to_leg[pid] = leg_idx

		var in_map: Dictionary = {}
		var in_lanes: Array[int] = leg["in_lanes"]
		for slot_idx in range(in_lanes.size()):
			in_map[in_lanes[slot_idx]] = slot_idx
		port_in_slot[pid] = in_map

		var out_map: Dictionary = {}
		var out_lanes: Array[int] = leg["out_lanes"]
		for slot_idx in range(out_lanes.size()):
			out_map[out_lanes[slot_idx]] = slot_idx
		port_out_slot[pid] = out_map

		legs_sig.append({
			"in": in_lanes.size(),
			"out": out_lanes.size()
		})

	# Active lane connections stored in relative [from_leg, from_in_slot, to_leg, to_out_slot] form
	var active_rel_conns: Array[Array] = []
	var seen_rel: Dictionary = {}
	for conn_item in node.active_lane_connections:
		var conn: Dictionary = conn_item
		var ckey: String = _extract_conn_key(conn)
		var rel: Array[int] = _conn_key_to_relative(ckey, port_to_leg, port_in_slot, port_out_slot)
		if rel.is_empty():
			continue
		var rtag: String = _rel_tag(rel)
		if seen_rel.has(rtag):
			continue
		seen_rel[rtag] = true
		active_rel_conns.append(rel)

	# Port signs stored by relative leg index
	var rel_signs: Dictionary = {}
	for leg_idx in range(layout.size()):
		var pid: String = str(layout[leg_idx]["port_id"])
		var st: int = node.get_port_sign(pid)
		if st != JunctionNode.SignType.NONE:
			rel_signs[str(leg_idx)] = st

	# Always Green connectors stored in relative form
	var rel_always_green: Array[Array] = []
	for ckey in node.always_green_conns:
		var rel: Array[int] = _conn_key_to_relative(ckey, port_to_leg, port_in_slot, port_out_slot)
		if not rel.is_empty():
			rel_always_green.append(rel)

	# Signal phases stored in relative form
	var rel_phases: Array[Dictionary] = []
	for phase in node.signal_phases:
		var phase_rel_conns: Array[Array] = []
		var raw_conns: Array = phase.get("active_conns", [])
		for c_item in raw_conns:
			var rel: Array[int] = _conn_key_to_relative(str(c_item), port_to_leg, port_in_slot, port_out_slot)
			if not rel.is_empty():
				phase_rel_conns.append(rel)
		rel_phases.append({
			"name": str(phase.get("name", "Phase")),
			"start_buffer": maxf(0.0, float(phase.get("start_buffer", JunctionNode.DEFAULT_PHASE_START_BUFFER))),
			"phase_duration": maxf(0.1, float(phase.get("phase_duration", JunctionNode.DEFAULT_PHASE_DURATION))),
			"conns": phase_rel_conns
		})

	var now_utc: String = Time.get_datetime_string_from_system(true)
	return {
		"schema_version": SCHEMA_VERSION,
		"meta": {
			"name": preset_name.strip_edges(),
			"description": description,
			"created_utc": now_utc,
			"modified_utc": now_utc,
			"signature_text": format_signature(legs_sig)
		},
		"layout": {
			"leg_count": legs_sig.size(),
			"legs": legs_sig
		},
		"lanes": {
			"allow_u_turns": node.allow_u_turns,
			"active_conns": active_rel_conns
		},
		"controls": {
			"port_signs": rel_signs,
			"allow_enter_blocked": node.allow_enter_blocked,
			"lights_enabled": node.lights_enabled,
			"signal_is_smart": node.signal_is_smart,
			"signal_cycle_offset": node.signal_cycle_offset,
			"has_custom_signal_plan": node.has_custom_signal_plan,
			"always_green": rel_always_green,
			"signal_phases": rel_phases
		}
	}


# ------------------------------------------------------------------
# Orientation Matching (Rotation + Mirroring)
# ------------------------------------------------------------------

# Checks if the preset matches the target junction at a specific rotation and mirror state.
# Rotation shifts source leg i -> (i + rotation) mod N.
# Mirroring flips clockwise order: source leg i -> (rotation - i) mod N,
# and mirrors left-to-right lane slots on every leg.
static func orientation_matches(
	preset: Dictionary,
	target_layout: Array[Dictionary],
	rotation: int,
	mirrored: bool
) -> bool:
	var layout_dict: Dictionary = preset.get("layout", {}) if typeof(preset.get("layout", {})) == TYPE_DICTIONARY else {}
	var preset_legs: Array = layout_dict.get("legs", [])
	var n: int = preset_legs.size()
	if n < 2 or target_layout.size() != n:
		return false

	for src_leg in range(n):
		var dst_leg: int = _map_leg_index(src_leg, n, rotation, mirrored)
		var p_leg: Dictionary = preset_legs[src_leg]
		var t_leg: Dictionary = target_layout[dst_leg]
		if int(p_leg.get("in", 0)) != int(t_leg.get("in_count", 0)):
			return false
		if int(p_leg.get("out", 0)) != int(t_leg.get("out_count", 0)):
			return false
	return true


# Returns all valid orientations for this preset on the target junction:
#   Array of { "rotation": int, "mirrored": bool }
# Non-mirrored rotations come first, followed by mirrored rotations.
static func find_valid_orientations(
	preset: Dictionary,
	node: JunctionNode,
	graph: RoadGraph
) -> Array[Dictionary]:
	var valid: Array[Dictionary] = []
	if node == null or graph == null or preset.is_empty():
		return valid
	var target_layout: Array[Dictionary] = describe_junction_layout(node, graph)
	var n: int = target_layout.size()
	if n < 2:
		return valid

	for mirrored_int in [0, 1]:
		var mirrored: bool = (mirrored_int == 1)
		for rot in range(n):
			if orientation_matches(preset, target_layout, rot, mirrored):
				valid.append({
					"rotation": rot,
					"mirrored": mirrored
				})
	return valid


# ------------------------------------------------------------------
# Apply Preset to Target Junction (Independent Deep Instantiation)
# ------------------------------------------------------------------

static func apply_to_node(
	preset: Dictionary,
	node: JunctionNode,
	graph: RoadGraph,
	rotation: int = 0,
	mirrored: bool = false,
	apply_lanes: bool = true,
	apply_controls: bool = true
) -> Dictionary:
	if node == null or graph == null or preset.is_empty():
		return {"ok": false, "error": "Missing preset, node, or graph"}
	if not apply_lanes and not apply_controls:
		return {"ok": false, "error": "Nothing selected to apply"}

	var target_layout: Array[Dictionary] = describe_junction_layout(node, graph)
	var n: int = target_layout.size()
	if not orientation_matches(preset, target_layout, rotation, mirrored):
		var layout_dict: Dictionary = preset.get("layout", {}) if typeof(preset.get("layout", {})) == TYPE_DICTIONARY else {}
		var sig_text: String = format_signature(layout_dict.get("legs", []))
		return {
			"ok": false,
			"error": "Junction layout does not match preset (%s) at rot=%d mirrored=%s" % [sig_text, rotation, str(mirrored)]
		}

	var lanes_section: Dictionary = preset.get("lanes", {}) if typeof(preset.get("lanes", {})) == TYPE_DICTIONARY else {}
	var controls_section: Dictionary = preset.get("controls", {}) if typeof(preset.get("controls", {})) == TYPE_DICTIONARY else {}

	# 1. Apply Lane Connectors (independent of source junction defaults)
	if apply_lanes:
		var want_uturns: bool = bool(lanes_section.get("allow_u_turns", false))
		node.allow_u_turns = want_uturns if n >= 2 else false
		node.reset_to_default_connections()
		# First solve ensures all_lane_connections (including U-turns if enabled) and defaults are fresh
		JunctionSolver.solve_junction(node, graph)

		var desired_keys: Dictionary = {}
		var raw_active: Array = lanes_section.get("active_conns", [])
		for rel_item in raw_active:
			var mapped_key: String = _relative_to_conn_key(rel_item, target_layout, rotation, mirrored)
			if not mapped_key.is_empty():
				desired_keys[mapped_key] = true

		for conn_item in node.all_lane_connections:
			var conn: Dictionary = conn_item
			var ckey: String = _extract_conn_key(conn)
			if ckey.is_empty():
				continue
			var is_def: bool = bool(conn.get("is_default_active", false))
			var want_active: bool = desired_keys.has(ckey)
			node.set_connection_override(ckey, want_active, is_def)

		JunctionSolver.solve_junction(node, graph)

	# 2. Apply Signs, Keep-Clear, and Traffic Lights (independent fresh copies)
	var dropped_signal_conns: int = 0
	if apply_controls:
		# Build fast set of currently active connector keys on the target junction
		var active_key_set: Dictionary = {}
		for conn_item in node.active_lane_connections:
			var ckey: String = _extract_conn_key(conn_item as Dictionary)
			if not ckey.is_empty():
				active_key_set[ckey] = true

		# Port signs
		node.port_signs.clear()
		var raw_signs: Dictionary = controls_section.get("port_signs", {}) if typeof(controls_section.get("port_signs", {})) == TYPE_DICTIONARY else {}
		for k_item in raw_signs.keys():
			var src_leg: int = int(str(k_item))
			if src_leg < 0 or src_leg >= n:
				continue
			var dst_leg: int = _map_leg_index(src_leg, n, rotation, mirrored)
			var dst_pid: String = str(target_layout[dst_leg]["port_id"])
			var st: int = clampi(int(raw_signs[k_item]), JunctionNode.SignType.NONE, JunctionNode.SignType.STOP)
			if st != JunctionNode.SignType.NONE:
				node.set_port_sign(dst_pid, st)

		node.allow_enter_blocked = bool(controls_section.get("allow_enter_blocked", false))
		node.lights_enabled = bool(controls_section.get("lights_enabled", false))
		node.signal_is_smart = bool(controls_section.get("signal_is_smart", false))
		node.signal_cycle_offset = maxf(0.0, float(controls_section.get("signal_cycle_offset", 0.0)))
		node.has_custom_signal_plan = bool(controls_section.get("has_custom_signal_plan", false))

		# Always Green connectors
		var new_ag: Array[String] = []
		var ag_seen: Dictionary = {}
		var raw_ag: Array = controls_section.get("always_green", [])
		for rel_item in raw_ag:
			var mapped_key: String = _relative_to_conn_key(rel_item, target_layout, rotation, mirrored)
			if mapped_key.is_empty():
				continue
			if active_key_set.has(mapped_key):
				if not ag_seen.has(mapped_key):
					ag_seen[mapped_key] = true
					new_ag.append(mapped_key)
			else:
				dropped_signal_conns += 1
		node.always_green_conns = new_ag

		# Signal phases
		var new_phases: Array[Dictionary] = []
		var raw_phases: Array = controls_section.get("signal_phases", [])
		for p_item in raw_phases:
			if typeof(p_item) != TYPE_DICTIONARY:
				continue
			var p: Dictionary = p_item
			var p_conns: Array[String] = []
			var p_seen: Dictionary = {}
			var raw_p_conns: Array = p.get("conns", [])
			for rel_item in raw_p_conns:
				var mapped_key: String = _relative_to_conn_key(rel_item, target_layout, rotation, mirrored)
				if mapped_key.is_empty():
					continue
				if active_key_set.has(mapped_key):
					if not p_seen.has(mapped_key):
						p_seen[mapped_key] = true
						p_conns.append(mapped_key)
				else:
					dropped_signal_conns += 1
			new_phases.append({
				"name": str(p.get("name", "Phase")),
				"active_conns": p_conns,
				"start_buffer": maxf(0.0, float(p.get("start_buffer", JunctionNode.DEFAULT_PHASE_START_BUFFER))),
				"phase_duration": maxf(0.1, float(p.get("phase_duration", JunctionNode.DEFAULT_PHASE_DURATION)))
			})
		node.signal_phases = new_phases

		# Ensure lights plan is valid and pruned cleanly
		node.prune_control_config()

	var preset_meta: Dictionary = preset.get("meta", {}) if typeof(preset.get("meta", {})) == TYPE_DICTIONARY else {}
	print("[PRESET] Applied '", str(preset_meta.get("name", "")), "' to ", node.id,
		" (rot=", rotation, ", mirrored=", mirrored,
		", lanes=", apply_lanes, ", controls=", apply_controls,
		", skipped_inactive_signal_conns=", dropped_signal_conns, ")")

	return {
		"ok": true,
		"error": "",
		"rotation": rotation,
		"mirrored": mirrored,
		"skipped_signal_conns": dropped_signal_conns
	}


# ------------------------------------------------------------------
# Disk Persistence (user://presets/*.json)
# ------------------------------------------------------------------

static func save_preset(
	preset: Dictionary,
	preset_name: String,
	dir_path: String = DEFAULT_PRESETS_DIR
) -> Dictionary:
	if preset.is_empty():
		return {"ok": false, "error": "Preset data is empty", "path": ""}
	var safe: String = NetworkSerializer.sanitize_name(preset_name)
	if safe.is_empty():
		return {"ok": false, "error": "Preset name is empty or invalid", "path": ""}
	if not NetworkSerializer.ensure_dir(dir_path):
		return {"ok": false, "error": "Could not create presets directory: %s" % dir_path, "path": ""}

	var path: String = "%s/%s.json" % [dir_path, safe]
	var copy_data: Dictionary = preset.duplicate(true)
	var meta: Dictionary = copy_data.get("meta", {}) if typeof(copy_data.get("meta", {})) == TYPE_DICTIONARY else {}
	meta["name"] = preset_name.strip_edges()
	meta["modified_utc"] = Time.get_datetime_string_from_system(true)
	copy_data["meta"] = meta

	var f: FileAccess = FileAccess.open(path, FileAccess.WRITE)
	if f == null:
		return {"ok": false, "error": "Failed to write preset file: %s" % path, "path": path}
	f.store_string(JSON.stringify(copy_data, "\t"))
	f.close()

	print("[PRESET] Saved junction preset '", safe, "' -> ", path)
	return {"ok": true, "error": "", "file_id": safe, "path": path, "preset": copy_data}


static func load_preset(preset_name: String, dir_path: String = DEFAULT_PRESETS_DIR) -> Dictionary:
	var safe: String = NetworkSerializer.sanitize_name(preset_name)
	if safe.is_empty():
		return {"ok": false, "error": "Preset name is empty or invalid", "path": "", "preset": {}}
	return load_preset_from_path("%s/%s.json" % [dir_path, safe])


static func load_preset_from_path(path: String) -> Dictionary:
	if not FileAccess.file_exists(path):
		return {"ok": false, "error": "Preset file not found: %s" % path, "path": path, "preset": {}}
	var f: FileAccess = FileAccess.open(path, FileAccess.READ)
	if f == null:
		return {"ok": false, "error": "Failed to open preset file: %s" % path, "path": path, "preset": {}}
	var parsed: Variant = JSON.parse_string(f.get_as_text())
	f.close()
	if typeof(parsed) != TYPE_DICTIONARY:
		return {"ok": false, "error": "Invalid JSON in preset file: %s" % path, "path": path, "preset": {}}

	var normalized: Dictionary = _normalize_preset(parsed as Dictionary, path.get_file().get_basename())
	return {"ok": true, "error": "", "path": path, "preset": normalized}


static func list_presets(dir_path: String = DEFAULT_PRESETS_DIR) -> Array[Dictionary]:
	var out: Array[Dictionary] = []
	if not DirAccess.dir_exists_absolute(dir_path):
		return out
	var dir: DirAccess = DirAccess.open(dir_path)
	if dir == null:
		return out

	dir.list_dir_begin()
	var fname: String = dir.get_next()
	while not fname.is_empty():
		if not dir.current_is_dir() and fname.to_lower().ends_with(".json"):
			var full_path: String = "%s/%s" % [dir_path, fname]
			var loaded: Dictionary = load_preset_from_path(full_path)
			if bool(loaded.get("ok", false)):
				var p: Dictionary = loaded.get("preset", {})
				var meta: Dictionary = p.get("meta", {})
				var layout_d: Dictionary = p.get("layout", {})
				out.append({
					"file_id": fname.get_basename(),
					"name": str(meta.get("name", fname.get_basename())),
					"path": full_path,
					"leg_count": int(layout_d.get("leg_count", 0)),
					"signature_text": str(meta.get("signature_text", "")),
					"preset": p
				})
		fname = dir.get_next()
	dir.list_dir_end()

	out.sort_custom(Callable(JunctionPreset, "_cmp_preset_entry"))
	return out


static func delete_preset(preset_name: String, dir_path: String = DEFAULT_PRESETS_DIR) -> Dictionary:
	var safe: String = NetworkSerializer.sanitize_name(preset_name)
	var path: String = "%s/%s.json" % [dir_path, safe]
	if safe.is_empty() or not FileAccess.file_exists(path):
		return {"ok": false, "error": "Preset file not found", "path": path}
	var err: Error = DirAccess.remove_absolute(path)
	if err != OK:
		return {"ok": false, "error": "Failed to delete preset: %s" % path, "path": path}
	print("[PRESET] Deleted junction preset: ", path)
	return {"ok": true, "error": "", "path": path}


# ------------------------------------------------------------------
# Internal Helpers
# ------------------------------------------------------------------

static func _map_leg_index(src_leg: int, leg_count: int, rotation: int, mirrored: bool) -> int:
	if mirrored:
		return posmod(rotation - src_leg, leg_count)
	return posmod(src_leg + rotation, leg_count)


static func _map_lane_slot(src_slot: int, lane_count: int, mirrored: bool) -> int:
	if mirrored:
		return (lane_count - 1) - src_slot
	return src_slot


static func _extract_conn_key(conn: Dictionary) -> String:
	var direct: String = str(conn.get("key", ""))
	if not direct.is_empty():
		return direct
	var alt: String = str(conn.get("conn_key", ""))
	if not alt.is_empty():
		return alt
	var fp: String = str(conn.get("from_port_id", ""))
	var tp: String = str(conn.get("to_port_id", ""))
	if not fp.is_empty() and not tp.is_empty():
		return LaneConnectorAlgo.make_connection_key(
			fp,
			int(conn.get("from_lane", 0)),
			tp,
			int(conn.get("to_lane", 0))
		)
	return ""


static func _conn_key_to_relative(
	ckey: String,
	port_to_leg: Dictionary,
	port_in_slot: Dictionary,
	port_out_slot: Dictionary
) -> Array[int]:
	var parts: PackedStringArray = ckey.split("|")
	if parts.size() != 4:
		return []
	var from_pid: String = parts[0]
	var from_lane: int = int(parts[1])
	var to_pid: String = parts[2]
	var to_lane: int = int(parts[3])

	if not port_to_leg.has(from_pid) or not port_to_leg.has(to_pid):
		return []
	var in_map: Dictionary = port_in_slot.get(from_pid, {})
	var out_map: Dictionary = port_out_slot.get(to_pid, {})
	if not in_map.has(from_lane) or not out_map.has(to_lane):
		return []

	var out_arr: Array[int] = [
		int(port_to_leg[from_pid]),
		int(in_map[from_lane]),
		int(port_to_leg[to_pid]),
		int(out_map[to_lane])
	]
	return out_arr


static func _relative_to_conn_key(
	rel_item: Variant,
	target_layout: Array[Dictionary],
	rotation: int,
	mirrored: bool
) -> String:
	if not (rel_item is Array):
		return ""
	var rel: Array = rel_item
	if rel.size() != 4:
		return ""

	var n: int = target_layout.size()
	var src_from_leg: int = int(rel[0])
	var src_from_slot: int = int(rel[1])
	var src_to_leg: int = int(rel[2])
	var src_to_slot: int = int(rel[3])

	if src_from_leg < 0 or src_from_leg >= n or src_to_leg < 0 or src_to_leg >= n:
		return ""

	var dst_from_leg: int = _map_leg_index(src_from_leg, n, rotation, mirrored)
	var dst_to_leg: int = _map_leg_index(src_to_leg, n, rotation, mirrored)

	var from_leg_dict: Dictionary = target_layout[dst_from_leg]
	var to_leg_dict: Dictionary = target_layout[dst_to_leg]
	var from_in_lanes: Array[int] = from_leg_dict["in_lanes"]
	var to_out_lanes: Array[int] = to_leg_dict["out_lanes"]

	if src_from_slot < 0 or src_from_slot >= from_in_lanes.size():
		return ""
	if src_to_slot < 0 or src_to_slot >= to_out_lanes.size():
		return ""

	var dst_from_slot: int = _map_lane_slot(src_from_slot, from_in_lanes.size(), mirrored)
	var dst_to_slot: int = _map_lane_slot(src_to_slot, to_out_lanes.size(), mirrored)

	return LaneConnectorAlgo.make_connection_key(
		str(from_leg_dict["port_id"]),
		from_in_lanes[dst_from_slot],
		str(to_leg_dict["port_id"]),
		to_out_lanes[dst_to_slot]
	)


static func _normalize_preset(raw: Dictionary, fallback_name: String) -> Dictionary:
	var meta_raw: Dictionary = raw.get("meta", {}) if typeof(raw.get("meta", {})) == TYPE_DICTIONARY else {}
	var layout_raw: Dictionary = raw.get("layout", {}) if typeof(raw.get("layout", {})) == TYPE_DICTIONARY else {}
	var lanes_raw: Dictionary = raw.get("lanes", {}) if typeof(raw.get("lanes", {})) == TYPE_DICTIONARY else {}
	var controls_raw: Dictionary = raw.get("controls", {}) if typeof(raw.get("controls", {})) == TYPE_DICTIONARY else {}

	var legs_clean: Array[Dictionary] = []
	var raw_legs: Array = layout_raw.get("legs", [])
	for l_item in raw_legs:
		if typeof(l_item) != TYPE_DICTIONARY:
			continue
		var ld: Dictionary = l_item
		legs_clean.append({
			"in": maxi(0, int(ld.get("in", 0))),
			"out": maxi(0, int(ld.get("out", 0)))
		})

	var active_clean: Array[Array] = []
	for c_item in lanes_raw.get("active_conns", []):
		var quad: Array[int] = _to_int_quad(c_item)
		if not quad.is_empty():
			active_clean.append(quad)

	var signs_clean: Dictionary = {}
	var raw_signs: Dictionary = controls_raw.get("port_signs", {}) if typeof(controls_raw.get("port_signs", {})) == TYPE_DICTIONARY else {}
	for k_item in raw_signs.keys():
		var st: int = clampi(int(raw_signs[k_item]), JunctionNode.SignType.NONE, JunctionNode.SignType.STOP)
		if st != JunctionNode.SignType.NONE:
			signs_clean[str(int(str(k_item)))] = st

	var ag_clean: Array[Array] = []
	for c_item in controls_raw.get("always_green", []):
		var quad: Array[int] = _to_int_quad(c_item)
		if not quad.is_empty():
			ag_clean.append(quad)

	var phases_clean: Array[Dictionary] = []
	for p_item in controls_raw.get("signal_phases", []):
		if typeof(p_item) != TYPE_DICTIONARY:
			continue
		var pd: Dictionary = p_item
		var p_conns: Array[Array] = []
		for c_item in pd.get("conns", []):
			var quad: Array[int] = _to_int_quad(c_item)
			if not quad.is_empty():
				p_conns.append(quad)
		phases_clean.append({
			"name": str(pd.get("name", "Phase")),
			"start_buffer": maxf(0.0, float(pd.get("start_buffer", JunctionNode.DEFAULT_PHASE_START_BUFFER))),
			"phase_duration": maxf(0.1, float(pd.get("phase_duration", JunctionNode.DEFAULT_PHASE_DURATION))),
			"conns": p_conns
		})

	var nm: String = str(meta_raw.get("name", fallback_name)).strip_edges()
	if nm.is_empty():
		nm = fallback_name

	return {
		"schema_version": int(raw.get("schema_version", SCHEMA_VERSION)),
		"meta": {
			"name": nm,
			"description": str(meta_raw.get("description", "")),
			"created_utc": str(meta_raw.get("created_utc", "")),
			"modified_utc": str(meta_raw.get("modified_utc", "")),
			"signature_text": format_signature(legs_clean)
		},
		"layout": {
			"leg_count": legs_clean.size(),
			"legs": legs_clean
		},
		"lanes": {
			"allow_u_turns": bool(lanes_raw.get("allow_u_turns", false)),
			"active_conns": active_clean
		},
		"controls": {
			"port_signs": signs_clean,
			"allow_enter_blocked": bool(controls_raw.get("allow_enter_blocked", false)),
			"lights_enabled": bool(controls_raw.get("lights_enabled", false)),
			"signal_is_smart": bool(controls_raw.get("signal_is_smart", false)),
			"signal_cycle_offset": maxf(0.0, float(controls_raw.get("signal_cycle_offset", 0.0))),
			"has_custom_signal_plan": bool(controls_raw.get("has_custom_signal_plan", false)),
			"always_green": ag_clean,
			"signal_phases": phases_clean
		}
	}


static func _to_int_quad(raw_item: Variant) -> Array[int]:
	if not (raw_item is Array):
		return []
	var a: Array = raw_item
	if a.size() != 4:
		return []
	return [int(a[0]), int(a[1]), int(a[2]), int(a[3])]


static func _rel_tag(rel: Array[int]) -> String:
	return "%d|%d|%d|%d" % [rel[0], rel[1], rel[2], rel[3]]


static func _cmp_sort_key(a: Dictionary, b: Dictionary) -> bool:
	return float(a["sort_key"]) < float(b["sort_key"])


static func _cmp_lat_key(a: Dictionary, b: Dictionary) -> bool:
	return float(a["lat_key"]) < float(b["lat_key"])


static func _cmp_preset_entry(a: Dictionary, b: Dictionary) -> bool:
	return str(a.get("name", "")).to_lower() < str(b.get("name", "")).to_lower()
