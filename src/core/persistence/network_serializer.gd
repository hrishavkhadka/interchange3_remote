class_name NetworkSerializer
extends RefCounted

const SCHEMA_VERSION: int = 1
const DEFAULT_SAVES_DIR: String = "user://saves"


static func ensure_dir(dir_path: String = DEFAULT_SAVES_DIR) -> bool:
	var err: Error = DirAccess.make_dir_recursive_absolute(dir_path)
	return err == OK or DirAccess.dir_exists_absolute(dir_path)


static func sanitize_name(raw_name: String) -> String:
	var trimmed: String = raw_name.strip_edges()
	if trimmed.is_empty():
		return ""
	var out: String = ""
	for i in range(trimmed.length()):
		var ch: String = trimmed.substr(i, 1)
		var code: int = ch.unicode_at(0)
		var is_alpha: bool = (code >= 65 and code <= 90) or (code >= 97 and code <= 122)
		var is_digit: bool = (code >= 48 and code <= 57)
		if is_alpha or is_digit or ch == "_" or ch == "-":
			out += ch
		elif ch == " ":
			out += "_"
	while out.contains("__"):
		out = out.replace("__", "_")
	out = out.strip_edges()
	while out.begins_with("_"):
		out = out.substr(1)
	while out.ends_with("_"):
		out = out.substr(0, out.length() - 1)
	return out


static func build_save_path(raw_name: String, dir_path: String = DEFAULT_SAVES_DIR) -> String:
	var safe: String = sanitize_name(raw_name)
	if safe.is_empty():
		return ""
	return "%s/%s.json" % [dir_path, safe]


static func build_payload(
	graph: RoadGraph,
	save_name: String,
	sim_settings: Dictionary = {},
	camera_state: Dictionary = {},
	description: String = ""
) -> Dictionary:
	var now_utc: String = Time.get_datetime_string_from_system(true)
	var snap: Dictionary = graph.to_snapshot() if graph != null else {}
	return {
		"schema_version": SCHEMA_VERSION,
		"meta": {
			"name": save_name.strip_edges(),
			"description": description,
			"created_utc": now_utc,
			"modified_utc": now_utc
		},
		"graph": encode_graph_snapshot(snap),
		"sim": _encode_sim_settings(sim_settings),
		"camera": _encode_camera_state(camera_state)
	}


static func save_to_file(
	graph: RoadGraph,
	save_name: String,
	sim_settings: Dictionary = {},
	camera_state: Dictionary = {},
	description: String = "",
	dir_path: String = DEFAULT_SAVES_DIR
) -> Dictionary:
	if graph == null:
		return {"ok": false, "error": "RoadGraph is null", "path": "", "payload": {}}
	var safe: String = sanitize_name(save_name)
	if safe.is_empty():
		return {"ok": false, "error": "Save name is empty or invalid", "path": "", "payload": {}}
	if not ensure_dir(dir_path):
		return {"ok": false, "error": "Could not create saves directory: %s" % dir_path, "path": "", "payload": {}}

	var path: String = "%s/%s.json" % [dir_path, safe]
	var payload: Dictionary = build_payload(graph, save_name.strip_edges(), sim_settings, camera_state, description)

	# Preserve original created_utc if overwriting an existing save
	if FileAccess.file_exists(path):
		var existing: Dictionary = load_from_path(path)
		if bool(existing.get("ok", false)):
			var old_payload: Dictionary = existing.get("payload", {})
			var old_meta: Dictionary = old_payload.get("meta", {})
			var old_created: String = str(old_meta.get("created_utc", ""))
			if not old_created.is_empty():
				var new_meta: Dictionary = payload.get("meta", {})
				new_meta["created_utc"] = old_created

	var json_text: String = JSON.stringify(payload, "\t")
	var f: FileAccess = FileAccess.open(path, FileAccess.WRITE)
	if f == null:
		return {"ok": false, "error": "Failed to open file for writing: %s" % path, "path": path, "payload": {}}
	f.store_string(json_text)
	f.close()

	print("[SAVE] Saved network '", safe, "' -> ", path)
	return {"ok": true, "error": "", "path": path, "name": safe, "payload": payload}


static func load_from_file(save_name: String, dir_path: String = DEFAULT_SAVES_DIR) -> Dictionary:
	var path: String = build_save_path(save_name, dir_path)
	if path.is_empty():
		return {"ok": false, "error": "Save name is empty or invalid", "path": "", "payload": {}}
	return load_from_path(path)


static func load_from_path(path: String) -> Dictionary:
	if not FileAccess.file_exists(path):
		return {"ok": false, "error": "Save file not found: %s" % path, "path": path, "payload": {}}
	var f: FileAccess = FileAccess.open(path, FileAccess.READ)
	if f == null:
		return {"ok": false, "error": "Failed to open save file: %s" % path, "path": path, "payload": {}}
	var raw_text: String = f.get_as_text()
	f.close()

	var parsed: Variant = JSON.parse_string(raw_text)
	if typeof(parsed) != TYPE_DICTIONARY:
		return {"ok": false, "error": "Invalid JSON format in: %s" % path, "path": path, "payload": {}}

	var data: Dictionary = parsed
	var version: int = int(data.get("schema_version", 1))
	if version > SCHEMA_VERSION:
		print("[LOAD] Warning: save file uses newer schema_version=", version, " (current=", SCHEMA_VERSION, "); loading best-effort")

	var raw_graph: Dictionary = {}
	if data.has("graph") and typeof(data["graph"]) == TYPE_DICTIONARY:
		raw_graph = data["graph"]
	elif data.has("nodes") and data.has("segments"):
		# Allow loading a bare graph snapshot if needed
		raw_graph = data

	var decoded_graph: Dictionary = decode_graph_snapshot(raw_graph)
	var meta: Dictionary = data.get("meta", {}) if typeof(data.get("meta", {})) == TYPE_DICTIONARY else {}
	var sim_raw: Dictionary = data.get("sim", {}) if typeof(data.get("sim", {})) == TYPE_DICTIONARY else {}
	var cam_raw: Dictionary = data.get("camera", {}) if typeof(data.get("camera", {})) == TYPE_DICTIONARY else {}

	var payload: Dictionary = {
		"schema_version": version,
		"meta": {
			"name": str(meta.get("name", path.get_file().get_basename())),
			"description": str(meta.get("description", "")),
			"created_utc": str(meta.get("created_utc", "")),
			"modified_utc": str(meta.get("modified_utc", ""))
		},
		"graph": decoded_graph,
		"sim": _decode_sim_settings(sim_raw),
		"camera": _decode_camera_state(cam_raw)
	}
	return {"ok": true, "error": "", "path": path, "payload": payload}


static func apply_payload_to_graph(graph: RoadGraph, payload: Dictionary) -> bool:
	if graph == null:
		return false
	var graph_snap: Dictionary = payload.get("graph", {}) if typeof(payload.get("graph", {})) == TYPE_DICTIONARY else {}
	if graph_snap.is_empty():
		return false
	graph.clear_history()
	graph.from_snapshot(graph_snap, false)
	return true


static func list_saves(dir_path: String = DEFAULT_SAVES_DIR) -> Array[Dictionary]:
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
			var base_name: String = fname.get_basename()
			var display_name: String = base_name
			var modified_utc: String = ""
			var f: FileAccess = FileAccess.open(full_path, FileAccess.READ)
			if f != null:
				var parsed: Variant = JSON.parse_string(f.get_as_text())
				f.close()
				if typeof(parsed) == TYPE_DICTIONARY:
					var d: Dictionary = parsed
					var meta: Dictionary = d.get("meta", {}) if typeof(d.get("meta", {})) == TYPE_DICTIONARY else {}
					var nm: String = str(meta.get("name", "")).strip_edges()
					if not nm.is_empty():
						display_name = nm
					modified_utc = str(meta.get("modified_utc", ""))
			out.append({
				"file_id": base_name,
				"name": display_name,
				"path": full_path,
				"modified_utc": modified_utc
			})
		fname = dir.get_next()
	dir.list_dir_end()

	out.sort_custom(Callable(NetworkSerializer, "_cmp_save_entry"))
	return out


static func delete_save(save_name: String, dir_path: String = DEFAULT_SAVES_DIR) -> Dictionary:
	var path: String = build_save_path(save_name, dir_path)
	if path.is_empty() or not FileAccess.file_exists(path):
		return {"ok": false, "error": "Save file not found", "path": path}
	var err: Error = DirAccess.remove_absolute(path)
	if err != OK:
		return {"ok": false, "error": "Failed to delete file: %s" % path, "path": path}
	print("[SAVE] Deleted save: ", path)
	return {"ok": true, "error": "", "path": path}


static func encode_graph_snapshot(snap: Dictionary) -> Dictionary:
	var enc_nodes: Array[Dictionary] = []
	var raw_nodes: Array = snap.get("nodes", [])
	for n_item in raw_nodes:
		var nd: Dictionary = (n_item as Dictionary).duplicate(true)
		nd["anchor_pos"] = _v3_to_arr(nd.get("anchor_pos", Vector3.ZERO))
		enc_nodes.append(nd)

	var enc_ports: Array[Dictionary] = []
	var raw_ports: Array = snap.get("ports", [])
	for p_item in raw_ports:
		var pd: Dictionary = (p_item as Dictionary).duplicate(true)
		pd["local_offset_xz"] = _v2_to_arr(pd.get("local_offset_xz", Vector2.ZERO))
		pd["world_pos"] = _v3_to_arr(pd.get("world_pos", Vector3.ZERO))
		enc_ports.append(pd)

	var enc_segs: Array[Dictionary] = []
	var raw_segs: Array = snap.get("segments", [])
	for s_item in raw_segs:
		var sd: Dictionary = (s_item as Dictionary).duplicate(true)
		sd["p0"] = _v3_to_arr(sd.get("p0", Vector3.ZERO))
		sd["p1"] = _v3_to_arr(sd.get("p1", Vector3.ZERO))
		sd["p2"] = _v3_to_arr(sd.get("p2", Vector3.ZERO))
		sd["p3"] = _v3_to_arr(sd.get("p3", Vector3.ZERO))
		enc_segs.append(sd)

	return {
		"nodes": enc_nodes,
		"ports": enc_ports,
		"segments": enc_segs,
		"next_node_num": int(snap.get("next_node_num", enc_nodes.size() + 1)),
		"next_port_num": int(snap.get("next_port_num", enc_ports.size() + 1)),
		"next_seg_num": int(snap.get("next_seg_num", enc_segs.size() + 1))
	}


static func decode_graph_snapshot(raw_snap: Dictionary) -> Dictionary:
	var max_node_num: int = 0
	var dec_nodes: Array[Dictionary] = []
	var raw_nodes: Array = raw_snap.get("nodes", [])
	for n_item in raw_nodes:
		if typeof(n_item) != TYPE_DICTIONARY:
			continue
		var nd: Dictionary = (n_item as Dictionary).duplicate(true)
		nd["anchor_pos"] = _arr_to_v3(nd.get("anchor_pos", Vector3.ZERO))
		var nid: String = str(nd.get("id", ""))
		max_node_num = maxi(max_node_num, _extract_trailing_int(nid))
		dec_nodes.append(nd)

	var max_port_num: int = 0
	var dec_ports: Array[Dictionary] = []
	var raw_ports: Array = raw_snap.get("ports", [])
	for p_item in raw_ports:
		if typeof(p_item) != TYPE_DICTIONARY:
			continue
		var pd: Dictionary = (p_item as Dictionary).duplicate(true)
		pd["local_offset_xz"] = _arr_to_v2(pd.get("local_offset_xz", Vector2.ZERO))
		pd["world_pos"] = _arr_to_v3(pd.get("world_pos", Vector3.ZERO))
		var pid: String = str(pd.get("id", ""))
		max_port_num = maxi(max_port_num, _extract_trailing_int(pid))
		dec_ports.append(pd)

	var max_seg_num: int = 0
	var dec_segs: Array[Dictionary] = []
	var raw_segs: Array = raw_snap.get("segments", [])
	for s_item in raw_segs:
		if typeof(s_item) != TYPE_DICTIONARY:
			continue
		var sd: Dictionary = (s_item as Dictionary).duplicate(true)
		sd["p0"] = _arr_to_v3(sd.get("p0", Vector3.ZERO))
		sd["p1"] = _arr_to_v3(sd.get("p1", Vector3.ZERO))
		sd["p2"] = _arr_to_v3(sd.get("p2", Vector3.ZERO))
		sd["p3"] = _arr_to_v3(sd.get("p3", Vector3.ZERO))
		var sid: String = str(sd.get("id", ""))
		max_seg_num = maxi(max_seg_num, _extract_trailing_int(sid))
		dec_segs.append(sd)

	var stored_n: int = int(raw_snap.get("next_node_num", dec_nodes.size() + 1))
	var stored_p: int = int(raw_snap.get("next_port_num", dec_ports.size() + 1))
	var stored_s: int = int(raw_snap.get("next_seg_num", dec_segs.size() + 1))

	return {
		"nodes": dec_nodes,
		"ports": dec_ports,
		"segments": dec_segs,
		"next_node_num": maxi(stored_n, maxi(max_node_num + 1, dec_nodes.size() + 1)),
		"next_port_num": maxi(stored_p, maxi(max_port_num + 1, dec_ports.size() + 1)),
		"next_seg_num": maxi(stored_s, maxi(max_seg_num + 1, dec_segs.size() + 1))
	}


static func _encode_sim_settings(sim: Dictionary) -> Dictionary:
	if sim.is_empty():
		return {}
	return {
		"spawn_rate_per_sec": float(sim.get("spawn_rate_per_sec", 2.0)),
		"max_total_spawns": int(sim.get("max_total_spawns", 0)),
		"speed_multiplier": float(sim.get("speed_multiplier", 1.0))
	}


static func _decode_sim_settings(raw: Dictionary) -> Dictionary:
	if raw.is_empty():
		return {}
	return {
		"spawn_rate_per_sec": maxf(0.0, float(raw.get("spawn_rate_per_sec", 2.0))),
		"max_total_spawns": maxi(0, int(raw.get("max_total_spawns", 0))),
		"speed_multiplier": clampf(float(raw.get("speed_multiplier", 1.0)), 0.1, 20.0)
	}


static func _encode_camera_state(cam: Dictionary) -> Dictionary:
	if cam.is_empty():
		return {}
	return {
		"pivot": _v3_to_arr(cam.get("pivot", Vector3.ZERO)),
		"yaw": float(cam.get("yaw", 0.6)),
		"pitch": float(cam.get("pitch", -0.9)),
		"distance": float(cam.get("distance", 120.0))
	}


static func _decode_camera_state(raw: Dictionary) -> Dictionary:
	if raw.is_empty():
		return {}
	return {
		"pivot": _arr_to_v3(raw.get("pivot", Vector3.ZERO)),
		"yaw": float(raw.get("yaw", 0.6)),
		"pitch": float(raw.get("pitch", -0.9)),
		"distance": maxf(1.0, float(raw.get("distance", 120.0)))
	}


static func _v3_to_arr(v: Variant) -> Array[float]:
	if v is Vector3:
		var v3: Vector3 = v
		return [v3.x, v3.y, v3.z]
	if v is Array:
		var a: Array = v
		if a.size() >= 3:
			return [float(a[0]), float(a[1]), float(a[2])]
	return [0.0, 0.0, 0.0]


static func _arr_to_v3(v: Variant) -> Vector3:
	if v is Vector3:
		return v
	if v is Array:
		var a: Array = v
		if a.size() >= 3:
			return Vector3(float(a[0]), float(a[1]), float(a[2]))
	return Vector3.ZERO


static func _v2_to_arr(v: Variant) -> Array[float]:
	if v is Vector2:
		var v2: Vector2 = v
		return [v2.x, v2.y]
	if v is Array:
		var a: Array = v
		if a.size() >= 2:
			return [float(a[0]), float(a[1])]
	return [0.0, 0.0]


static func _arr_to_v2(v: Variant) -> Vector2:
	if v is Vector2:
		return v
	if v is Array:
		var a: Array = v
		if a.size() >= 2:
			return Vector2(float(a[0]), float(a[1]))
	return Vector2.ZERO


static func _extract_trailing_int(id_str: String) -> int:
	if id_str.is_empty():
		return 0
	var digits: String = ""
	var i: int = id_str.length() - 1
	while i >= 0:
		var ch: String = id_str.substr(i, 1)
		var code: int = ch.unicode_at(0)
		if code >= 48 and code <= 57:
			digits = ch + digits
			i -= 1
		else:
			break
	return int(digits) if not digits.is_empty() else 0


static func _cmp_save_entry(a: Dictionary, b: Dictionary) -> bool:
	return str(a.get("name", "")).to_lower() < str(b.get("name", "")).to_lower()
