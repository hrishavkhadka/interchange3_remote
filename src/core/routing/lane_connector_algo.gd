class_name LaneConnectorAlgo
extends RefCounted

const DEFAULT_SHARP_ARM_ANGLE_DEG: float = 30.0
const RATIO_EPS: float = 0.000001
const ALIGN_EPS: float = 0.00001

static func make_connection_key(
	from_port_id: String,
	from_lane: int,
	to_port_id: String,
	to_lane: int
) -> String:
	return "%s|%d|%s|%d" % [from_port_id, from_lane, to_port_id, to_lane]

static func make_stream_key(from_port_id: String, to_port_id: String) -> String:
	return "%s|%s" % [from_port_id, to_port_id]

static func get_sorted_port_lanes(
	port: ConnectionPort,
	mouth: Dictionary,
	want_incoming: bool
) -> Array[Dictionary]:
	var out_cut: Vector2 = mouth["out_cut"]
	var c_cut: Vector2 = mouth["c_cut"]
	var travel_ref: Vector2 = -out_cut if want_incoming else out_cut
	var driver_right: Vector2 = Geom2D.right_normal(travel_ref)

	var items: Array[Dictionary] = []
	for a_item in port.lane_anchors:
		var a_dict: Dictionary = a_item
		if bool(a_dict.get("is_incoming", false)) != want_incoming:
			continue
		var pos_2d: Vector2 = a_dict.get("pos", Vector2.ZERO)
		var lat_key: float = (pos_2d - c_cut).dot(driver_right)
		items.append({
			"lane_index": int(a_dict.get("lane_index", 0)),
			"pos": pos_2d,
			"dir": a_dict.get("dir", travel_ref),
			"width": float(a_dict.get("width", 3.5)),
			"lat_key": lat_key
		})

	items.sort_custom(Callable(LaneConnectorAlgo, "_cmp_lat_key"))
	return items

static func _cmp_lat_key(a: Dictionary, b: Dictionary) -> bool:
	return float(a.get("lat_key", 0.0)) < float(b.get("lat_key", 0.0))

@warning_ignore("integer_division")
static func _step_lane_index(commit_idx: int, num_lanes: int, num_commits: int) -> int:
	# Exact integer equivalent of round_half_up(0.5 + (num_lanes / num_commits) * commit_idx) - 1
	if num_lanes <= 1 or num_commits <= 0:
		return 0
	var idx: int = (commit_idx * num_lanes) / num_commits
	return clampi(idx, 0, num_lanes - 1)

# Computes default active lane connections using the 4-stage Promise Matrix + CW/CCW Sweep algorithm.
# Expects leg_entries sorted CW around the junction perimeter and finalized mouth_data.
# Returns:
# {
#   "active_keys": Dictionary (connection_key -> true),
#   "sharp_blocked_streams": Dictionary (stream_key -> true),
#   "matrix": Array[PackedInt32Array]
# }
static func compute_default_connections(
	leg_entries: Array[Dictionary],
	mouth_data: Array[Dictionary],
	sharp_arm_angle_deg: float = DEFAULT_SHARP_ARM_ANGLE_DEG
) -> Dictionary:
	var active_keys: Dictionary = {}
	var sharp_blocked_streams: Dictionary = {}
	var n_legs: int = leg_entries.size()
	if n_legs < 2 or mouth_data.size() != n_legs:
		return {
			"active_keys": active_keys,
			"sharp_blocked_streams": sharp_blocked_streams,
			"matrix": []
		}

	# Collect Entries (E) and Exits (X) in CW leg order.
	# Entry lanes are sorted left-to-right (anticlockwise around junction = PDF lanes 1..L).
	# Exit lanes are sorted left-to-right (clockwise around junction = PDF lanes 1..L).
	var entries: Array[Dictionary] = []
	var exits: Array[Dictionary] = []
	var leg_to_e_idx: Dictionary = {}
	var leg_to_x_idx: Dictionary = {}

	for leg_i in range(n_legs):
		var port: ConnectionPort = leg_entries[leg_i]["port"]
		var mouth: Dictionary = mouth_data[leg_i]
		var out_cut: Vector2 = mouth["out_cut"]
		var out_port_raw: Vector2 = leg_entries[leg_i].get("out_dir", port.out_dir)
		var out_port: Vector2 = out_port_raw.normalized() if out_port_raw.length_squared() > 0.000001 else out_cut

		var in_lanes: Array[Dictionary] = get_sorted_port_lanes(port, mouth, true)
		if not in_lanes.is_empty():
			var e_idx: int = entries.size()
			leg_to_e_idx[leg_i] = e_idx
			entries.append({
				"e_idx": e_idx,
				"leg_idx": leg_i,
				"port_id": port.id,
				"out_cut": out_cut,
				"out_port": out_port,
				"lanes": in_lanes,
				"num_lanes": in_lanes.size(),
				"commits": 0
			})

		var out_lanes: Array[Dictionary] = get_sorted_port_lanes(port, mouth, false)
		if not out_lanes.is_empty():
			var x_idx: int = exits.size()
			leg_to_x_idx[leg_i] = x_idx
			exits.append({
				"x_idx": x_idx,
				"leg_idx": leg_i,
				"port_id": port.id,
				"out_cut": out_cut,
				"out_port": out_port,
				"lanes": out_lanes,
				"num_lanes": out_lanes.size(),
				"commits": 0
			})

	var n_e: int = entries.size()
	var n_x: int = exits.size()
	if n_e == 0 or n_x == 0:
		return {
			"active_keys": active_keys,
			"sharp_blocked_streams": sharp_blocked_streams,
			"matrix": []
		}

	# --- Stage 1: Initialize Promise Matrix (-1 same-leg U-turn, -2 sharp arm angle) ---
	var matrix: Array[PackedInt32Array] = []
	matrix.resize(n_e)
	for e_i in range(n_e):
		var row := PackedInt32Array()
		row.resize(n_x)
		row.fill(0)
		matrix[e_i] = row

	for e_i in range(n_e):
		var e_rec: Dictionary = entries[e_i]
		var e_leg: int = int(e_rec["leg_idx"])
		var out_e_cut: Vector2 = e_rec["out_cut"]
		var out_e_port: Vector2 = e_rec["out_port"]
		var e_pid: String = str(e_rec["port_id"])

		for x_i in range(n_x):
			var x_rec: Dictionary = exits[x_i]
			var x_leg: int = int(x_rec["leg_idx"])
			if e_leg == x_leg:
				matrix[e_i][x_i] = -1
				continue

			if n_legs >= 3:
				var out_x_cut: Vector2 = x_rec["out_cut"]
				var out_x_port: Vector2 = x_rec["out_port"]
				var cut_deg: float = rad_to_deg(acos(clampf(out_e_cut.dot(out_x_cut), -1.0, 1.0)))
				var port_deg: float = rad_to_deg(acos(clampf(out_e_port.dot(out_x_port), -1.0, 1.0)))
				var arm_deg: float = minf(cut_deg, port_deg)
				if arm_deg < sharp_arm_angle_deg:
					matrix[e_i][x_i] = -2
					sharp_blocked_streams[make_stream_key(e_pid, str(x_rec["port_id"]))] = true

	# Starvation guard: never allow -2 to leave an entry or exit with zero allowed partners
	for e_i in range(n_e):
		var has_allowed: bool = false
		var best_x: int = -1
		var best_dot: float = 2.0 # lower dot = wider arm angle
		var out_e_cut: Vector2 = entries[e_i]["out_cut"]
		var out_e_port: Vector2 = entries[e_i]["out_port"]
		for x_i in range(n_x):
			var cell: int = matrix[e_i][x_i]
			if cell == 0:
				has_allowed = true
				break
			elif cell == -2:
				var out_x_cut: Vector2 = exits[x_i]["out_cut"]
				var out_x_port: Vector2 = exits[x_i]["out_port"]
				var d: float = maxf(out_e_cut.dot(out_x_cut), out_e_port.dot(out_x_port))
				if d < best_dot:
					best_dot = d
					best_x = x_i
		if not has_allowed and best_x != -1:
			matrix[e_i][best_x] = 0
			var sk: String = make_stream_key(str(entries[e_i]["port_id"]), str(exits[best_x]["port_id"]))
			sharp_blocked_streams.erase(sk)

	for x_i in range(n_x):
		var has_allowed: bool = false
		var best_e: int = -1
		var best_dot: float = 2.0
		var out_x_cut: Vector2 = exits[x_i]["out_cut"]
		var out_x_port: Vector2 = exits[x_i]["out_port"]
		for e_i in range(n_e):
			var cell: int = matrix[e_i][x_i]
			if cell == 0:
				has_allowed = true
				break
			elif cell == -2:
				var out_e_cut: Vector2 = entries[e_i]["out_cut"]
				var out_e_port: Vector2 = entries[e_i]["out_port"]
				var d: float = maxf(out_e_cut.dot(out_x_cut), out_e_port.dot(out_x_port))
				if d < best_dot:
					best_dot = d
					best_e = e_i
		if not has_allowed and best_e != -1:
			matrix[best_e][x_i] = 0
			var sk: String = make_stream_key(str(entries[best_e]["port_id"]), str(exits[x_i]["port_id"]))
			sharp_blocked_streams.erase(sk)

	# Initial update: connect each entry to each allowed exit with 1 commitment
	var total_lanes: int = 0
	for e_i in range(n_e):
		total_lanes += int(entries[e_i]["num_lanes"])
	for x_i in range(n_x):
		total_lanes += int(exits[x_i]["num_lanes"])

	for e_i in range(n_e):
		for x_i in range(n_x):
			if matrix[e_i][x_i] == 0:
				matrix[e_i][x_i] = 1
				entries[e_i]["commits"] = int(entries[e_i]["commits"]) + 1
				exits[x_i]["commits"] = int(exits[x_i]["commits"]) + 1

	# --- Stage 2: Iterate and Complete the Promise Matrix ---
	var max_iters: int = total_lanes * 4 + 64
	for _iter in range(max_iters):
		# Choose First Point among all Entries and Exits with surplus > 0 and >= 1 valid partner
		var first_is_entry: bool = true
		var first_idx: int = -1
		var best_surplus: int = 0
		var best_ratio: float = -1.0
		var best_lanes: int = -1
		var best_leg: int = 999999

		for e_i in range(n_e):
			var commits: int = int(entries[e_i]["commits"])
			var lanes: int = int(entries[e_i]["num_lanes"])
			var surplus: int = lanes - commits
			if commits <= 0 or surplus <= 0:
				continue
			var ratio: float = float(lanes) / float(commits)
			var leg_i: int = int(entries[e_i]["leg_idx"])
			if _is_better_first_point(
				surplus, ratio, lanes, true, leg_i,
				best_surplus, best_ratio, best_lanes, first_is_entry, best_leg, first_idx == -1
			):
				first_is_entry = true
				first_idx = e_i
				best_surplus = surplus
				best_ratio = ratio
				best_lanes = lanes
				best_leg = leg_i

		for x_i in range(n_x):
			var commits: int = int(exits[x_i]["commits"])
			var lanes: int = int(exits[x_i]["num_lanes"])
			var surplus: int = lanes - commits
			if commits <= 0 or surplus <= 0:
				continue
			var ratio: float = float(lanes) / float(commits)
			var leg_i: int = int(exits[x_i]["leg_idx"])
			if _is_better_first_point(
				surplus, ratio, lanes, false, leg_i,
				best_surplus, best_ratio, best_lanes, first_is_entry, best_leg, first_idx == -1
			):
				first_is_entry = false
				first_idx = x_i
				best_surplus = surplus
				best_ratio = ratio
				best_lanes = lanes
				best_leg = leg_i

		if first_idx == -1:
			break

		# Choose Second Point from opposite set (excluding -1 and -2)
		var second_idx: int = -1
		var sec_surplus: int = -999999
		var sec_ratio: float = -1.0
		var sec_lanes: int = -1
		var sec_align: float = -2.0
		var sec_leg: int = 999999

		if first_is_entry:
			var out_e: Vector2 = entries[first_idx]["out_cut"]
			for x_i in range(n_x):
				if matrix[first_idx][x_i] < 0:
					continue
				var commits: int = int(exits[x_i]["commits"])
				if commits <= 0:
					continue
				var lanes: int = int(exits[x_i]["num_lanes"])
				var surplus: int = lanes - commits
				var ratio: float = float(lanes) / float(commits)
				var out_x: Vector2 = exits[x_i]["out_cut"]
				var align: float = (-out_e).dot(out_x)
				var leg_i: int = int(exits[x_i]["leg_idx"])
				if _is_better_second_point(
					surplus, ratio, lanes, align, leg_i,
					sec_surplus, sec_ratio, sec_lanes, sec_align, sec_leg, second_idx == -1
				):
					second_idx = x_i
					sec_surplus = surplus
					sec_ratio = ratio
					sec_lanes = lanes
					sec_align = align
					sec_leg = leg_i

			if second_idx == -1:
				break
			matrix[first_idx][second_idx] += 1
			entries[first_idx]["commits"] = int(entries[first_idx]["commits"]) + 1
			exits[second_idx]["commits"] = int(exits[second_idx]["commits"]) + 1
		else:
			var out_x: Vector2 = exits[first_idx]["out_cut"]
			for e_i in range(n_e):
				if matrix[e_i][first_idx] < 0:
					continue
				var commits: int = int(entries[e_i]["commits"])
				if commits <= 0:
					continue
				var lanes: int = int(entries[e_i]["num_lanes"])
				var surplus: int = lanes - commits
				var ratio: float = float(lanes) / float(commits)
				var out_e: Vector2 = entries[e_i]["out_cut"]
				var align: float = (-out_e).dot(out_x)
				var leg_i: int = int(entries[e_i]["leg_idx"])
				if _is_better_second_point(
					surplus, ratio, lanes, align, leg_i,
					sec_surplus, sec_ratio, sec_lanes, sec_align, sec_leg, second_idx == -1
				):
					second_idx = e_i
					sec_surplus = surplus
					sec_ratio = ratio
					sec_lanes = lanes
					sec_align = align
					sec_leg = leg_i

			if second_idx == -1:
				break
			matrix[second_idx][first_idx] += 1
			entries[second_idx]["commits"] = int(entries[second_idx]["commits"]) + 1
			exits[first_idx]["commits"] = int(exits[first_idx]["commits"]) + 1

	# --- Stage 3: Circular Sweep Sub-Commit Lane Tables ---
	# Entries parse exits CLOCKWISE; Exits parse entries COUNTER-CLOCKWISE.
	var entry_sub_commits: Array[Dictionary] = []
	for e_i in range(n_e):
		var e_rec: Dictionary = entries[e_i]
		var num_lanes: int = int(e_rec["num_lanes"])
		var num_commits: int = int(e_rec["commits"])
		if num_commits <= 0:
			continue
		var e_leg: int = int(e_rec["leg_idx"])
		var k: int = 0
		for step in range(1, n_legs):
			var x_leg: int = (e_leg + step) % n_legs
			if not leg_to_x_idx.has(x_leg):
				continue
			var x_i: int = int(leg_to_x_idx[x_leg])
			var cnt: int = matrix[e_i][x_i]
			if cnt <= 0:
				continue
			for sub in range(cnt):
				var src_local: int = _step_lane_index(k, num_lanes, num_commits)
				entry_sub_commits.append({
					"e_idx": e_i,
					"x_idx": x_i,
					"sub": sub,
					"src_local": src_local
				})
				k += 1

	var exit_sub_lookup: Dictionary = {} # "e_idx|x_idx|sub" -> dst_local
	for x_i in range(n_x):
		var x_rec: Dictionary = exits[x_i]
		var num_lanes: int = int(x_rec["num_lanes"])
		var num_commits: int = int(x_rec["commits"])
		if num_commits <= 0:
			continue
		var x_leg: int = int(x_rec["leg_idx"])
		var k: int = 0
		for step in range(1, n_legs):
			var e_leg: int = (x_leg - step + n_legs) % n_legs
			if not leg_to_e_idx.has(e_leg):
				continue
			var e_i: int = int(leg_to_e_idx[e_leg])
			var cnt: int = matrix[e_i][x_i]
			if cnt <= 0:
				continue
			for sub in range(cnt):
				var dst_local: int = _step_lane_index(k, num_lanes, num_commits)
				var sub_key: String = "%d|%d|%d" % [e_i, x_i, sub]
				exit_sub_lookup[sub_key] = dst_local
				k += 1

	# --- Stage 4: Match Entry & Exit Sub-Indices ---
	for item in entry_sub_commits:
		var e_i: int = int(item["e_idx"])
		var x_i: int = int(item["x_idx"])
		var sub: int = int(item["sub"])
		var sub_key: String = "%d|%d|%d" % [e_i, x_i, sub]
		if not exit_sub_lookup.has(sub_key):
			continue
		var src_local: int = int(item["src_local"])
		var dst_local: int = int(exit_sub_lookup[sub_key])

		var e_lanes: Array = entries[e_i]["lanes"]
		var x_lanes: Array = exits[x_i]["lanes"]
		var src_lane_dict: Dictionary = e_lanes[src_local]
		var dst_lane_dict: Dictionary = x_lanes[dst_local]

		var conn_key: String = make_connection_key(
			str(entries[e_i]["port_id"]),
			int(src_lane_dict["lane_index"]),
			str(exits[x_i]["port_id"]),
			int(dst_lane_dict["lane_index"])
		)
		active_keys[conn_key] = true

	return {
		"active_keys": active_keys,
		"sharp_blocked_streams": sharp_blocked_streams,
		"matrix": matrix
	}

static func _is_better_first_point(
	surplus: int,
	ratio: float,
	lanes: int,
	is_entry: bool,
	leg_idx: int,
	best_surplus: int,
	best_ratio: float,
	best_lanes: int,
	best_is_entry: bool,
	best_leg: int,
	is_first: bool
) -> bool:
	if is_first:
		return true
	if surplus != best_surplus:
		return surplus > best_surplus
	if absf(ratio - best_ratio) > RATIO_EPS:
		return ratio > best_ratio
	if lanes != best_lanes:
		return lanes > best_lanes
	if is_entry != best_is_entry:
		return is_entry
	return leg_idx < best_leg

static func _is_better_second_point(
	surplus: int,
	ratio: float,
	lanes: int,
	align: float,
	leg_idx: int,
	best_surplus: int,
	best_ratio: float,
	best_lanes: int,
	best_align: float,
	best_leg: int,
	is_first: bool
) -> bool:
	if is_first:
		return true
	if surplus != best_surplus:
		return surplus > best_surplus
	if absf(ratio - best_ratio) > RATIO_EPS:
		return ratio > best_ratio
	if lanes != best_lanes:
		return lanes > best_lanes
	if absf(align - best_align) > ALIGN_EPS:
		return align > best_align
	return leg_idx < best_leg

# Standalone, manual-only gap filler for orphaned Entry/Exit lanes.
# Never alters compute_default_connections; returns connection keys to activate.
static func compute_auto_fill_gap_keys(node: JunctionNode, graph: RoadGraph) -> Array[String]:
	var added_keys: Array[String] = []
	if node == null or graph == null or node.all_lane_connections.is_empty():
		return added_keys

	var entry_lanes: Array[Dictionary] = []
	var exit_lanes: Array[Dictionary] = []
	var entry_counts: Dictionary = {} # "pid|lane" -> int
	var exit_counts: Dictionary = {}  # "pid|lane" -> int
	var port_in_counts: Dictionary = {}
	var port_out_counts: Dictionary = {}
	var anchor_dirs: Dictionary = {}  # "pid|lane" -> Vector2

	for pid in node.get_effective_port_ids():
		var port: ConnectionPort = graph.ports.get(pid)
		if port == null:
			continue
		var in_cnt: int = 0
		var out_cnt: int = 0
		for a_item in port.lane_anchors:
			var a_dict: Dictionary = a_item
			var lidx: int = int(a_dict.get("lane_index", 0))
			var lkey: String = "%s|%d" % [port.id, lidx]
			anchor_dirs[lkey] = a_dict.get("dir", Vector2.RIGHT)
			if bool(a_dict.get("is_incoming", false)):
				in_cnt += 1
				entry_counts[lkey] = 0
				entry_lanes.append({"port_id": port.id, "lane_index": lidx, "lkey": lkey})
			else:
				out_cnt += 1
				exit_counts[lkey] = 0
				exit_lanes.append({"port_id": port.id, "lane_index": lidx, "lkey": lkey})
		port_in_counts[port.id] = in_cnt
		port_out_counts[port.id] = out_cnt

	var active_keys: Dictionary = {}
	var stream_active_pairs: Dictionary = {} # "from_pid|to_pid" -> Array[Vector2i]
	for conn in node.active_lane_connections:
		var f_pid: String = str(conn["from_port_id"])
		var f_lane: int = int(conn["from_lane"])
		var t_pid: String = str(conn["to_port_id"])
		var t_lane: int = int(conn["to_lane"])
		var ckey: String = make_connection_key(f_pid, f_lane, t_pid, t_lane)
		active_keys[ckey] = true
		var ekey: String = "%s|%d" % [f_pid, f_lane]
		var xkey: String = "%s|%d" % [t_pid, t_lane]
		entry_counts[ekey] = int(entry_counts.get(ekey, 0)) + 1
		exit_counts[xkey] = int(exit_counts.get(xkey, 0)) + 1
		var skey: String = make_stream_key(f_pid, t_pid)
		if not stream_active_pairs.has(skey):
			stream_active_pairs[skey] = []
		var sp_arr: Array = stream_active_pairs[skey]
		sp_arr.append(Vector2i(int(conn.get("src_idx", 0)), int(conn.get("dst_idx", 0))))

	# Pass 1: Fill every orphaned Entry lane
	for e_rec in entry_lanes:
		var ekey: String = str(e_rec["lkey"])
		if int(entry_counts.get(ekey, 0)) > 0:
			continue
		var picked: Dictionary = _pick_best_gap_candidate(
			node, true, str(e_rec["port_id"]), int(e_rec["lane_index"]),
			active_keys, entry_counts, exit_counts, stream_active_pairs,
			port_in_counts, port_out_counts, anchor_dirs
		)
		if not picked.is_empty():
			var ckey: String = str(picked["ckey"])
			var conn: Dictionary = picked["conn"]
			added_keys.append(ckey)
			active_keys[ckey] = true
			entry_counts[ekey] = int(entry_counts.get(ekey, 0)) + 1
			var xkey: String = "%s|%d" % [str(conn["to_port_id"]), int(conn["to_lane"])]
			exit_counts[xkey] = int(exit_counts.get(xkey, 0)) + 1
			var skey: String = make_stream_key(str(conn["from_port_id"]), str(conn["to_port_id"]))
			if not stream_active_pairs.has(skey):
				stream_active_pairs[skey] = []
			var sp_arr: Array = stream_active_pairs[skey]
			sp_arr.append(Vector2i(int(conn.get("src_idx", 0)), int(conn.get("dst_idx", 0))))

	# Pass 2: Fill any remaining orphaned Exit lane
	for x_rec in exit_lanes:
		var xkey: String = str(x_rec["lkey"])
		if int(exit_counts.get(xkey, 0)) > 0:
			continue
		var picked: Dictionary = _pick_best_gap_candidate(
			node, false, str(x_rec["port_id"]), int(x_rec["lane_index"]),
			active_keys, entry_counts, exit_counts, stream_active_pairs,
			port_in_counts, port_out_counts, anchor_dirs
		)
		if not picked.is_empty():
			var ckey: String = str(picked["ckey"])
			var conn: Dictionary = picked["conn"]
			added_keys.append(ckey)
			active_keys[ckey] = true
			exit_counts[xkey] = int(exit_counts.get(xkey, 0)) + 1
			var ekey: String = "%s|%d" % [str(conn["from_port_id"]), int(conn["from_lane"])]
			entry_counts[ekey] = int(entry_counts.get(ekey, 0)) + 1
			var skey: String = make_stream_key(str(conn["from_port_id"]), str(conn["to_port_id"]))
			if not stream_active_pairs.has(skey):
				stream_active_pairs[skey] = []
			var sp_arr: Array = stream_active_pairs[skey]
			sp_arr.append(Vector2i(int(conn.get("src_idx", 0)), int(conn.get("dst_idx", 0))))

	return added_keys

static func _pick_best_gap_candidate(
	node: JunctionNode,
	for_entry: bool,
	port_id: String,
	lane_index: int,
	active_keys: Dictionary,
	entry_counts: Dictionary,
	exit_counts: Dictionary,
	stream_active_pairs: Dictionary,
	port_in_counts: Dictionary,
	port_out_counts: Dictionary,
	anchor_dirs: Dictionary
) -> Dictionary:
	var tier1: Array[Dictionary] = [] # Cross-port, not sharp, not explicitly disabled
	var tier2: Array[Dictionary] = [] # Cross-port, not sharp (explicitly disabled fallback)
	var tier3: Array[Dictionary] = [] # Cross-port, sharp-blocked fallback
	var tier4: Array[Dictionary] = [] # Same-port U-turn fallback (only if no cross-port exists)

	for conn in node.all_lane_connections:
		var f_pid: String = str(conn["from_port_id"])
		var f_lane: int = int(conn["from_lane"])
		var t_pid: String = str(conn["to_port_id"])
		var t_lane: int = int(conn["to_lane"])
		if for_entry:
			if f_pid != port_id or f_lane != lane_index:
				continue
		else:
			if t_pid != port_id or t_lane != lane_index:
				continue

		var ckey: String = make_connection_key(f_pid, f_lane, t_pid, t_lane)
		if active_keys.has(ckey):
			continue

		var is_u_turn: bool = bool(conn.get("is_u_turn", false))
		var is_sharp: bool = bool(conn.get("is_sharp_blocked", false))
		var explicitly_off: bool = node.manual_overrides.has(ckey) and (not bool(node.manual_overrides[ckey]))
		var rec: Dictionary = {"ckey": ckey, "conn": conn}
		if is_u_turn:
			tier4.append(rec)
		elif not is_sharp and not explicitly_off:
			tier1.append(rec)
		elif not is_sharp:
			tier2.append(rec)
		else:
			tier3.append(rec)

	var pool: Array[Dictionary] = tier1
	if pool.is_empty():
		pool = tier2
	if pool.is_empty():
		pool = tier3
	if pool.is_empty():
		pool = tier4
	if pool.is_empty():
		return {}

	var best_rec: Dictionary = {}
	var best_score: float = -INF
	for rec in pool:
		var conn: Dictionary = rec["conn"]
		var f_pid: String = str(conn["from_port_id"])
		var f_lane: int = int(conn["from_lane"])
		var t_pid: String = str(conn["to_port_id"])
		var t_lane: int = int(conn["to_lane"])
		var s_idx: int = int(conn.get("src_idx", 0))
		var d_idx: int = int(conn.get("dst_idx", 0))

		var partner_key: String = ("%s|%d" % [t_pid, t_lane]) if for_entry else ("%s|%d" % [f_pid, f_lane])
		var partner_load: int = int(exit_counts.get(partner_key, 0)) if for_entry else int(entry_counts.get(partner_key, 0))
		var partner_is_orphan: bool = (partner_load == 0)

		var crosses: bool = false
		var skey: String = make_stream_key(f_pid, t_pid)
		if stream_active_pairs.has(skey):
			var sp_arr: Array = stream_active_pairs[skey]
			for pr_item in sp_arr:
				var pr: Vector2i = pr_item
				if (s_idx - pr.x) * (d_idx - pr.y) < 0:
					crosses = true
					break

		var e_dir: Vector2 = anchor_dirs.get("%s|%d" % [f_pid, f_lane], Vector2.RIGHT)
		var x_dir: Vector2 = anchor_dirs.get("%s|%d" % [t_pid, t_lane], Vector2.RIGHT)
		var align: float = clampf(e_dir.dot(x_dir), -1.0, 1.0)

		var src_norm: float = (float(s_idx) + 0.5) / float(maxi(1, int(port_in_counts.get(f_pid, 1))))
		var dst_norm: float = (float(d_idx) + 0.5) / float(maxi(1, int(port_out_counts.get(t_pid, 1))))

		var score: float = 0.0
		if partner_is_orphan:
			score += 100.0
		if crosses:
			score -= 40.0
		score += 12.0 * align
		score -= 8.0 * absf(src_norm - dst_norm)
		score -= 2.5 * float(partner_load)
		if bool(conn.get("is_default_active", false)):
			score += 3.0

		if score > best_score:
			best_score = score
			best_rec = rec

	return best_rec
