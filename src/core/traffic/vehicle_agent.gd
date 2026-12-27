class_name VehicleAgent
extends RefCounted

enum DriveState {
	CRUISING,
	FOLLOWING,
	LANE_CHANGING,
	APPROACHING_JUNCTION,
	YIELDING,
	IN_JUNCTION,
	STUCK
}

# Identity & Dimensions
var id: int = -1
var color_seed: int = 0
var length: float = 4.2
var width: float = 1.8

# Route & 1D Position
var target_node_id: String = ""
var route_track_ids: Array[int] = []
var step_idx: int = 0
var s: float = 0.0
var speed: float = 0.0
var accel: float = 0.0
var state: DriveState = DriveState.CRUISING

# Cached World Pose (updated every step for fast MultiMesh rendering)
var world_pos: Vector3 = Vector3.ZERO
var world_dir: Vector3 = Vector3.FORWARD

# Smooth Lane-Change Curve State (pure data polyline, no Node3D/Curve3D overhead)
var is_changing_lanes: bool = false
var lc_is_mandatory: bool = false
var lc_force_crawl: bool = false
var lc_from_track_id: int = -1
var lc_from_start_s: float = 0.0
var lc_target_track_id: int = -1
var lc_target_start_s: float = 0.0
var lc_target_end_s: float = 0.0
var lc_points: PackedVector3Array = PackedVector3Array()
var lc_cum_dists: PackedFloat32Array = PackedFloat32Array()
var lc_length: float = 0.0
var lc_dist: float = 0.0

# Timers & Anti-Ping-Pong / Deadlock Guards
var lc_cooldown: float = 0.0
var avoid_track_id: int = -1
var avoid_timer: float = 0.0
var stuck_timer: float = 0.0
var deadlock_recoveries: int = 0

# Milestone 5C Junction Reservation State
var reserved_node_id: String = ""
var reserved_conn_key: String = ""
var is_committed_to_junction: bool = false
var held_conflict_ids: Array[int] = []
var arrival_ticket: int = 0
var junction_wait_time: float = 0.0

# Phase 6 Traffic Signal & Stop/Yield Sign State
var is_signal_held: bool = false
var is_stop_dwelling: bool = false
var stop_dwell_timer: float = 0.0
var stopped_at_node_id: String = ""

func current_track_id() -> int:
	if step_idx < 0 or step_idx >= route_track_ids.size():
		return -1
	return route_track_ids[step_idx]

func next_track_id() -> int:
	if step_idx + 1 < 0 or step_idx + 1 >= route_track_ids.size():
		return -1
	return route_track_ids[step_idx + 1]

func is_next_step_same_segment(rgraph: RouteGraph) -> bool:
	var cur_tr: LaneTrack = rgraph.get_track(current_track_id())
	var nxt_tr: LaneTrack = rgraph.get_track(next_track_id())
	if cur_tr == null or nxt_tr == null:
		return false
	return cur_tr.kind == LaneTrack.TrackKind.SEGMENT_LANE \
		and nxt_tr.kind == LaneTrack.TrackKind.SEGMENT_LANE \
		and cur_tr.segment_id == nxt_tr.segment_id

# Starts a smooth cubic-Bezier merge from the car's current pose onto `target_tr` at `target_end_s`.
func begin_smooth_lane_change(
	from_tid: int,
	target_tr: LaneTrack,
	target_start_s: float,
	target_end_s: float,
	mandatory: bool,
	config: TrafficConfig
) -> void:
	is_changing_lanes = true
	lc_is_mandatory = mandatory
	lc_force_crawl = false
	lc_from_track_id = from_tid
	lc_from_start_s = s
	lc_target_track_id = target_tr.id
	var max_start_s: float = maxf(0.0, target_tr.length - 0.5)
	lc_target_start_s = clampf(target_start_s, 0.0, max_start_s)
	lc_target_end_s = clampf(target_end_s, minf(lc_target_start_s + 0.4, target_tr.length), target_tr.length)
	lc_dist = 0.0

	var p0: Vector3 = Vector3(world_pos.x, 0.0, world_pos.z)
	var d0: Vector3 = Vector3(world_dir.x, 0.0, world_dir.z)
	if d0.length_squared() < 0.0001:
		d0 = Vector3.FORWARD
	else:
		d0 = d0.normalized()

	var p3: Vector3 = target_tr.sample_pos(lc_target_end_s)
	var d3: Vector3 = target_tr.sample_dir(lc_target_end_s)
	var delta: Vector3 = p3 - p0
	delta.y = 0.0
	var chord: float = delta.length()
	var long_dist: float = maxf(delta.dot(d0), 0.5)
	var max_h: float = maxf(chord * 0.28, 0.5)
	var handle: float = clampf(minf(chord * 0.25, long_dist * 0.25), 0.5, max_h)
	var p1: Vector3 = p0 + d0 * handle
	var p2: Vector3 = p3 - d3 * handle

	var samples: int = 12
	lc_points.resize(samples + 1)
	lc_cum_dists.resize(samples + 1)
	lc_points[0] = p0
	lc_cum_dists[0] = 0.0
	var accum: float = 0.0
	for i in range(1, samples + 1):
		var t: float = float(i) / float(samples)
		var pt: Vector3 = Bezier4.eval_point(p0, p1, p2, p3, t)
		pt.y = 0.0
		lc_points[i] = pt
		accum += lc_points[i - 1].distance_to(pt)
		lc_cum_dists[i] = accum
	lc_length = maxf(accum, 0.1)

	# Asymmetric cooldown: short onward cooldown for chaining across lanes,
	# high return block (`avoid_track_id` + `avoid_timer`) to prevent ping-ponging back.
	lc_cooldown = 0.25
	avoid_track_id = from_tid
	avoid_timer = config.lc_avoid_return_time
	stuck_timer = 0.0

func lc_progress() -> float:
	if not is_changing_lanes or lc_length <= 0.001:
		return 0.0
	return clampf(lc_dist / lc_length, 0.0, 1.0)

func lc_projected_target_s() -> float:
	return lerpf(lc_target_start_s, lc_target_end_s, lc_progress())

func finish_lane_change() -> void:
	is_changing_lanes = false
	lc_is_mandatory = false
	lc_force_crawl = false
	lc_from_track_id = -1
	lc_target_track_id = -1
	lc_points = PackedVector3Array()
	lc_cum_dists = PackedFloat32Array()
	lc_length = 0.0
	lc_dist = 0.0
	stuck_timer = 0.0

# Updates cached `world_pos` and `world_dir` from either the active merge curve or current LaneTrack.
func sync_world_pose(rgraph: RouteGraph) -> void:
	if is_changing_lanes and lc_points.size() >= 2:
		var cs: float = clampf(lc_dist, 0.0, lc_length)
		var n: int = lc_points.size()
		var lo: int = 0
		var hi: int = n - 1
		while lo + 1 < hi:
			var mid: int = (lo + hi) >> 1
			if lc_cum_dists[mid] <= cs:
				lo = mid
			else:
				hi = mid
		var seg_l: float = lc_cum_dists[hi] - lc_cum_dists[lo]
		var frac: float = 0.0 if seg_l <= 0.0001 else (cs - lc_cum_dists[lo]) / seg_l
		world_pos = lc_points[lo].lerp(lc_points[hi], frac)
		var d: Vector3 = lc_points[hi] - lc_points[lo]
		d.y = 0.0
		if d.length_squared() > 0.0001:
			world_dir = d.normalized()
		return

	var tr: LaneTrack = rgraph.get_track(current_track_id())
	if tr == null:
		return
	world_pos = tr.sample_pos(s)
	world_dir = tr.sample_dir(s)
