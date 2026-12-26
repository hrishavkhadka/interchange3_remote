class_name VehicleDriver
extends RefCounted

# =============================================================================
# Independent Per-Vehicle Driving Brain (Easily Tunable & Swappable Hook).
#
# Each vehicle calls `compute_drive_command()` using ONLY its own local sensors:
#   - track_speed_limit: road speed limit already lowered smoothly before sharp bends
#   - has_leader / leader_gap / leader_speed: nearest car directly ahead
#   - stop_distance: distance to an upcoming stop line (INF if none)
#   - junction_speed_cap: optional caution cap when approaching a yielding junction (INF if none)
#
# To plug in your own custom driving logic later, subclass VehicleDriver, override
# `compute_drive_command()` (and optionally `should_attempt_overtake()`), and assign:
#     traffic_sim.driver = MyCustomDriver.new()
# =============================================================================

func compute_drive_command(
	v: VehicleAgent,
	track_speed_limit: float,
	has_leader: bool,
	leader_gap: float,
	leader_speed: float,
	stop_distance: float,
	junction_speed_cap: float,
	config: TrafficConfig
) -> Dictionary:
	var v_des: float = minf(track_speed_limit, config.max_speed)
	if junction_speed_cap < v_des:
		v_des = maxf(junction_speed_cap, 0.0)
	var cur_v: float = maxf(v.speed, 0.0)

	# 1. Free-road acceleration toward desired speed (or smooth slowdown for tight bends)
	var a_free: float = 0.0
	if cur_v <= v_des:
		var ratio: float = cur_v / maxf(v_des, 0.5)
		var r4: float = ratio * ratio * ratio * ratio
		a_free = config.max_accel * (1.0 - minf(r4, 1.0))
	else:
		# Smoothly shed excess speed for curves or speed-limit drops
		var excess: float = cur_v - v_des
		a_free = -minf(config.comfort_decel, excess * 3.0 + 0.5)

	var best_accel: float = a_free
	var state: VehicleAgent.DriveState = VehicleAgent.DriveState.CRUISING

	# 2. Smooth IDM-style car following when a leader is detected ahead
	if has_leader:
		var eff_gap: float = maxf(leader_gap, 0.05)
		var dv: float = cur_v - leader_speed
		var brake_denom: float = 2.0 * sqrt(maxf(config.max_accel * config.comfort_decel, 0.1))
		var dyn_gap: float = cur_v * config.time_headway + (cur_v * dv) / brake_denom
		var desired_gap: float = config.min_bumper_gap + maxf(0.0, dyn_gap)

		var gap_ratio: float = desired_gap / eff_gap
		var a_follow: float = a_free - config.max_accel * (gap_ratio * gap_ratio)

		# Hard safety clamp if bumpers get very close (prevents any clipping on sudden stops)
		if leader_gap < config.min_bumper_gap * 0.65 and cur_v > leader_speed:
			a_follow = minf(a_follow, -config.max_decel)
		elif leader_gap < 0.35:
			a_follow = -config.max_decel

		if a_follow < best_accel - 0.15:
			best_accel = a_follow
			state = VehicleAgent.DriveState.FOLLOWING

	# 3. Stop-line braking (for mandatory lane-change deadlines or Milestone 5C blocked junctions)
	if stop_distance < 9000.0:
		var eff_stop: float = maxf(stop_distance - 0.5, 0.0)
		if eff_stop <= 0.25:
			best_accel = minf(best_accel, -config.max_decel)
			state = VehicleAgent.DriveState.YIELDING
		else:
			var v_safe_stop: float = sqrt(2.0 * config.comfort_decel * eff_stop)
			if cur_v > v_safe_stop or eff_stop < config.min_bumper_gap + cur_v * 0.5:
				var req_decel: float = (cur_v * cur_v) / maxf(2.0 * eff_stop, 0.2)
				var a_stop: float = -clampf(req_decel, 0.5, config.max_decel)
				if a_stop < best_accel:
					best_accel = a_stop
					state = VehicleAgent.DriveState.YIELDING if eff_stop < 8.0 else VehicleAgent.DriveState.APPROACHING_JUNCTION

	best_accel = clampf(best_accel, -config.max_decel, config.max_accel)

	if v.is_changing_lanes:
		state = VehicleAgent.DriveState.LANE_CHANGING

	return {
		"accel": best_accel,
		"state": state
	}

# Local per-car check: is this car slowed down enough by traffic ahead to consider overtaking?
func should_attempt_overtake(
	v: VehicleAgent,
	has_leader: bool,
	leader_gap: float,
	leader_speed: float,
	track_speed_limit: float,
	config: TrafficConfig
) -> bool:
	if not has_leader:
		return false
	var target_v: float = minf(track_speed_limit, config.max_speed)
	# Only bother changing lanes if the car ahead is meaningfully slower or blocking us closely
	if leader_speed > target_v * 0.85 and v.speed > target_v * 0.80:
		return false
	var trigger_gap: float = config.min_bumper_gap + v.speed * config.time_headway + 6.0
	return leader_gap < trigger_gap
