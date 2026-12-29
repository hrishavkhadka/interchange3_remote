class_name TrafficConfig
extends RefCounted

# =============================================================================
# Central tunable settings for Phase 5/6 routing, driving, lane changes & junctions.
# All distances are in meters, speeds in m/s, accelerations in m/s^2, times in seconds.
# =============================================================================

# --- Vehicle Physical & Speed Limits ---
var vehicle_length: float = 4.2            # Bumper-to-bumper car length
var vehicle_width: float = 1.8             # Visual width
var default_speed_limit: float = 14.0      # Default road speed limit (~50 km/h)
var max_speed: float = 36.5                # Global ceiling (~131 km/h) for A* heuristic & cars
var max_accel: float = 7.0                 # Snappy acceleration
var comfort_decel: float = 4.5             # Smooth braking for curves / approaching junctions
var max_decel: float = 7.5                 # Firm braking for sudden stops / short gaps
var max_lateral_accel: float = 4.2         # Controls how much cars slow down on tight bends
var min_curve_speed: float = 4.5           # Floor so sharp turns never stall cars
var u_turn_max_speed: float = 4.2          # Speed cap (~15 km/h) on same-port U-turn loops

# --- Variable Speed Limit Settings (Phase 6D) ---
var speed_limit_presets_kmh: Array[int] = [30, 50, 70, 90, 110, 130]
var min_speed_limit_kmh: int = 10
var max_speed_limit_kmh: int = 130
var speed_limit_step_kmh: int = 10

# --- Car Following (Independent Per-Vehicle) ---
var min_bumper_gap: float = 1.8            # Minimum standstill gap between bumpers
var time_headway: float = 0.65             # Extra gap per m/s of speed (keeps flow snappy)
var follow_lookahead_steps: int = 4        # How many upcoming tracks to scan for a lead car

# --- Lane Changing (Planned & Overtaking) ---
var enable_lane_changes: bool = true
var min_segment_len_for_lane_change: float = 12.0
var lc_min_merge_length: float = 9.0       # Minimum forward length of the smooth merge curve
var lc_merge_time: float = 0.7             # Scales merge curve length with speed
var lc_front_gap_min: float = 5.5          # Minimum safe space ahead in target lane
var lc_front_gap_time: float = 0.65        # Speed-scaled front safety margin
var lc_rear_gap_min: float = 5.0           # Minimum safe space behind in target lane
var lc_rear_gap_time: float = 0.7          # Speed-scaled rear safety margin
var lc_cooldown_after_change: float = 0.35 # Short pause before next onward change
var lc_avoid_return_time: float = 5.0      # Prevents ping-ponging back into old lane

# --- Junction Approach, Reservation & Anti-Gridlock (Milestone 5C) ---
var approach_lookahead_max: float = 45.0   # Max distance before stop line to check conflicts
var approach_margin: float = 3.0           # Extra buffer on dynamic braking lookahead
var commit_min_dist: float = 2.5           # Minimum point-of-no-return distance
var commit_max_dist: float = 14.0          # Maximum point-of-no-return distance
var commit_margin: float = 2.0             # Extra buffer on firm-braking commit distance
var exit_lane_clear_gap: float = 1.5       # Extra room beyond vehicle_length on exit lane
var caution_speed_factor: float = 0.65     # Speed cap (65%) on conflicting YIELD/EQUAL approaches
var conflict_s_margin: float = 0.75        # Safety pad for 16-sample vs high-res connector arc length
var use_priority_roles: bool = true        # Use ConflictDetector priority_role on simultaneous ties

# --- Routing & Graph Building (Milestone 5A) ---
var segment_track_samples: int = 48        # Pre-sampled points per road lane
var connector_track_samples: int = 24      # Pre-sampled points per junction turn curve
var continuation_match_radius: float = 1.2 # Max XZ distance to bridge seamless CONTINUATION lanes
var continuation_min_dir_dot: float = 0.5  # Min heading alignment (~60 deg) for CONTINUATION bridge
var route_lane_change_penalty_sec: float = 1.8 # Extra time cost in A* to avoid pointless lane weaving
var route_u_turn_penalty_sec: float = 6.0      # Anti-looping penalty for U-turn connectors in A*
var route_junction_shift_tiebreak: float = 0.05 # Tiny tiebreak for smoother lane selection
var pathfinder_max_iterations: int = 10000 # Safety ceiling against pathological graphs

# --- Spawning & Stuck-Car Fallbacks ---
var spawn_clear_distance: float = 9.0      # Empty space needed at start of lane before spawning
var max_vehicles: int = 250                # Hard cap for simulation stability
var stuck_speed_threshold: float = 0.25    # Below this speed, stuck watchdog starts ticking
var stuck_nudge_time: float = 6.0          # Seconds before a clear stalled car gets a gentle nudge
var stuck_nudge_speed: float = 2.0         # Gentle recovery speed
var stuck_lc_abort_time: float = 2.5       # Seconds before a blocked lane change safely resolves
