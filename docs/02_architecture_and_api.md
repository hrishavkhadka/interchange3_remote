# Class, Module & Function Hierarchy — interchange3

## Implemented Core Modules (`src/core/`)

### `math/bezier4.gd` (`class_name Bezier4`)
- `eval_point(p0, p1, p2, p3, t) -> Vector3`: Evaluates cubic Bezier position at `t ∈ [0, 1]`.
- `eval_tangent(p0, p1, p2, p3, t) -> Vector3`: Evaluates first derivative `B'(t)`.
- `eval_unit_tangent(p0, p1, p2, p3, t) -> Vector3`: Safe normalized tangent with endpoint fallback.
- `split_at(p0, p1, p2, p3, t) -> Dictionary`: Exact De Casteljau cubic subdivision returning `left` and `right` sub-curve control points.
- `sample_points(...)` and `sample_points_range(...)`: Uniform-`t` and cutback-range curve sampling.

### `math/bezier_placement.gd` (`class_name BezierPlacement`)
- `enum PlacementMode { STRAIGHT, CURVE, S_CURVE }`
- `build_control_points(...)`, `build_from_click_points(...)`: Progressive multi-click cubic builders.
- `offset_curve_points(...)`, `offset_curve_points_range(...)`: Horizontal 2D right-normal offset curves.

### `math/arc_length_lut.gd` & `math/geom2d.gd`
- `ArcLengthLUT`: Converts arc-length distance `s` <-> parameter `t` (default 64 steps) via `t_to_distance()` and `distance_to_t()`.
- `Geom2D`: XZ projection (`xz`, `to_v3`), right normals, ray/line/segment intersections, `point_to_polygon_edge_distance`, polygon cleanup, and self-intersection checks.

### `roads/lane_def.gd`, `road_type.gd`, `road_segment.gd`, `road_graph.gd` & `road_edit_ops.gd`
- `LaneDef`: `enum Direction { FORWARD, BACKWARD }`, `index`, `direction`, `width` (`3.5m`), `lateral_offset` (`-` left, `+` right looking `p0->p3`).
- `RoadType`: `from_pattern(pattern_str, lane_width)`, `from_lanes(custom_id, custom_lanes)`.
- `RoadSegment`: `p0..p3`, `t_cut_start`, `t_cut_end`, `start_port_id`, `end_port_id`, `road_type`, `lut`, `get_length()`, `to_dict()`, `from_dict()`.
- `RoadGraph`: Holds `nodes`, `ports`, `segments`, `is_preview_graph: bool`; provides `add_segment_between_nodes()`, `split_segment_at_t()`, `remove_segment()`, `solve_dirty_junctions()`, `solve_all_junctions()`, `push_undo_snapshot()`, `undo()`, `redo()`, `to_snapshot()`, `from_snapshot(snap, as_preview = false)`, `get_snap_nodes()`, and `get_snap_segments()`.
- `RoadEditOps`: `drag_edge_lanes()` with opposite-edge lock, plus upgrade, flip, and demolish edits.

### `snapping/snap_result.gd`, `snap_config.gd` & `snap_resolver.gd`
- `SnapResult`: `enum SnapType { NONE, NODE, LANE, SEGMENT, ANGLE, GUIDELINE, ANGLE_AND_GUIDELINE }`.
- `SnapConfig`: `all_enabled`, `node_enabled`, `lane_enabled`, `segment_enabled`, `angle_enabled`, `guideline_enabled`, radii/tolerances.
- `SnapResolver`: `resolve(...)` with strict priority `NODE > LANE > SEGMENT > ANGLE+GUIDELINE > ANGLE / GUIDELINE > FREE`.

### `junctions/connection_port.gd` (`class_name ConnectionPort`)
- Tracks `segment_id`, `node_id`, `is_start`, `offset_mode`, `align_ref`, `local_offset_xz`, `world_pos`, `out_dir`, `right_dir`, `cutback_dist`, `t_cut`, and `lane_anchors` (`{lane_index, pos, dir, is_incoming, width}`).

### `junctions/junction_node.gd` (`class_name JunctionNode`)
- **Persistent Graph Fields:** `id`, `anchor_pos`, `port_ids`, `has_manual_overrides: bool`, `manual_overrides: Dictionary` (`conn_key -> bool`). Serialized via `to_dict()` / `from_dict()`. *(Phase 6 will add persistent junction control/signal configuration fields here, defaulting to `UNSIGNALIZED`.)*
- **Computed Geometry & Routing Fields:** `kind` (`ORPHAN`, `ENDPOINT`, `CONTINUATION`, `TRANSITION`, `JUNCTION`), `boundary_poly`, `boundary_polys`, `corner_records`, `is_degenerate`, `all_lane_connections`, `default_lane_connections`, `active_lane_connections`, `orphan_entry_count`, `orphan_exit_count`.
- **Computed Conflict & Reservation Fields:**
  - `lane_conflicts: Array[Dictionary]`: Canonical unique conflict records with stable integer `id`.
  - `connector_conflicts: Dictionary`: `conn_key -> Array[Dictionary]` pre-sorted by `my_s_enter` (exact encounter order along the connector).
  - `connector_lengths: Dictionary`: `conn_key -> float` (meters).
- **Helper Methods:** `has_orphan_lanes()`, `get_connector_conflicts(conn_key, blocking_only = true)`, `get_first_blocked_conflict(conn_key, reserved_conns)`, `count_conflicts_by_type()`, `set_connection_override()`, `toggle_manual_lane_connection()`, `reset_to_default_connections()`.

### `junctions/junction_solver.gd` (`class_name JunctionSolver`)
- `MAX_COMPATIBLE_TURN_DEG = 150.0`, `MAX_CUTBACK_METERS = 44.0`, `MIN_REMAINING_SEGMENT_BODY = 3.0`.
- `solve_junction(node, graph)` pipeline: world-space degree-2 check -> CW perimeter sort & cutbacks -> up to 20 rebalancing passes (`min_arc_arm`, arm-balance, sibling mouth alignment, collision avoidance) -> `_build_all_lane_connections()` (4-regime short-arm circular-arc Beziers + `_untangle_shared_endpoint_curves()`) -> `_resolve_lane_connection_states()` (skipped when `graph.is_preview_graph == true`) -> `_build_lane_envelope_polygons()` (fixed pool `JOIN_ROUND` + flush mouth clipping).

### `routing/lane_connector_algo.gd` (`class_name LaneConnectorAlgo`)
- `make_connection_key(from_port_id, from_lane, to_port_id, to_lane) -> String` (`"portA|laneA|portB|laneB"`).
- `make_stream_key(from_port_id, to_port_id) -> String`.
- `get_sorted_port_lanes(port, mouth, want_incoming) -> Array[Dictionary]` (left-to-right from driver perspective).
- `compute_default_connections(leg_entries, mouth_data) -> Dictionary`.

### `routing/conflict_detector.gd` (`class_name ConflictDetector`)
- `enum ConflictType { CROSSING, MERGE, DIVERGE }`
- `enum PriorityRole { YIELD = -1, EQUAL = 0, PRIORITY = 1 }` (`PRIORITY_TURN_DIFF_DEG = 25.0`)
- `analyze_junction(node: JunctionNode) -> Dictionary`: Detects `DIVERGE` (`blocks_reservation = false`), `MERGE` (`blocks_reservation = true`), and `CROSSING` (`blocks_reservation = true`, angle-scaled `[s_enter, s_exit]`). Returns `{conflicts, by_connector, connector_lengths}`.

---

### `traffic/` (`src/core/traffic/` — Implemented in Phase 5)

#### `traffic/traffic_config.gd` (`class_name TrafficConfig`)
- Centralized tuning resource/object: `max_vehicles`, `vehicle_length`, `vehicle_width`, `max_speed`, `comfort_decel`, `max_decel`, `min_bumper_gap`, `follow_lookahead_steps`, `spawn_clear_distance`, `enable_lane_changes`, `lc_min_merge_length`, `lc_merge_time`, `lc_front_gap_time`, `lc_front_gap_min`, `lc_rear_gap_time`, `lc_rear_gap_min`, `lc_avoid_return_time`, `stuck_speed_threshold`.

#### `traffic/lane_track.gd` (`class_name LaneTrack`)
- `enum TrackKind { SEGMENT_LANE, JUNCTION_CONNECTOR }`
- Uniform 1D arc-length track representation for both segment lanes and junction connectors: `id`, `kind`, `segment_id`, `lane_index`, `conn_key`, `length`, `lane_change_neighbor_ids`.
- Geometry queries: `sample_pos(s)`, `sample_dir(s)`, `sample_speed_limit(s)`, `project_point_xz(world_pos)`.

#### `traffic/route_graph.gd` (`class_name RouteGraph`) & `traffic/route_pathfinder.gd` (`class_name RoutePathfinder`)
- `RouteGraph`: Compiles `RoadGraph` into indexed `LaneTrack`s (`tracks`, `node_departing_tracks`, `connector_by_key`, `segment_tracks`), bridging `CONTINUATION` nodes in world space and wiring `JUNCTION_CONNECTOR` transitions. Exposes `rebuild(graph, config)`, `get_track(tid)`, `can_reach_node(tid, dst_node_id, enable_lane_changes)`, `debug_summary()`.
- `RoutePathfinder`: Static lane-level A* search `find_route(route_graph, start_tid, dst_node_id, config, enable_lane_changes) -> Dictionary` returning `{ok, track_ids, cost_sec}`.

#### `traffic/vehicle_agent.gd` (`class_name VehicleAgent`)
- `enum DriveState` (includes `LANE_CHANGING`, `IN_JUNCTION`, `STUCK`, plus normal cruising/following/yielding states).
- Core state: `id`, `color_seed`, `length`, `width`, `target_node_id`, `route_track_ids`, `step_idx`, `s`, `speed`, `accel`, `world_pos`, `world_dir`, `state`.
- Smooth lane-change state: `is_changing_lanes`, `lc_is_mandatory`, `lc_force_crawl`, `lc_from_track_id`, `lc_from_start_s`, `lc_target_track_id`, `lc_target_start_s`, `lc_target_end_s`, `lc_dist`, `lc_length`, `lc_points`, `lc_cum_dists`, `lc_cooldown` (`0.25s` onward chaining), `avoid_track_id`, `avoid_timer` (`config.lc_avoid_return_time` return block).
- Junction & deadlock state: `reserved_node_id`, `reserved_conn_key`, `is_committed_to_junction`, `held_conflict_ids`, `arrival_ticket`, `junction_wait_time`, `stuck_timer`, `deadlock_recoveries`.
- Key methods: `current_track_id()`, `next_track_id()`, `is_next_step_same_segment(route_graph)`, `lc_progress()`, `lc_projected_target_s()`, `begin_smooth_lane_change(...)`, `finish_lane_change()`, `sync_world_pose(route_graph)`.

#### `traffic/vehicle_driver.gd` (`class_name VehicleDriver`)
- Independent per-vehicle longitudinal controller:
  - `compute_drive_command(v, track_limit, has_leader, leader_gap, leader_speed, stop_dist, junction_speed_cap, config) -> Dictionary` (`{accel, state}`).
  - `should_attempt_overtake(v, has_leader, leader_gap, leader_speed, track_limit, config) -> bool`.

#### `traffic/traffic_spawner.gd` (`class_name TrafficSpawner`)
- Manages valid origin-destination pairs (`valid_od_pairs`) across dead-end/source nodes and triggers periodic spawns via `refresh_valid_pairs(route_graph, enable_lane_changes)`, `step(dt, sim)`, `reset()`.

#### `traffic/junction_reservation_manager.gd` (`class_name JunctionReservationManager`)
- Constants: `FAIRNESS_WAIT_SEC = 8.0` (tuned from `3.0`), `PRIORITY_ETA_WINDOW = 2.2`, `REAR_CLEAR_MARGIN = 0.35`, `MAX_PLATOON_SIZE = 7` (tuned from `4`).
- Graph caches: `_nodes`, `_conn_to_node`, `_conn_conflicts`, `_conn_siblings`, `_conflict_points`.
- Runtime state: `_conflict_holders[node_id][conflict_id] -> Array[{vid, conn_key}]`, `_waiting_by_node[node_id]`, `_committed_by_conn[conn_key] -> Array[vid]`, `_next_arrival_ticket`, `total_reservations_granted`.
- Public API:
  - `rebuild(graph)`, `clear_all()`, `get_node_id_for_connector(conn_key)`, `get_sibling_connectors(conn_key)`
  - `begin_tick_approaches()`, `register_approach(v, conn_key, dist_to_entry, eta, d_commit)`
  - `query_soft_lookahead(v, conn_key) -> Dictionary` (`{blocked, yield_priority}`)
  - `try_claim_reservation(v, conn_key, dist_to_entry, config) -> bool`
  - `release_cleared_conflicts(v, cur_s)` (early per-conflict rear-bumper release)
  - `release_vehicle(v)`
  - Debug/test helpers: `get_active_reservation_count()`, `get_reserved_conn_keys()`, `get_reserved_conflict_points()`, `has_conflicting_double_lock()`.
- Platooning helpers: `_can_join_active_stream()`, `_is_conflict_held_by_same()`, `_is_conflict_held_by_other()`, `_has_starved_conflicting_waiter()`.

#### `traffic/traffic_simulation.gd` (`class_name TrafficSimulation`)
- Pure `RefCounted` simulation coordinator (`vehicles`, `running`, `speed_multiplier`, counters `total_spawned`, `total_cleared`, `total_lane_changes`, `total_rerouted_on_edit`, `total_alt_exit_switches`, `total_deadlock_recoveries`).
- Tuning fields: `early_lc_seek_dist = 65.0`, `early_lc_seek_speed_ratio = 0.65`, `max_spawn_lane_change_offset = 0`, `mandatory_min_smooth_len = 6.5`, `mandatory_reserve_base = 10.0`, `mandatory_reserve_per_extra = 8.0`, `stuck_display_sec = 7.0`, `deadlock_first_wait_sec = 10.0`, `deadlock_repeat_wait_sec = 3.5`, `deadlock_mid_merge_wait_sec = 5.5`, `deadlock_crawl_speed = 2.6`.
- Performance caches: dense `_track_occ`, `_active_mergers`, `_committed_exit_len`, and per-rebuild `_od_spawn_cache`.
- Lifecycle & stepping: `rebuild_from_graph(graph)` (non-destructive vehicle preservation & live rerouting), `clear_vehicles()`, `step(dt)` (sub-stepped at `max_substep = 0.05s`), `try_spawn_between(src_node_id, dst_node_id)`, `debug_summary()`.
- Lane changing: `_try_mandatory_lane_change()`, `_try_overtake_lane_change()` (lazy A*, eligible-lane-only, polite), `_is_swept_corridor_safe()`, `_is_overtake_polite_and_safe()`, `_check_zipper_merge_override()`, `_compute_early_lc_speed_cap()`, `_compute_mandatory_deadline()`, `_has_conflicting_active_merge()`.
- Junction & deadlock: `_prepare_junction_approaches()`, `_can_participate_in_junction_claim()` (supports mixed-destination queue follow-through), `_evaluate_junction_reservation()`, `_is_connector_exit_clear()`, `_try_switch_to_open_exit_connector()`, `_try_deadlock_recovery()` (5 targeted queue-head cases).

## Implemented Engine Modules (`src/engine/`)
- `debug/orbit_camera.gd` (`class_name OrbitCamera`): Modifier-safe orbit camera.
- `debug/debug_sandbox.gd` & `debug/road_placement_test.gd`: Phase 0–1 visualizers.
- `debug/snap_placement_sandbox.gd`: Primary interactive testbed integrating all build/edit/connector tools, live `_preview_graph`, global Undo/Redo, plus Phase 5 Traffic Simulation controls (Play/Pause, Reset, speed multiplier) and traffic/reservation visual overlays.
- `traffic/`: Vehicle mesh rendering and live state/reservation debug visualization.

## Planned Next Modules (Phase 6+)
- `src/core/traffic/` **(Phase 6 — Active Next Target)**: `TrafficSignalController` (runtime phase clocks, `GREEN`/`YELLOW`/`RED` + All-Red state lookup by `conn_key`), persistent junction control config on `JunctionNode` (`UNSIGNALIZED`, `PRIORITY_SIGNS`, `TRAFFIC_LIGHT`), and signal-aware updates to `JunctionReservationManager` & `TrafficSimulation`.
- `src/engine/` **(Phase 6)**: Interactive Junction Control / Signal Editor UI and 3D stop-line / signal-head visualizers in `snap_placement_sandbox.gd`.
- `src/core/levels/` & `src/engine/` **(Phase 7+)**: Fixed-quota puzzle spawners with directional demand splits, level timer/win-fail evaluator, save/load level JSON, 3D road/junction mesh extrusion, Move-It node editing, vehicle variety/blinkers, and vertical elevation/bridges.
