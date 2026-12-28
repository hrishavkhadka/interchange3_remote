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
- `RoadSegment`: `p0..p3`, `t_cut_start`, `t_cut_end`, `start_port_id`, `end_port_id`, `road_type`, `lut`, `get_length()`, `to_dict()`, `from_dict()`. *(Planned 6C/6D: `allow_lane_changes`, `speed_limit_mps`.)*
- `RoadGraph`: Holds `nodes`, `ports`, `segments`, `is_preview_graph: bool`; provides `add_segment_between_nodes()`, `split_segment_at_t()`, `remove_segment()`, `solve_dirty_junctions()`, `solve_all_junctions()`, `push_undo_snapshot()`, `undo()`, `redo()`, `to_snapshot()`, `from_snapshot(snap, as_preview = false)`, `get_snap_nodes()`, and `get_snap_segments()`.
- `RoadEditOps`: `drag_edge_lanes()` with opposite-edge lock, plus upgrade, flip, and demolish edits.

### `snapping/snap_result.gd`, `snap_config.gd` & `snap_resolver.gd`
- `SnapResult`: `enum SnapType { NONE, NODE, LANE, SEGMENT, ANGLE, GUIDELINE, ANGLE_AND_GUIDELINE }`.
- `SnapConfig`: `all_enabled`, `node_enabled`, `lane_enabled`, `segment_enabled`, `angle_enabled`, `guideline_enabled`, radii/tolerances.
- `SnapResolver`: `resolve(...)` with strict priority `NODE > LANE > SEGMENT > ANGLE+GUIDELINE > ANGLE / GUIDELINE > FREE`.

### `junctions/connection_port.gd` (`class_name ConnectionPort`)
- Tracks `segment_id`, `node_id`, `is_start`, `offset_mode`, `align_ref`, `local_offset_xz`, `world_pos`, `out_dir`, `right_dir`, `cutback_dist`, `t_cut`, and `lane_anchors` (`{lane_index, pos, dir, is_incoming, width}`).

### `junctions/junction_node.gd` (`class_name JunctionNode`)
- **Enums & Constants (Phase 6A/6B):**
  - `enum SignType { NONE, YIELD, STOP }`
  - `enum SignalPreset { CYCLE_ENTRIES, CYCLE_EXITS }`
  - `DEFAULT_PHASE_START_BUFFER`, `DEFAULT_PHASE_DURATION`
- **Persistent Graph Fields:** `id`, `anchor_pos`, `port_ids`, `has_manual_overrides: bool`, `manual_overrides: Dictionary` (`conn_key -> bool`), plus Phase 6 control fields: `port_signs: Dictionary`, `lights_enabled: bool`, `signal_cycle_offset: float`, `always_green_conns: Array[String]`, `signal_phases: Array[Dictionary]` (`{name, active_conns, start_buffer, phase_duration}`), `has_custom_signal_plan: bool`. Serialized via `to_dict()` / `from_dict()`. *(Planned 6C: `allow_enter_blocked: bool = false`.)*
- **Computed Geometry & Routing Fields:** `kind` (`ORPHAN`, `ENDPOINT`, `CONTINUATION`, `TRANSITION`, `JUNCTION`), `boundary_poly`, `boundary_polys`, `corner_records`, `is_degenerate`, `all_lane_connections`, `default_lane_connections`, `active_lane_connections`, `orphan_entry_count`, `orphan_exit_count`, and runtime `control_topology_sig: String` (unserialized so Undo/Redo snapshot restores bypass topology-change reset).
- **Computed Conflict & Reservation Fields:**
  - `lane_conflicts: Array[Dictionary]`: Canonical unique conflict records with stable integer `id`.
  - `connector_conflicts: Dictionary`: `conn_key -> Array[Dictionary]` pre-sorted by `my_s_enter` (exact encounter order along the connector).
  - `connector_lengths: Dictionary`: `conn_key -> float` (meters).
- **Helper Methods:** `has_orphan_lanes()`, `get_connector_conflicts(conn_key, blocking_only = true)`, `get_first_blocked_conflict(conn_key, reserved_conns)`, `count_conflicts_by_type()`, `set_connection_override()`, `toggle_manual_lane_connection()`, `reset_to_default_connections()`.
- **Control & Signal Helpers (Phase 6A/6B):** `sign_label(sign_type)`, `get_port_sign(pid)`, `set_port_sign(pid, sign_type)`, `cycle_port_sign(pid)`, `set_lights_enabled(enabled)`, `reset_signals_to_default_preset()`, `apply_signal_preset(preset)`, `apply_unconflicted_always_green()`, `toggle_conn_always_green(conn_key)`, `toggle_conn_in_phase(phase_idx, conn_key)`, `move_signal_phase(phase_idx, delta)`, `remove_signal_phase(phase_idx)`, `add_signal_phase()`, `get_unassigned_signal_conns()`, `prune_control_config()`.

### `junctions/junction_solver.gd` (`class_name JunctionSolver`)
- `MAX_COMPATIBLE_TURN_DEG = 150.0`, `MAX_CUTBACK_METERS = 44.0`, `MIN_REMAINING_SEGMENT_BODY = 3.0`.
- `solve_junction(node, graph)` pipeline: clears control config on `ORPHAN`/`ENDPOINT`/`CONTINUATION` (non-preview graphs) -> world-space degree-2 check -> CW perimeter sort & cutbacks -> up to 20 rebalancing passes (`min_arc_arm`, arm-balance, sibling mouth alignment, collision avoidance) -> `_build_all_lane_connections()` (4-regime short-arm circular-arc Beziers + `_untangle_shared_endpoint_curves()`) -> `_resolve_lane_connection_states()` (skipped when `graph.is_preview_graph == true`) -> `_build_lane_envelope_polygons()` (fixed pool `JOIN_ROUND` + flush mouth clipping).
- `_resolve_lane_connection_states()` Step 6 builds `control_topology_sig` from sorted `port_ids` and `all_lane_connections` keys, calls `node.prune_control_config()`, and if topology/roads changed on an already-solved signalized junction, calls `node.reset_signals_to_default_preset()` (clearing `always_green_conns` & `has_custom_signal_plan` and recalculating the default preset).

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

### `traffic/` (`src/core/traffic/` — Phases 5 & 6A/6B)

#### `traffic/traffic_config.gd` (`class_name TrafficConfig`)
- Centralized tuning resource/object: `max_vehicles`, `vehicle_length`, `vehicle_width`, `max_speed`, `comfort_decel`, `max_decel`, `min_bumper_gap`, `follow_lookahead_steps`, `spawn_clear_distance`, `enable_lane_changes`, `lc_min_merge_length`, `lc_merge_time`, `lc_front_gap_time`, `lc_front_gap_min`, `lc_rear_gap_time`, `lc_rear_gap_min`, `lc_avoid_return_time`, `stuck_speed_threshold`. *(Planned 6D/6E: higher `max_speed` ceiling, `VehicleClass { LIGHT, HEAVY }` specs.)*

#### `traffic/lane_track.gd` (`class_name LaneTrack`)
- `enum TrackKind { SEGMENT_LANE, JUNCTION_CONNECTOR }`
- Uniform 1D arc-length track representation for both segment lanes and junction connectors: `id`, `kind`, `segment_id`, `lane_index`, `conn_key`, `length`, `lane_change_neighbor_ids`.
- Geometry queries: `sample_pos(s)`, `sample_dir(s)`, `sample_speed_limit(s)`, `project_point_xz(world_pos)`.

#### `traffic/route_graph.gd` (`class_name RouteGraph`) & `traffic/route_pathfinder.gd` (`class_name RoutePathfinder`)
- `RouteGraph`: Compiles `RoadGraph` into indexed `LaneTrack`s (`tracks`, `node_departing_tracks`, `connector_by_key`, `segment_tracks`), bridging `CONTINUATION` nodes in world space and wiring `JUNCTION_CONNECTOR` transitions. Exposes `rebuild(graph, config)`, `get_track(tid)`, `can_reach_node(tid, dst_
