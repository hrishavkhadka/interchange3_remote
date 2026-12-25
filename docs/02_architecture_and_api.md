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
- **Persistent Graph Fields:** `id`, `anchor_pos`, `port_ids`, `has_manual_overrides: bool`, `manual_overrides: Dictionary` (`conn_key -> bool`). Serialized via `to_dict()` / `from_dict()`.
- **Computed Geometry & Routing Fields:** `kind` (`ORPHAN`, `ENDPOINT`, `CONTINUATION`, `TRANSITION`, `JUNCTION`), `boundary_poly`, `boundary_polys`, `corner_records`, `is_degenerate`, `all_lane_connections`, `default_lane_connections`, `active_lane_connections`, `orphan_entry_count`, `orphan_exit_count`.
- **Computed Conflict & Reservation Fields:**
  - `lane_conflicts: Array[Dictionary]`: Canonical unique conflict records with stable integer `id`.
  - `connector_conflicts: Dictionary`: `conn_key -> Array[Dictionary]` pre-sorted by `my_s_enter` (exact encounter order along the connector).
  - `connector_lengths: Dictionary`: `conn_key -> float` (meters).
- **Helper Methods:**
  - `has_orphan_lanes() -> bool`
  - `get_connector_conflicts(conn_key, blocking_only = true) -> Array[Dictionary]`
  - `get_first_blocked_conflict(conn_key, reserved_conns: Dictionary) -> Dictionary` (supports `{conn_key: bool}`, `{conn_key: int}`, or `{conn_key: Array}` reservation maps)
  - `count_conflicts_by_type() -> Dictionary` (`{crossing, merge, diverge, total}`)
  - `set_connection_override(conn_key, want_active, is_default_active)`
  - `toggle_manual_lane_connection(from_port_id, from_lane, to_port_id, to_lane) -> bool`
  - `reset_to_default_connections()`

### `junctions/junction_solver.gd` (`class_name JunctionSolver`)
- `MAX_COMPATIBLE_TURN_DEG = 150.0`, `MAX_CUTBACK_METERS = 44.0`, `MIN_REMAINING_SEGMENT_BODY = 3.0`.
- `solve_junction(node, graph)` pipeline:
  1. World-space localized degree-2 check (`_ports_match_seamlessly_in_world`) -> `CONTINUATION` vs. `TRANSITION`.
  2. Perimeter-aware CW sort, anchor-projected baselines, continuous opposing-taper blending, inner-curb acute gore clearance, and angle-capped curb/lane setbacks.
  3. Up to 20 rebalancing passes: `_enforce_forward_facing_corners`, `_enforce_lane_turn_clearance` (physically grounded `min_arc_arm = clamp(5.0 * tan(theta/2), 2.2, 7.5)` + arm-balance ratio `0.24..0.46` across `22°..150°`), `_align_parallel_sibling_mouths`, and `_do_mouths_or_ribbons_collide`.
  4. `_build_all_lane_connections()`: Generates complete cross-port curve pool via `_build_stream_beziers_2d()` (Mode 1 straight/shift `<= 16°`, Mode 2 hairpin `> 150°`, Mode 3 short-arm circular-arc Bezier `h0 = u - (1 - k_arc) * min(u, v)` preserving concentricity and eliminating $u/v^2$ exit whip, Mode 4 positive floor-bounded chord fallback), followed by `_untangle_shared_endpoint_curves()` (cross-stream diverge/merge interior-crossing removal with `>= 0.42` handle floor and stream-uniform scaling).
  5. `_resolve_lane_connection_states()` (**skipped when `graph.is_preview_graph == true`**): Invokes `LaneConnectorAlgo.compute_default_connections()`, applies & prunes `node.manual_overrides`, populates `default_lane_connections` / `active_lane_connections`, counts orphans, and calls `ConflictDetector.analyze_junction(node)`.
  6. `_build_lane_envelope_polygons()`: Builds fixed asphalt patch from `all_lane_connections` using `0.35m` straight mouth tails + `JOIN_ROUND` (`+0.015m` margin), hierarchical binary-tree Clipper2 union, `_clip_polygons_to_mouths()` flush cutter boxes, and `_simplify_collinear_polygon()`, with curb-fillet and convex-hull fallbacks.

### `routing/lane_connector_algo.gd` (`class_name LaneConnectorAlgo`)
- `make_connection_key(from_port_id, from_lane, to_port_id, to_lane) -> String` (`"portA|laneA|portB|laneB"`).
- `make_stream_key(from_port_id, to_port_id) -> String`.
- `get_sorted_port_lanes(port, mouth, want_incoming) -> Array[Dictionary]` (strictly left-to-right from driver perspective).
- `compute_default_connections(leg_entries, mouth_data) -> Dictionary`: Custom default lane-assignment algorithm returning `{"active_keys": Dictionary, "sharp_blocked_streams": Dictionary}`.

### `routing/conflict_detector.gd` (`class_name ConflictDetector`)
- `enum ConflictType { CROSSING, MERGE, DIVERGE }`
- `enum PriorityRole { YIELD = -1, EQUAL = 0, PRIORITY = 1 }` (`PRIORITY_TURN_DIFF_DEG = 25.0`)
- `analyze_junction(node: JunctionNode) -> Dictionary`: Samples active curves (`CURVE_SAMPLES = 16`), detects `DIVERGE` (`same_origin`, `blocks_reservation = false`), `MERGE` (`same_dest`, `blocks_reservation = true`, polyline proximity entry window), and `CROSSING` (AABB-culled segment intersection with deduplication & angle-scaled clearance zone `[s_enter, s_exit]`, `blocks_reservation = true`). Returns `{conflicts, by_connector, connector_lengths}`.
- `detect_junction_conflicts(node) -> Array[Dictionary]`, `type_label()`, `priority_label()`.

## Implemented Engine Modules (`src/engine/`)
- `debug/orbit_camera.gd` (`class_name OrbitCamera`): Modifier-safe orbit camera.
- `debug/debug_sandbox.gd` & `debug/road_placement_test.gd`: Phase 0–1 visualizers.
- `debug/snap_placement_sandbox.gd`: Primary interactive testbed featuring:
  - Tools: `BUILD` (`B`), `LANE_DRAG` (`L`), `UPGRADE` (`U`), `FLIP` (`V`), `DEMOLISH` (`X`), `CONNECTOR` (`C`).
  - Synced snap toggles (`_on_toggle_all`, `_on_toggle_mode`, `_sync_snap_buttons`).
  - Single-junction Lane Connector Editor (`_append_connector_editor_tris`, `_sync_connector_panel`): Entry solid cyan circles, Exit hollow amber rings, red orphan dots, orphan warning badges on non-edited junctions, click-to-connect & direct ribbon toggle, Reset/Autofill buttons, `CROSSING`/`MERGE` conflict diamonds, and live **magenta** reservation-block preview on active-connector hover.
  - Live `_preview_graph` (`as_preview = true`) with mid-segment split previews and global Undo/Redo.

## Planned Next Modules (Phase 5+)
- `src/core/traffic/` **(Phase 5)**: Lane-level routing graph (bridging segments, `CONTINUATION` nodes, and junction `active_lane_connections`), A* lane pathfinder, Two-Stage Dynamic Lookahead junction reservation manager, 1D arc-length vehicle controller (IDM + curve speed limits), spawners, and sinks.
- `src/engine/traffic/` **(Phase 5)**: `MultiMeshInstance3D` vehicle renderer & traffic debug overlays (reservations, braking distances, vehicle states).
- `src/core/levels/` & `src/engine/` **(Phase 6+)**: 3D road/junction mesh extrusion, traffic signals/phases, Move-It node editing, level schema/scoring, and vertical elevation/bridges.
