# Class, Module & Function Hierarchy — interchange3

## Implemented Core Modules (`src/core/`)

### `math/bezier4.gd` (`class_name Bezier4`)
- `eval_point(p0, p1, p2, p3, t) -> Vector3`: Evaluates cubic Bezier position at `t ∈ [0, 1]`.
- `eval_tangent(p0, p1, p2, p3, t) -> Vector3`: Evaluates first derivative `B'(t)`.
- `eval_unit_tangent(p0, p1, p2, p3, t) -> Vector3`: Safe normalized tangent with endpoint fallback.
- `sample_points(p0, p1, p2, p3, segments) -> PackedVector3Array` and `sample_points_range(...)`: Uniform-`t` and cutback-range curve sampling.

### `math/bezier_placement.gd` (`class_name BezierPlacement`)
- `enum PlacementMode { STRAIGHT, CURVE, S_CURVE }`
- `build_control_points(start_pos, end_pos, mode, bend_offset) -> Dictionary`: Basic 2-point builder (`p0..p3`).
- `build_from_click_points(points, mode, bend_offset) -> Dictionary`: Progressive multi-click builder (`2` pts -> straight; `3` pts in `CURVE`/`S_CURVE` -> simple curve; `4` pts in `S_CURVE` -> S-curve).
- `offset_curve_points(...)` / `offset_curve_points_range(...)`: Horizontal 2D right-normal offset curves.

### `math/arc_length_lut.gd` & `math/geom2d.gd`
- `ArcLengthLUT`: Converts arc-length distance `s` <-> parameter `t` for cutbacks and sampling.
- `Geom2D`: XZ projection (`xz`, `to_v3`), right normals, line/segment intersections, polygon cleanup, and self-intersection checks.

### `roads/lane_def.gd` (`class_name LaneDef`)
- `enum Direction { FORWARD, BACKWARD }`
- Fields: `index`, `direction`, `width` (default `3.5m`), `lateral_offset` (negative = left, positive = right looking `p0->p3`).
- `from_char(ch, lane_width) -> LaneDef`, `direction_label() -> String`.

### `roads/road_type.gd` (`class_name RoadType`)
- Fields: `id`, `pattern`, `lane_width`, `total_width`, `lanes: Array[LaneDef]`.
- `from_pattern(pattern_str, lane_width) -> RoadType`: Parses `F`/`B` strings and computes centered lane offsets.
- `from_lanes(custom_id, custom_lanes) -> RoadType`: Builds custom road definitions directly from `LaneDef` arrays.

### `roads/road_segment.gd`, `roads/road_graph.gd` & `roads/road_edit_ops.gd`
- `RoadSegment`: Stores `p0..p3`, `t_cut_start`, `t_cut_end`, `road_type`, `lut`, and `get_length()`.
- `RoadGraph`: Holds `nodes`, `ports`, `segments`, snapshot Undo/Redo (`undo()`, `redo()`, `push_undo_snapshot()`), `get_snap_nodes()`, and `get_snap_segments()`.
- `RoadEditOps`: Implements `drag_edge_lanes()` with opposite-edge lock plus upgrade, flip, and demolish edits.

### `snapping/snap_result.gd`, `snapping/snap_config.gd` & `snapping/snap_resolver.gd`
- `SnapResult`: `enum SnapType { NONE, NODE, LANE, SEGMENT, ANGLE, GUIDELINE, ANGLE_AND_GUIDELINE }` and snap metadata fields.
- `SnapConfig`: Toggles (`all_enabled`, `node_enabled`, `lane_enabled`, `segment_enabled`, `angle_enabled`, `guideline_enabled`) and radii/tolerances.
- `SnapResolver`: `resolve(...)` with strict priority `NODE > LANE > SEGMENT > ANGLE+GUIDELINE > ANGLE / GUIDELINE > FREE`.

### `junctions/connection_port.gd`, `junction_node.gd` & `junction_solver.gd`
- `ConnectionPort`: Tracks `segment_id`, `node_id`, `is_start`, `world_pos`, `out_dir`, `right_dir`, `cutback_dist`, `t_cut`, and `lane_anchors`.
- `JunctionNode`: Tracks `id`, `anchor_pos`, `port_ids`, `kind` (`ORPHAN`, `ENDPOINT`, `CONTINUATION`, `TRANSITION`, `JUNCTION`), `boundary_poly`, `corner_records`, and `is_degenerate`.
- `JunctionSolver`: `solve_junction(node, graph)` performs perimeter-aware CW sorting, anchor-referenced cutback baselines, continuous opposing-taper blending, angle-capped lane/curb setbacks, up to 20 rebalancing passes (forward-facing arms, parallel sibling mouth alignment, ribbon clearance), tangent-extension + symmetric corner fillets, and convex-hull fallback.

## Implemented Engine Modules (`src/engine/`)
- `debug/orbit_camera.gd` (`class_name OrbitCamera`): Modifier-safe orbit camera (`WASD` pan, `Q/E/R/F` yaw/pitch, `T/G` & wheel zoom, middle-drag pan, `focus_on_bounds()`).
- `debug/debug_sandbox.gd`: Initial Phase 0 Bezier curve/handle/tangent visualizer.
- `debug/road_placement_test.gd`: Phase 1 road-pattern and 3-mode curve previewer.
- `debug/snap_placement_sandbox.gd`: Primary interactive testbed with `BUILD`/`LANE_DRAG`/`UPGRADE`/`FLIP`/`DEMOLISH`, `J` junction overlay, live `_preview_graph`, Undo/Redo, and parity-aware lane-block / curb-flush snap refinement (`_build_lane_block_offsets`, `_refine_lane_block_snap`).

## Planned Next Modules (Phase 4+)
- `src/core/routing/`: Default lane-connector pairing rules, apex-aware Bezier routing, `Geometry2D.is_point_in_polygon()` containment validation, conflict detection, and manual overrides.
- `src/core/traffic/` & `src/core/levels/`: Vehicle simulation, spawners/sinks, and puzzle evaluation.
