# Class, Module & Function Hierarchy — interchange3

## Implemented Core Modules (`src/core/`)

### `math/bezier4.gd` (`class_name Bezier4`)
- `eval_point(p0, p1, p2, p3, t) -> Vector3`: Evaluates cubic Bezier position at `t ∈ [0, 1]`.
- `eval_tangent(p0, p1, p2, p3, t) -> Vector3`: Evaluates first derivative `B'(t)`.
- `eval_unit_tangent(p0, p1, p2, p3, t) -> Vector3`: Safe normalized tangent with endpoint fallback.
- `sample_points(p0, p1, p2, p3, segments) -> PackedVector3Array`: Uniform-`t` curve sampling.

### `math/bezier_placement.gd` (`class_name BezierPlacement`)
- `enum PlacementMode { STRAIGHT, CURVE, S_CURVE }`
- `build_control_points(start_pos, end_pos, mode, bend_offset) -> Dictionary`: Basic 2-point builder (`p0..p3`).
- `build_from_click_points(points, mode, bend_offset) -> Dictionary`: Progressive multi-click builder (`2` pts -> straight; `3` pts in `CURVE`/`S_CURVE` -> simple curve; `4` pts in `S_CURVE` -> S-curve).
- `offset_curve_points(p0, p1, p2, p3, lateral_offset, segments) -> PackedVector3Array`: Horizontal 2D right-normal offset curve.

### `roads/lane_def.gd` (`class_name LaneDef`)
- `enum Direction { FORWARD, BACKWARD }`
- Fields: `index`, `direction`, `width` (default `3.5m`), `lateral_offset` (negative = left, positive = right looking `p0->p3`).
- `from_char(ch, lane_width) -> LaneDef`, `direction_label() -> String`.

### `roads/road_type.gd` (`class_name RoadType`)
- Fields: `id`, `pattern`, `lane_width`, `total_width`, `lanes: Array[LaneDef]`.
- `from_pattern(pattern_str, lane_width) -> RoadType`: Parses `F`/`B` strings and computes centered lane offsets.
- `from_lanes(custom_id, custom_lanes) -> RoadType`: Builds custom road definitions directly from `LaneDef` arrays.

### `snapping/snap_result.gd` (`class_name SnapResult`)
- `enum SnapType { NONE, NODE, LANE, SEGMENT, ANGLE, GUIDELINE, ANGLE_AND_GUIDELINE }`
- Fields: `snapped`, `snap_type`, `position`, `target_id`, `lane_index`, `curve_t`, `guide_start`, `guide_end`, `guide2_start`, `guide2_end`, `label`.

### `snapping/snap_config.gd` (`class_name SnapConfig`)
- Toggles: `all_enabled`, `node_enabled`, `lane_enabled`, `segment_enabled`, `angle_enabled`, `guideline_enabled`.
- Tolerances: `node_radius (2.5m)`, `lane_radius (1.2m)`, `segment_radius (2.0m)`, `angle_step_deg (15.0)`, `angle_tolerance_deg (4.0)`, `guideline_dist (1.5m)`.

### `snapping/snap_resolver.gd` (`class_name SnapResolver`)
- `resolve(raw_pos, config, nodes, segments, has_anchor_start, anchor_start, has_prev_dir, prev_dir, has_guide_override, guide_override_dir) -> SnapResult`:
  - Priority: `NODE > LANE > SEGMENT > ANGLE+GUIDELINE > ANGLE / GUIDELINE > FREE`.
  - Purely local reference directions (no global-axis fallback).

## Implemented Engine Modules (`src/engine/`)
- `debug/orbit_camera.gd` (`class_name OrbitCamera`): Modifier-safe orbit camera (`WASD` pan, `Q/E/R/F` yaw/pitch, `T/G` & wheel zoom, middle-drag pan, `focus_on_bounds()`).
- `debug/debug_sandbox.gd`: Initial Phase 0 Bezier curve/handle/tangent visualizer.
- `debug/road_placement_test.gd`: Phase 1 road-pattern and 3-mode curve previewer.
- `debug/snap_placement_sandbox.gd`: Current interactive placement, snapping, and minimizable HUD tray sandbox.

## Planned Next Modules (Phase 2–3)
- `src/core/math/arc_length_lut.gd`: Distance-in-meters (`s`) <-> Bezier parameter (`t`) conversion & De Casteljau split helper.
- `src/core/roads/road_segment.gd` & `road_graph.gd`: Typed graph state, serialization snapshots (Undo/Redo), and dirty-flag tracking.
- `src/core/junctions/connection_port.gd`, `junction_node.gd`, `junction_solver.gd`: Offset ports, clockwise curb-intersection cutbacks, fillet boundary polygons, and nearby-junction merging.
