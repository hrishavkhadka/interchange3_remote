# Class, Module & Function Hierarchy — interchange3

## Planned Core Data & Logic Modules (`src/core/`)
- `math/bezier4.gd`: 4-point cubic Bezier evaluation (`eval_point(p0, p1, p2, p3, t)`), first derivative/tangent (`eval_tangent(...)`), uniform/arc-length sampling, and closest point lookup.
- `roads/lane_def.gd`: Single lane definition (`direction`, `width`, `lateral_offset`, `lane_type`).
- `roads/road_type.gd`: Ordered lane list (parsed from patterns like `F`, `B`, `FFFFBBB`, `BF`, `FFBF` or custom builder) and total width calculation.
- `roads/road_segment.gd`: Segment ID, `road_type_id`, 4 control points (`p0, p1, p2, p3`), and start/end `port_id` references.
- `junctions/connection_port.gd`: Attachment point (`id`, `node_id`, `segment_id`, `is_start`, `offset_mode`, `lateral_offset`, `world_pos`, `tangent`).
- `junctions/junction_node.gd`: Junction ID, `center`, attached `port_ids`, `boundary_polygon`, and `lane_connections`.
- `snapping/snap_resolver.gd`: Evaluates active snap candidates and picks highest-priority match.
- `routing/lane_connector_algo.gd`: Integration point for user's default lane-connection algorithm + manual override list.
- `traffic/vehicle_controller.gd`: Integration point for user's individual vehicle movement/behavior algorithm.

## Engine & Debug Modules (`src/engine/`)
- `debug/debug_draw_3d.gd`: Immediate-mode 3D line/point/ring drawer for control points, tangents, bounds, and terminal state logs.
- `debug/debug_sandbox.gd`: Minimal playable 3D camera + debug testbed scene.
