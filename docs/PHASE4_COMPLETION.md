# Phase 4 Completion Summary — Custom Lane Routing, Live Connector Editor, Conflict Detection & Curve Polish

**Repository:** `D:\interchange_versions\interchange3` (Godot 4.8-stable / Strictly Typed GDScript)  
**Status:** Complete — Ready for Phase 5 (Route Graph / A* Pathfinding, Spawners/Sinks & Vehicle Simulation with Junction Reservations)

---

## 1. Delivered Capabilities

### Custom Default Lane-Connector Routing (`src/core/routing/lane_connector_algo.gd`)
* Implemented `LaneConnectorAlgo.compute_default_connections(leg_entries, mouth_data)` replacing the Phase 3 all-to-all placeholder, outputting default `active_keys` and `sharp_blocked_streams` (`-2`).
* Exposed canonical key helpers (`make_connection_key`, `make_stream_key`) and driver-perspective left-to-right lane sorting (`get_sorted_port_lanes`).

### Stateless Override Persistence & Preview Fast Path (`junction_node.gd`, `road_graph.gd`, `junction_solver.gd`)
* Split `JunctionNode` connection state into fixed geometry pool (`all_lane_connections`), solver defaults (`default_lane_connections`), and final routable connections (`active_lane_connections`), with `orphan_entry_count` / `orphan_exit_count`.
* Implemented stateless diff persistence (`manual_overrides: Dictionary` storing only `conn_key -> bool` deviations from default), automatically pruning stale or default-matching entries on topology edits and persisting cleanly through Undo/Redo snapshots.
* Kept junction asphalt envelope (`boundary_polys`) fixed to `all_lane_connections` so editing active connectors never shifts road geometry.
* Added `RoadGraph.is_preview_graph` (`from_snapshot(snap, as_preview)`) so live cursor previews skip routing & conflict computation for smooth 60 FPS interaction.

### Reservation-Ready Conflict Detection (`src/core/routing/conflict_detector.gd`, `junction_node.gd`)
* Built `ConflictDetector.analyze_junction(node)` to precompute:
  1. Canonical `node.lane_conflicts` (`id`, `CROSSING`/`MERGE`/`DIVERGE`, `blocks_reservation`, exact intersection `point`, `t_a`/`t_b`, `s_a`/`s_b`, clearance windows `[s_enter, s_exit]`, `angle_deg`, and read-only `priority_a_vs_b` metadata).
  2. Per-connector `node.connector_conflicts[conn_key]` pre-sorted in exact order of encounter (`my_s_enter`) plus `node.connector_lengths[conn_key]`.
* Added vehicle-ready helpers on `JunctionNode`: `get_connector_conflicts()`, `get_first_blocked_conflict(conn_key, reserved_conns)`, and `count_conflicts_by_type()`.

### Live Lane Connector Editor & Debug UX (`snap_placement_sandbox.gd`)
* Added `CONNECTOR` (`C`) tool with single-junction editing, Entry solid cyan circles, Exit hollow amber rings, click-to-connect and direct ribbon toggling, hover isolation, red orphan lane dots, non-edited junction orphan warning badges, Reset to Default, and Autofill Orphans.
* Added conflict debug overlay (red `CROSSING` diamonds, amber `MERGE` diamonds, live panel counts) and **active-connector hover reservation preview** (highlights every blocked/yielding path in magenta and pops shared conflict diamonds with white rims).
* Fixed Snap Toggle button synchronization (`_on_toggle_all`, `_on_toggle_mode`, `_sync_snap_buttons`) and removed redundant global Undo/Redo buttons from the connector panel.

### Junction Geometry & Curve Quality Refinements (`junction_solver.gd`)
* **Flush Mouth-Edge Clipping:** Replaced `0.03m` stub + `JOIN_MITER` with `0.35m` straight tangent tails + `JOIN_ROUND` (`+0.015m` margin) + finite mouth cutter boxes (`_clip_polygons_to_mouths`) + collinear simplification, eliminating sawtooth/jagged cutback edges.
* **Turning-Arm Setbacks & Short-Arm Circular-Arc Beziers:** Upgraded `_enforce_lane_turn_clearance()` (`min_arc_arm = clamp(5.0 * tan(theta/2), 2.2, 7.5)` + arm-balance ratio `0.24..0.46` across `22°..150°`) and Mode 3 of `_build_stream_beziers_2d()` (`h0 = u - (1 - k_arc) * min(u, v)`) to eliminate exit curvature whip while preserving concentric multi-lane turns.
* **Cross-Stream Untangling:** Added `_untangle_shared_endpoint_curves()` with `>= 0.42` handle floor and stream-uniform handle scaling to eliminate interior crossings between merging or diverging curves without hooking sharply at mouths.

---

## 2. Routing & Conflict Contracts Ready for Phase 5
* **Segment Body:** Traverse `RoadSegment.lut` over `[t_cut_start, t_cut_end]` (`FORWARD`: ascending `t`, `BACKWARD`: descending `t`).
* **Junction Traversal:** Follow `JunctionNode.active_lane_connections` cubic Beziers (`p0..p3`) keyed by `"from_port|from_lane|to_port|to_lane"`.
* **Reservation Queries:** Query `node.get_first_blocked_conflict(conn_key, reserved_conns)` at dynamic braking lookahead `d_approach` and claim hard reservation at `d_commit` (after exit-lane spillback check), with optional `priority_role` tie-breaking and future per-`conflict_id` release past `my_s_exit`.

---

## 3. Carry-Forward Watchlist for Phase 5
1. Bridge `CONTINUATION` nodes by **world-space lane position/direction**, not raw `lane_index`.
2. Respect `FORWARD` vs `BACKWARD` `t`-traversal and `port.is_start` sign conventions.
3. Account for minor `s` drift between `ConflictDetector`'s 16-sample lengths and 64-step `ArcLengthLUT`s.
4. Clamp `d_approach` / `d_commit` cleanly on short segments (`< 12m`) to prevent deadlocks.
5. Keep live traffic & reservation state decoupled from `RoadGraph.to_snapshot()` and invalidate/revalidate on graph edits or Undo/Redo.
6. Gracefully skip/handle orphan lanes and dead-end `ENDPOINT` nodes in pathfinding.
