# Technical Specifications, Requirements & Project Structure — interchange3

## 1. Core Vision
- Offline 3D road, junction, and interchange puzzle game combining **Poly Bridge** level challenges, **Cities: Skylines 2** road/junction/Move-It manipulation, and **Highways and Co.** tactile lane-dragging & offset ergonomics.
- Built-in **Level Editor** used both for authoring puzzle levels and reproducing edge cases during development/debugging.

## 2. Coordinate & Engineering Rules
- **Phase 1–6 (2D-First):** Ground plane is `Y = 0.0` (debug visuals at `Y = 0.01–0.13`), horizontal plane is `(X, Z)`. Vertical elevation (`Y`, grades, bridges) and 3D extruded meshes remain deferred until flat topology, offset junctions, lane routing, traffic simulation, and junction signal controls work cleanly.
- **Godot 4.8 Strict GDScript Typing:** Always write explicit types (`var x: float = ...`, `var hit: Dictionary = ...`) rather than untyped `:=` on function calls, dictionary `.get()`, or math builtins like `round()`/`clamp()`.
- **Core / Engine Split:** `src/core/` contains pure `RefCounted` math, graph, snapping, junction, routing, traffic, and level logic. `src/engine/` contains Godot `Node3D` scenes, camera, HUD trays, input tools, 3D mesh builders, and debug renderers.

## 3. Feature Specifications
1. **Road Types:** Arbitrary left-to-right lane sequences (`F` = Forward `p0->p3`, `B` = Backward `p3->p0`), supporting 1-lane one-way (`F`), symmetric/asymmetric multilane (`FFFFBBB`), irregular patterns (`BF`, `FFBF`), and custom `Array[LaneDef]` building.
2. **4-Point Cubic Bezier Placement:** Three progressive multi-click modes:
   - `STRAIGHT` (2 clicks: Start -> End)
   - `CURVE` (3 clicks: Start -> Bend -> End; straight preview before click 2)
   - `S_CURVE` (4 clicks: Start -> Bend1 -> Bend2 -> End; straight preview before click 2, simple curve before click 3, S-curve before click 4)
   - Right-click steps back one point on curves/S-curves (cancels when 1 point remains or in Straight mode), paired with OS double-click and `250ms` rapid-click guards.
3. **Local-Relative Snapping Hierarchy & Mid-Segment Splitting:** Strict snap priority `NODE > LANE > SEGMENT > ANGLE+GUIDELINE > ANGLE / GUIDELINE > FREE`, with synced `All` + individual toggles in a minimizable HUD tray. Zero global-axis fallback; snapping is strictly relative to nearby road geometry, the first-point guideline (click 2 only), or previous draft leg (clicks 3 & 4). Angle and guideline snapping coexist via 2D ray-ray intersection. On `LANE` snaps in the sandbox, parity-aware refinement adds `LANE_FLUSH_L`, `LANE_FLUSH_R`, `LANE_ALIGN`, and `LANE_CENTER` slots with an alignment bracket. Endpoint attachment follows `NODE > PATCH/ENDPOINT > SNAP_SPLIT > BODY_SPLIT > NEW_NODE`, supporting exact De Casteljau mid-segment splitting even with snaps disabled.
4. **Offset Connections & Lane-Envelope Junctions:** Decoupled `JunctionNode` (`boundary_poly`, `boundary_polys`, `all_lane_connections`, `default_lane_connections`, `active_lane_connections`, `manual_overrides`, `lane_conflicts`, `connector_conflicts`, `connector_lengths`), `ConnectionPort` (explicit lateral offset, cutback state, tangent, and `lane_anchors`), and `RoadSegment` (`t_cut_start`, `t_cut_end`, arc-length LUT). Features world-space localized lane-profile matching, origin-invariant cutbacks, inner-curb acute gore clearance, minimum-radius (`R_min = 5.0m`) arm-balanced turning setbacks, short-arm circular-arc lane Beziers, cross-stream shared-endpoint curve untangling, `JOIN_ROUND` + flush mouth-clipped Lane-Envelope polygon union, and curb/convex-hull fallbacks.
5. **Lane Routing, Live Connector Editor & Conflict/Reservation Tables:**
   - Custom default lane-connector assignment (`LaneConnectorAlgo`) with sharp-turn blocking (`-2`) and orphan-lane detection/autofill.
   - Stateless diff persistence (`manual_overrides: Dictionary`) so manual edits survive unrelated road changes, Undo/Redo, and auto-prune invalid or default-matching entries.
   - Interactive single-junction Lane Connector Editor (`CONNECTOR` / `C` tool) with click-to-connect Entry/Exit nodes, direct ribbon toggling, hover isolation, Reset/Autofill controls, and live conflict/reservation-block inspection.
   - Precomputed `ConflictDetector` tables storing canonical `CROSSING`/`MERGE`/`DIVERGE` records and per-connector distance-sorted reservation lookup lists consumed directly by Phase 5 traffic agents.
6. **1D Arc-Length Traffic Simulation & Junction Reservations (Phase 5 Complete):**
   - Pure `RefCounted` simulation (`TrafficSimulation`) completely decoupled from `RoadGraph.to_snapshot()` and scene nodes, sustaining 120–200+ simultaneous vehicles well under the `16.6ms` frame budget via dense per-track occupancy arrays and per-tick/per-rebuild caches.
   - Lane-level `RouteGraph` + `RoutePathfinder` (A* across segments, world-space bridged `CONTINUATION` nodes, and `JUNCTION_CONNECTOR` arcs).
   - Direct-lane round-robin spawning (`max_spawn_lane_change_offset = 0`, clean deferral when entrances are full), non-destructive live road-edit recovery (`rebuild_from_graph()`), curvature-aware car-following (`VehicleDriver`), cubic-Bezier smooth lane changing with rigorous swept-corridor entry checks, full-duration (`85%`) dual-lane occupancy, asymmetric cooldowns, eligible-lane-only polite overtaking, and midpoint-cleared zipper merges.
   - Two-Stage Dynamic Lookahead Junction Reservations (`JunctionReservationManager`) with per-conflict-point locks, early rear-bumper release, active-stream platooning, mixed-destination queue follow-through, exit-lane spillback checks with open sibling exit switching, and progressive queue-head-only anti-deadlock recovery.
7. **Traffic Signals & Junction Controls (Active Phase 6 Target):**
   - Per-junction control modes (`UNSIGNALIZED`, `PRIORITY_SIGNS` [Stop/Yield], `TRAFFIC_LIGHT` with configurable phase groups, `GREEN`/`YELLOW`/`RED` + All-Red clearance, and protected vs. permissive turns), built cleanly on top of Phase 5C's `JunctionReservationManager` and interactive editor UI.
8. **Editing & Manipulation Tools:** Edge lane-dragging (`LANE_DRAG`, opposite-edge locked), Upgrade/Downgrade (`UPGRADE`), Reverse/Flip (`FLIP`), Bulldoze (`DEMOLISH`), Connector Editor (`CONNECTOR`), Traffic Sim controls (Play/Pause, Reset, Speed Multiplier), live ghost junction + split preview (`is_preview_graph` fast path), and Snapshot Undo/Redo (`Ctrl+Z` / `Ctrl+Shift+Z` / `Ctrl+Y`). Move-It remains for Phase 7+.
9. **Custom Human Algorithms:**
   - Default lane-connector assignment algorithm: **Implemented (`LaneConnectorAlgo`)**.
   - Independent per-vehicle driving, swept-corridor lane changing, and reservation behavior: **Implemented (`VehicleDriver`, `TrafficSimulation`, `JunctionReservationManager`)**.

## 4. Repository Layout
- `docs/`: Single-source-of-truth specs, architecture, workflow, debug playbook, decision/algorithm/placeholder log, `PHASE3_COMPLETION.md`, `PHASE4_COMPLETION.md`, and `PHASE5_COMPLETION.md`.
- `src/core/math/`: `bezier4.gd`, `bezier_placement.gd`, `arc_length_lut.gd`, `geom2d.gd`.
- `src/core/roads/`: `lane_def.gd`, `road_type.gd`, `road_segment.gd`, `road_graph.gd`, `road_edit_ops.gd`.
- `src/core/snapping/`: `snap_result.gd`, `snap_config.gd`, `snap_resolver.gd`.
- `src/core/junctions/`: `connection_port.gd`, `junction_node.gd`, `junction_solver.gd`.
- `src/core/routing/`: `lane_connector_algo.gd`, `conflict_detector.gd`.
- `src/core/traffic/`: `traffic_config.gd`, `lane_track.gd`, `route_graph.gd`, `route_pathfinder.gd`, `vehicle_agent.gd`, `vehicle_driver.gd`, `traffic_spawner.gd`, `junction_reservation_manager.gd`, `traffic_simulation.gd` (+ Phase 6 signal/control modules).
- `src/core/levels/`: Planned for Phase 7+ (level schema, fixed-quota OD spawners, budget/flow goals, win/fail evaluator).
- `src/engine/`: `debug/` (`orbit_camera.gd`, `snap_placement_sandbox.gd`, sandboxes), `traffic/` (vehicle renderer & overlays), `tools/`, `editor/`.
- `src/tests/`: Automated headless verification scripts (`test_phase5b_simulation.gd`, `test_phase5c_reservations.gd`, plus future Phase 6 signal tests).
