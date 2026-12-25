# Technical Specifications, Requirements & Project Structure — interchange3

## 1. Core Vision
- Offline 3D road, junction, and interchange puzzle game combining **Poly Bridge** level challenges, **Cities: Skylines 2** road/junction/Move-It manipulation, and **Highways and Co.** tactile lane-dragging & offset ergonomics.
- Built-in **Level Editor** used both for authoring puzzle levels and reproducing edge cases during development/debugging.

## 2. Coordinate & Engineering Rules
- **Phase 1–5 (2D-First):** Ground plane is `Y = 0.0` (debug visuals at `Y = 0.01–0.13`), horizontal plane is `(X, Z)`. Vertical elevation (`Y`, grades, bridges) and 3D extruded meshes are deferred until flat topology, offset junctions, lane routing, and traffic simulation work cleanly.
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
   - Precomputed `ConflictDetector` tables storing canonical `CROSSING`/`MERGE`/`DIVERGE` records and per-connector distance-sorted reservation lookup lists ready for Phase 5 traffic agents.
6. **Editing & Manipulation Tools:** Edge lane-dragging (`LANE_DRAG`, opposite-edge locked), Upgrade/Downgrade (`UPGRADE`), Reverse/Flip (`FLIP`), Bulldoze (`DEMOLISH`), Connector Editor (`CONNECTOR`), live ghost junction + split preview (`is_preview_graph` fast path), and Snapshot Undo/Redo (`Ctrl+Z` / `Ctrl+Shift+Z` / `Ctrl+Y`). Move-It remains for Phase 6+.
7. **Custom Human Algorithms:**
   - Default lane-connector assignment algorithm: **Implemented (`LaneConnectorAlgo`)**.
   - Individual vehicle movement/behavior & reservation algorithm: **Active Phase 5 target** (modular hook operating in 1D arc-length `s` space using `RoadSegment.lut`, `active_lane_connections`, and `connector_conflicts`).

## 4. Repository Layout
- `docs/`: Single-source-of-truth specs, architecture, workflow, debug playbook, decision/algorithm/placeholder log, `PHASE3_COMPLETION.md`, and `PHASE4_COMPLETION.md`.
- `src/core/math/`: `bezier4.gd`, `bezier_placement.gd`, `arc_length_lut.gd`, `geom2d.gd`.
- `src/core/roads/`: `lane_def.gd`, `road_type.gd`, `road_segment.gd`, `road_graph.gd`, `road_edit_ops.gd`.
- `src/core/snapping/`: `snap_result.gd`, `snap_config.gd`, `snap_resolver.gd`.
- `src/core/junctions/`: `connection_port.gd`, `junction_node.gd`, `junction_solver.gd`.
- `src/core/routing/`: `lane_connector_algo.gd`, `conflict_detector.gd`.
- `src/core/traffic/`: Planned for Phase 5 (lane-level route graph, A* pathfinder, junction reservation manager, vehicle agent physics/IDM, spawners/sinks).
- `src/core/levels/`: Planned for Phase 6+ (level schema, budget/flow goals, win/fail evaluator).
- `src/engine/`: `debug/` (`orbit_camera.gd`, sandboxes), `tools/`, `editor/`.
- `src/tests/`: Automated/scripted verification tests.
