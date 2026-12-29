# Technical Specifications, Requirements & Project Structure — interchange3

## 1. Core Vision
- Offline 3D road, junction, and interchange puzzle game combining **Poly Bridge** level challenges, **Cities: Skylines 2** road/junction/Move-It manipulation, and **Highways and Co.** tactile lane-dragging & offset ergonomics.
- Built-in **Level Editor** used both for authoring puzzle levels and reproducing edge cases during development/debugging.

## 2. Coordinate & Engineering Rules
- **Phase 1–6 (2D-First):** Ground plane is `Y = 0.0` (debug/overlay visuals at `Y = 0.01–0.142`, plus roadside traffic-light posts up to `Y = 2.82`), horizontal plane is `(X, Z)`. Vertical elevation (`Y`, grades, bridges) and full 3D extruded road meshes remain deferred until flat topology, offset junctions, lane routing, traffic simulation, and junction controls are complete.
- **Godot 4.8 Strict GDScript Typing:** Always write explicit types (`var x: float = ...`, `var hit: Dictionary = ...`) rather than untyped `:=` on function calls, dictionary `.get()`, or math builtins like `round()`/`clamp()`.
- **Core / Engine Split:** `src/core/` houses pure `RefCounted` math, graph, snapping, junction, routing, traffic, and future level logic. `src/engine/` houses Godot `Node3D` scenes, camera, HUD trays, input tools, 3D mesh builders, and debug renderers. *(Current repo note: `traffic_renderer.gd`, `junction_control_overlay.gd`, and `segment_rules_overlay.gd` are `Node3D` presentation overlays currently located under `src/core/traffic/`.)*

## 3. Feature Specifications
1. **Road Types:** Arbitrary left-to-right lane sequences (`F` = Forward `p0->p3`, `B` = Backward `p3->p0`), supporting 1-lane one-way (`F`), symmetric/asymmetric multilane (`FFFFBBB`), irregular patterns (`BF`, `FFBF`), and custom `Array[LaneDef]` building.
2. **4-Point Cubic Bezier Placement:** Three progressive multi-click modes:
   - `STRAIGHT` (2 clicks: Start -> End)
   - `CURVE` (3 clicks: Start -> Bend -> End; straight preview before click 2)
   - `S_CURVE` (4 clicks: Start -> Bend1 -> Bend2 -> End; straight preview before click 2, simple curve before click 3, S-curve before click 4)
   - Right-click steps back one point on curves/S-curves (cancels when 1 point remains or in Straight mode), paired with OS double-click and `250ms` rapid-click guards.
3. **Local-Relative Snapping Hierarchy & Mid-Segment Splitting:** Strict snap priority `NODE > LANE > SEGMENT > ANGLE+GUIDELINE > ANGLE / GUIDELINE > FREE`, with synced `All` + individual toggles in a minimizable HUD tray. Zero global-axis fallback; snapping is strictly relative to nearby road geometry, the first-point guideline (click 2 only), or previous draft leg (clicks 3 & 4). Angle and guideline snapping coexist via 2D ray-ray intersection. On `LANE` snaps in the sandbox, parity-aware refinement adds `LANE_FLUSH_L`, `LANE_FLUSH_R`, `LANE_ALIGN`, and `LANE_CENTER` slots with an alignment bracket. Endpoint attachment follows `NODE > PATCH/ENDPOINT > SNAP_SPLIT > BODY_SPLIT > NEW_NODE`, supporting exact De Casteljau mid-segment splitting even with snaps disabled.
4. **Offset Connections & Lane-Envelope Junctions:** Decoupled `JunctionNode` (`boundary_poly`, `boundary_polys`, `all_lane_connections`, `default_lane_connections`, `active_lane_connections`, `manual_overrides`, `lane_conflicts`, `connector_conflicts`, `connector_lengths`, plus Phase 6 control config), `ConnectionPort` (explicit lateral offset, cutback state, tangent, and `lane_anchors`), and `RoadSegment` (`t_cut_start`, `t_cut_end`, `allow_lane_changes`, arc-length LUT). Features world-space localized lane-profile matching, origin-invariant cutbacks, inner-curb acute gore clearance, minimum-radius (`R_min = 5.0m`) arm-balanced turning setbacks, short-arm circular-arc lane Beziers, cross-stream shared-endpoint curve untangling, `JOIN_ROUND` + flush mouth-clipped Lane-Envelope polygon union, and curb/convex-hull fallbacks.
5. **Lane Routing, Live Connector Editor & Conflict/Reservation Tables:**
   - Custom default lane-connector assignment (`LaneConnectorAlgo`) with sharp-turn blocking (`-2`) and orphan-lane detection/autofill.
   - Stateless diff persistence (`manual_overrides: Dictionary`) so manual edits survive unrelated road changes, Undo/Redo, and auto-prune invalid or default-matching entries.
   - Interactive single-junction Lane Connector Editor (`CONNECTOR` / `C` tool) with click-to-connect Entry/Exit nodes, direct ribbon toggling, hover isolation, Allow U-Turns toggle, Reset/Autofill controls, and live conflict/reservation-block inspection.
   - Precomputed `ConflictDetector` tables storing canonical `CROSSING`/`MERGE`/`DIVERGE` records and per-connector distance-sorted reservation lookup lists consumed directly by Phase 5 traffic agents.
6. **1D Arc-Length Traffic Simulation & Junction Reservations (Phase 5 Complete):**
   - Pure `RefCounted` simulation (`TrafficSimulation`) completely decoupled from `RoadGraph.to_snapshot()` and scene nodes, sustaining 120–200+ simultaneous vehicles well under the `16.6ms` frame budget via dense per-track occupancy arrays and per-tick/per-rebuild caches.
   - Lane-level `RouteGraph` + `RoutePathfinder` (A* across segments, world-space bridged `CONTINUATION` nodes, and `JUNCTION_CONNECTOR` arcs).
   - Direct-lane round-robin spawning (`max_spawn_lane_change_offset = 0`, clean deferral when entrances are full), non-destructive live road-edit recovery (`rebuild_from_graph()`), curvature-aware car-following (`VehicleDriver`), cubic-Bezier smooth lane changing with rigorous swept-corridor entry checks, full-duration (`85%`) dual-lane occupancy, asymmetric cooldowns, eligible-lane-only polite overtaking, and midpoint-cleared zipper merges.
   - Two-Stage Dynamic Lookahead Junction Reservations (`JunctionReservationManager`) with per-conflict-point locks, early rear-bumper release, active-stream platooning, mixed-destination queue follow-through, exit-lane spillback checks with open sibling exit switching, and progressive queue-head-only anti-deadlock recovery.
7. **Signs, Regular Traffic Lights, Rules & Opt-In U-Turns (Phase 6A, 6B, 6C & 6D-UTurns Complete):**
   - **Signs (6A):** Per-port `SignType` (`NONE`, `YIELD`, `STOP`) persisted on `JunctionNode.port_signs` with centered single-layer road-leg badges (`JunctionControlOverlay`). Conflict-free connectors ignore port `STOP`/`YIELD` signs (`get_effective_sign()` returns `NONE`). Conflicting `STOP` approaches require a full halt dwell (`is_stop_dwelling`); All-Way `STOP` arbitrates strictly FIFO.
   - **Regular Lights (6B):** Phase-based traffic lights (`lights_enabled`, `signal_cycle_offset`, `always_green_conns`, `signal_phases` with editable phase names, `start_buffer`, and `phase_duration`) driven by `TrafficSignalController` using **instant-RED + dilemma grace** (no `YELLOW` state). `Always Green` connectors stay `GREEN` through `START_BUFFER`. Includes `Cycle Entries` / `Cycle Exits` presets, `Free -> Always Green`, unassigned-connector warnings, Undo/Redo snapshot support, and topology-signature auto-reset (`control_topology_sig`). Legal signal waits (`is_signal_held`) and `STOP` dwells suppress `stuck_timer`, `STUCK` display, and deadlock recovery.
   - **Keep-Clear Override & No-Lane-Change Rules (6C):**
	 - `JunctionNode.allow_enter_blocked` (toggled in `SIGNALS` / `T`) bypasses exit-lane spillback rejection after still checking for an open sibling exit connector; `_try_deadlock_recovery()` Case 3 enforces leader-gap clearance so queued vehicles inside the box never telescope.
	 - `RoadSegment.allow_lane_changes` (toggled via `RULES` / `G` and `SegmentRulesOverlay`) suppresses lateral links in `RouteGraph`, persists across `split_segment_at_t()` and snapshots, and renders solid white lane dividers.
   - **Opt-In U-Turns (6D Part 1):**
	 - `JunctionNode.allow_u_turns: bool = false` (serialized in `to_dict()` / `from_dict()`, mirrored in both `SIGNALS` / `T` and `CONNECTOR` / `C` panels) enables same-port U-turn connectors (`is_u_turn = true`) on multi-leg (`n_legs >= 2`) nodes with two-way legs; `ENDPOINT` nodes coerce `allow_u_turns = false` and one-way legs are skipped.
	 - Innermost lane pairs activate by default (`is_default_u_turn = true`); outer-lane U-turns on multi-lane legs appear as optional inactive connectors toggleable individually in Connector Editor.
	 - 2-leg collinear nodes stay classified as `TRANSITION` while `allow_u_turns == true` (even if individual U-turn curves are manually deactivated); `control_topology_sig` excludes `is_u_turn` connectors so toggling U-turns preserves custom signal plans while pruning removed U-turn keys when turned off.
	 - Vehicles traverse U-turns whenever needed to reach a distinct destination endpoint (spawner intentionally excludes `origin == destination` loops).
8. **Editing & Manipulation Tools:** Edge lane-dragging (`LANE_DRAG` / `L`, opposite-edge locked), Upgrade/Downgrade (`UPGRADE` / `U`), Reverse/Flip (`FLIP` / `V`), Bulldoze (`DEMOLISH` / `X`), Connector Editor (`CONNECTOR` / `C`), Signs & Signals (`SIGNALS` / `T` + Junction Control Tray), Segment Rules (`RULES` / `G` + `SegmentRulesOverlay`), Traffic Sim controls (Play/Pause, Reset, Clear, Speed Multiplier, Spawn Rate, Spawn Limit, Debug), live ghost junction + split preview (`is_preview_graph` fast path), and Snapshot Undo/Redo (`Ctrl+Z` / `Ctrl+Shift+Z` / `Ctrl+Y`). Move-It remains for Phase 7+.
9. **Remaining Phase 6 Subphases (Before Phase 7):**
   - **6D Part 2 — Variable Speed Limits:** `RoadSegment.speed_limit_mps` (30–110 kph presets, `SegmentRulesOverlay` control) + raised `TrafficConfig.max_speed` ceiling + dynamic multi-track braking/reservation/signal lookaheads scaled by $v^2 / (2 a_{\text{comfort}})$.
   - **6E — Light vs. Heavy Vehicle Classes:** Constant per-class specs (`LIGHT` / `HEAVY`), ~1.8× heavy merge lengths, truck-safe spawn/short-ramp clearance, and dual `MultiMeshInstance3D` rendering.
10. **Custom Human Algorithms:**
	- Default lane-connector assignment algorithm: **Implemented (`LaneConnectorAlgo`)**.
	- Independent per-vehicle driving, swept-corridor lane changing, and reservation behavior: **Implemented (`VehicleDriver`, `TrafficSimulation`, `JunctionReservationManager`)**.

## 4. Repository Layout
- `docs/`: Single-source-of-truth specs, architecture, workflow, debug playbook, decision/algorithm log, `PHASE3_COMPLETION.md`, `PHASE4_COMPLETION.md`, and `PHASE5_COMPLETION.md`.
- `src/core/math/`: `bezier4.gd`, `bezier_placement.gd`, `arc_length_lut.gd`, `geom2d.gd`.
- `src/core/roads/`: `lane_def.gd`, `road_type.gd`, `road_segment.gd`, `road_graph.gd`, `road_edit_ops.gd`.
- `src/core/snapping/`: `snap_result.gd`, `snap_config.gd`, `snap_resolver.gd`.
- `src/core/junctions/`: `connection_port.gd`, `junction_node.gd`, `junction_solver.gd`.
- `src/core/routing/`: `lane_connector_algo.gd`, `conflict_detector.gd`.
- `src/core/traffic/`: `traffic_config.gd`, `lane_track.gd`, `route_graph.gd`, `route_pathfinder.gd`, `vehicle_agent.gd`, `vehicle_driver.gd`, `traffic_spawner.gd`, `junction_reservation_manager.gd`, `traffic_signal_controller.gd`, `traffic_simulation.gd`, plus `Node3D` overlays `traffic_renderer.gd`, `junction_control_overlay.gd`, and `segment_rules_overlay.gd`.
- `src/core/levels/`: Planned for Phase 7+ (level schema, fixed-quota OD spawners, budget/flow goals, win/fail evaluator).
- `src/engine/debug/`: `orbit_camera.gd/.tscn`, `debug_sandbox.gd/.tscn`, `road_placement_test.gd/.tscn`, `snap_placement_sandbox.gd/.tscn`.
- `src/tests/`: Automated headless verification scripts (`test_phase5a_routing.gd`, `test_phase5b_simulation.gd`, `test_phase5c_reservations.gd`, `test_phase6_signals.gd`, `test_phase6c_controls.gd`, plus planned `test_phase6d_*` and `test_phase6e_*`).
