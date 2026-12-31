# interchange3 — AI Context & Codebase Handoff

> **Purpose:** Fast context restoration for an AI assistant entering or resuming a long development thread. This document is a navigation map and architectural briefing, not a replacement for reading current source code before editing it.
>
> **Last updated:** **2026-12-31** (Phase 6D + Map Save/Load JSON (`NetworkSerializer`), Reusable Junction Presets (`JunctionPreset`) with compound parity, **Milestone A (Non-Destructive Continuation Spill-Over)**, **Milestone B (Deterministic 3-Node Compound Junctions + Host Redirection)**, and **`clone_for_preview()` / Step 4C Live-Preview FPS Optimization** complete; **all 8 headless test suites passing**. Immediate next focus: **Phase 7A — Road Medians/Curbs + Build Restrictions (`PlacementValidator`)**.)

---

## 0. Fast context reload (read this first)

### Project identity and intent

`interchange3` is a Godot 4.8 / GDScript project for an offline 3D road, junction and interchange puzzle/editor game. Its design combines road-network construction, Cities: Skylines-style lane-level junction manipulation, and a traffic simulation. It is currently **2D-first in its engineering model**: road geometry is evaluated in the horizontal XZ plane, with the ground at approximately `Y = 0.05`. Full elevation (elevated/sunken roads, no tunnels) and procedural 3D road meshes arrive together in **Phase 8A**, followed by **MoveIt** (8B) and **Levels** (9).

### Architectural split

- `RoadGraph` is the **canonical editable road network**: junction nodes, connection ports, road segments, graph edits, serialization, Undo/Redo, and lightweight preview cloning (`clone_for_preview()`).
- `JunctionSolver` runs region-based solving (`solve_junction()` → `expand_region()` → `solve_region()`) to derive junction classification, continuation spillover chains, deterministic 3-node compound clusters, port frames/lane anchors, cutbacks, lane-connection geometry (including opt-in same-port U-turns), asphalt envelope polygons, default/custom routing state, and conflict tables.
- `RouteGraph` is a **derived traffic-network compilation** of `RoadGraph`. It converts each visible directed road lane and active junction connector (including compound hosts; skipping swallowed segments/nodes and compound secondaries) into a 1D `LaneTrack`.
- `RoutePathfinder` finds lane-level routes across `RouteGraph`.
- `TrafficSimulation` owns runtime vehicles and orchestrates movement, lane changes, spawning, junction reservations, signals and deadlock recovery. Runtime traffic is intentionally **not stored in `RoadGraph` snapshots**.
- `src/engine/debug/snap_placement_sandbox.gd` is the main integrated interactive testbed. It handles editor input and visuals, and delegates specialized junction controls and segment rules to overlay nodes.

### Critical data contracts

1. A road segment is a cubic Bezier `p0..p3`, connected at its ends by `ConnectionPort` objects. It has a `RoadType` containing ordered `LaneDef`s, `allow_lane_changes: bool`, `speed_limit_kmh: int` (`0` = default), and derived `is_swallowed_by_junction: bool` / `swallowed_by_node_id: String`.
2. `LaneDef.Direction.FORWARD` travels from `p0` to `p3`; `BACKWARD` travels from `p3` to `p0`. Lateral offsets are defined relative to the segment's `p0 -> p3` direction.
3. A `ConnectionPort` belongs to one `JunctionNode` and one `RoadSegment`. A port's `is_start` determines which segment endpoint and tangent sign are used.
4. Canonical lane-connector identity is `"from_port_id|from_lane|to_port_id|to_lane"`. Do not invent a different key encoding in new routing, conflicts, signals or reservations code.
5. `JunctionNode.all_lane_connections` is the fixed geometry pool. `default_lane_connections` is the solver's default active subset. `active_lane_connections` is the actual routable subset after `manual_overrides` are applied.
6. Junction asphalt geometry is built from the full possible lane-connection pool, not only currently active connectors. Connector-editor toggles therefore should not reshape the asphalt envelope.
7. Conflict data is precomputed by `ConflictDetector` into `JunctionNode.lane_conflicts`, `connector_conflicts`, and `connector_lengths`. Runtime reservation code consumes those tables rather than redoing curve intersections every tick.
8. `RouteGraph` uses dense integer track IDs. Never assume a track ID survives `RouteGraph.rebuild()`; vehicle recovery uses semantic locations (`segment_id + lane_index` or `conn_key`) to remap vehicles.
9. `TrafficSimulation` runtime state (vehicles, occupancy, reservation locks, signal clocks, spawn caches) is decoupled from graph snapshots. Rebuild the simulation after graph mutation/Load/Undo/Redo using `rebuild_from_graph()`.
10. Keep the pure/core logic vs scene/UI split in mind, noting the folder-layout exception: `traffic_renderer.gd`, `junction_control_overlay.gd`, and `segment_rules_overlay.gd` are `Node3D` presentation overlays currently living under `src/core/traffic/` (slated to move to `src/engine/` in Phase 7C).
11. **Spillover & Compound Junction Contract (Milestones A & B):** Always inspect external junction legs using **`node.get_effective_port_ids()`** (never raw `node.port_ids` in presets, autofill, or user-facing logic). Compounds are strictly capped at **3 nodes**, deterministic and build-order-invariant, non-destructive (underlying nodes/segments persist with derived flags only), and UI selection redirects to `compound_host_id` if an edited node is absorbed.
12. **Live Preview Contract:** Preview graphs are created via `RoadGraph.clone_for_preview()` (`is_preview_graph = true`) with `defer_junction_solve = true` batching splits/adds into one `solve_dirty_junctions()`. During `is_preview_graph`, `JunctionSolver` skips Steps 4A/4B (`_build_all_lane_connections` + Clipper unions) and builds the fast Step 4C curb-fillet polygon.

### Current implementation status & locked roadmap

- **Implemented & Verified (all 8 headless test suites passing):** road graph & edits; cubic Bezier placement; continuous length-adaptive polyline snapping; mid-segment split; lane-envelope junction solving; non-destructive continuation spillover (Milestone A); deterministic 3-node compound junctions with host re-election & UI redirection (Milestone B); `clone_for_preview()` fast live preview; default lane routing (S-curve `< 30°` endpoint-tangent blocking); manual connector overrides; conflict detection; lane-level RouteGraph/A* (early spacious-segment merges); direct-lane traffic spawning; smooth lane changes; junction reservations; yield/stop signs (6A); regular traffic lights (6B); segment no-lane-change & junction keep-clear (6C); opt-in U-turns & variable per-road speed limits `30..130 km/h` (6D); versioned JSON Map Save/Load (`user://saves/`), Reusable Junction Presets (`user://presets/`) fully interchangeable between pure and fused compounds with live Rotate/Flip & single-step Undo, and global text-input focus protection.
- **Locked Execution Order:**
  1. **Phase 7A (Immediate Next):** Road Medians/Curbs (non-drivable dummy lanes) + Build Restrictions (`PlacementValidator`).
  2. **Phase 7B:** Smart Traffic Lights (`signal_is_smart`) + Congestion-Aware Routing (% slider) + Light/Heavy Vehicle Classes.
  3. **Phase 7C:** Roundabouts & Cul-de-sacs + Sandbox/Overlay Modularization.
  4. **Phase 8A:** Procedural 3D Meshes + Elevated & Sunken Roads (no tunnels).
  5. **Phase 8B:** MoveIt Tool (nodes XZ+Y, Bezier handles, custom junction setbacks).
  6. **Phase 9:** Levels, Demand Waves, Economy/Budgets & Progression (`src/core/levels/`).

### Main files to open first when resuming work

| Task | Open these first |
|---|---|
| **Phase 7A: Medians/Curbs & Build Restrictions (Next)** | `src/core/roads/lane_def.gd`, `road_type.gd`, `road_segment.gd`, `road_edit_ops.gd`, `road_graph.gd`, `src/core/junctions/junction_solver.gd`, `src/core/routing/lane_connector_algo.gd`, `src/core/traffic/route_graph.gd`, `src/core/persistence/junction_preset.gd`, `src/engine/debug/snap_placement_sandbox.gd` |
| Spillover / Compound Junctions / Live Preview | `src/core/junctions/junction_solver.gd`, `junction_node.gd`, `connection_port.gd`, `src/core/roads/road_graph.gd`, `src/engine/debug/snap_placement_sandbox.gd`, `test_milestone_a_spillover.gd`, `test_milestone_b_compound.gd` |
| Save / Load & Junction Presets | `src/core/persistence/network_serializer.gd`, `src/core/persistence/junction_preset.gd`, `junction_control_overlay.gd`, `snap_placement_sandbox.gd`, `test_save_load_presets.gd` |
| Lane connector defaults / manual routing | `src/core/routing/lane_connector_algo.gd`, `junction_solver.gd`, `junction_node.gd` |
| Conflict / reservation bug | `src/core/routing/conflict_detector.gd`, `src/core/traffic/junction_reservation_manager.gd`, `traffic_simulation.gd` |
| Vehicle pathfinding | `route_graph.gd`, `route_pathfinder.gd`, `lane_track.gd` |
| Vehicle movement / lane changes / speed limits | `traffic_simulation.gd`, `vehicle_agent.gd`, `vehicle_driver.gd`, `traffic_config.gd`, `lane_track.gd` |
| Signals / signs / keep-clear / U-turn toggle | `junction_node.gd`, `traffic_signal_controller.gd`, `junction_reservation_manager.gd`, `junction_control_overlay.gd`, `test_phase6_signals.gd`, `test_phase6c_controls.gd` |
| No-lane-change / segment rules / speed limits | `road_segment.gd`, `route_graph.gd`, `segment_rules_overlay.gd`, `test_phase6c_controls.gd` |
| Editor input / camera / snapping / connector panel | `snap_placement_sandbox.gd`, `orbit_camera.gd`, `snap_resolver.gd`, `snap_config.gd`, `snap_result.gd` |

---

## 1. Repository tree

```text
interchange3/
├── project.godot
├── icon.svg
├── docs/
│   ├── 01_specs_and_structure.md
│   ├── 02_architecture_and_api.md
│   ├── 03_workflow_and_paths.md
│   ├── 04_debug_playbook.md
│   ├── 05_decisions_and_algorithms.md
│   ├── PHASE3_COMPLETION.md
│   ├── PHASE4_COMPLETION.md
│   └── PHASE5_COMPLETION.md
└── src/
    ├── core/
    │   ├── math/
    │   │   ├── arc_length_lut.gd
    │   │   ├── bezier4.gd
    │   │   ├── bezier_placement.gd
    │   │   └── geom2d.gd
    │   ├── roads/
    │   │   ├── lane_def.gd
    │   │   ├── road_type.gd
    │   │   ├── road_segment.gd
    │   │   ├── road_graph.gd
    │   │   └── road_edit_ops.gd
    │   ├── snapping/
    │   │   ├── snap_result.gd
    │   │   ├── snap_config.gd
    │   │   └── snap_resolver.gd
    │   ├── junctions/
    │   │   ├── connection_port.gd
    │   │   ├── junction_node.gd
    │   │   └── junction_solver.gd
    │   ├── routing/
    │   │   ├── lane_connector_algo.gd
    │   │   └── conflict_detector.gd
    │   ├── persistence/
    │   │   ├── network_serializer.gd
    │   │   └── junction_preset.gd
    │   └── traffic/
    │       ├── traffic_config.gd
    │       ├── lane_track.gd
    │       ├── route_graph.gd
    │       ├── route_pathfinder.gd
    │       ├── vehicle_agent.gd
    │       ├── vehicle_driver.gd
    │       ├── traffic_spawner.gd
    │       ├── junction_reservation_manager.gd
    │       ├── traffic_signal_controller.gd
    │       ├── traffic_simulation.gd
    │       ├── traffic_renderer.gd
    │       ├── junction_control_overlay.gd
    │       └── segment_rules_overlay.gd
    ├── engine/
    │   └── debug/
    │       ├── debug_sandbox.gd / .tscn
    │       ├── orbit_camera.gd / .tscn
    │       ├── road_placement_test.gd / .tscn
    │       └── snap_placement_sandbox.gd / .tscn
    └── tests/
        ├── test_save_load_presets.gd
        ├── test_phase5a_routing.gd
        ├── test_phase5b_simulation.gd
        ├── test_phase5c_reservations.gd
        ├── test_phase6_signals.gd
        ├── test_phase6c_controls.gd
        ├── test_milestone_a_spillover.gd
        └── test_milestone_b_compound.gd
```

`.gd.uid` sidecars sit adjacent to scripts as Godot resource IDs.

---

## 2. System architecture and runtime flow

### 2.1 Authoring / graph-edit flow

```text
Mouse / keyboard input
        │
        ▼
snap_placement_sandbox.gd
  ├─ SnapResolver.resolve(...)
  ├─ Live preview: RoadGraph.clone_for_preview() + defer_junction_solve = true -> single solve_dirty_junctions()
  ├─ Commit: endpoint attachment / body-hit / segment splitting + BezierPlacement (p0..p3)
  └─ RoadGraph mutation
        │
        ▼
RoadGraph (nodes + ports + segments)
        │
        ▼
JunctionSolver.solve_junction() -> expand_region() -> solve_region()
  ├─ Step 0: Non-destructive reset of region cutbacks, swallowed flags & compound state
  ├─ Pass 1: Classify nodes, walk continuation chains, probe natural cutbacks
  ├─ Pass 2: Deterministic compound cluster detection (strict 3-node cap, lowest numeric host ID)
  └─ Pass 3: Unified geometry, routing & controls (reuses Pass-1 cutbacks when unclamped;
             is_preview_graph skips Steps 4A/4B and jumps to fast Step 4C curb fillet)
        │
        ▼
_notify_traffic_graph_changed()
        ├─ TrafficSimulation.rebuild_from_graph(...)
        ├─ JunctionControlOverlay.on_graph_changed()   (redirects absorbed node -> compound_host_id)
        └─ SegmentRulesOverlay.on_graph_changed()      (skips swallowed segments)
```

### 2.2 Traffic compilation flow

```text
RoadGraph (skipping is_swallowed_by_junction segments/nodes & compound secondaries)
   │
   ├─ each visible RoadType lane -> LaneTrack(SEGMENT_LANE)
   ├─ visible CONTINUATION nodes -> world-space lane-to-lane bridge links
   └─ active JunctionNode connections (incl. compound hosts) -> LaneTrack(JUNCTION_CONNECTOR)
          │
          ▼
       RouteGraph (no lane-change edges when allow_lane_changes=false or length < min_segment_len_for_lane_change)
          │
          ├─ valid origin/destination reachability tables
          └─ RoutePathfinder A* -> Array[int] of track IDs
                    │
                    ▼
              VehicleAgent.route_track_ids
```

### 2.3 Key object lifetimes

| Object | Lifetime / ownership | Snapshot behavior |
|---|---|---|
| `RoadGraph` | Editor owns canonical graph | `to_snapshot()` / `from_snapshot()` serializes topology + static config; `clone_for_preview()` copies solved state in memory |
| `JunctionNode` | Stored by `RoadGraph` | Serializes `manual_overrides`, signs, keep-clear, U-turns, signal plan; geometry, conflicts, `control_topology_sig`, spillover & compound fields are derived/rebuilt |
| `ConnectionPort` | Stored by `RoadGraph` | Serializes attachment/offset data; `world_pos`, `cutback_dist`, `natural_cutback_dist`, `lane_anchors`, and compound fields are derived/rebuilt |
| `RoadSegment` | Stored by `RoadGraph` | Serializes Bezier `p0..p3`, `road_type`, cutbacks, `allow_lane_changes`, `speed_limit_kmh`; `is_swallowed_by_junction` & `swallowed_by_node_id` are derived/rebuilt |
| `RouteGraph` / `LaneTrack` | Owned by `TrafficSimulation` | Rebuilt from `RoadGraph`; integer track IDs are ephemeral |
| `VehicleAgent` | Owned by `TrafficSimulation.vehicles` | Runtime-only; remapped/rerouted on graph rebuild |
| `JunctionReservationManager` | Owned by `TrafficSimulation` | Runtime locks/queues; rebuilt from graph |
| `TrafficSignalController` | Owned by `TrafficSimulation` | Runtime phase clocks; static plan lives on `JunctionNode` |
| Visual overlays / renderer | Godot scene children | Not part of graph snapshots |

---

## 3. Core module quick-reference

### Math, Roads, Snapping & Persistence
- **`src/core/math/`:** `Bezier4` (`eval_point`, `eval_tangent`, `eval_unit_tangent`, `split_at`, `sample_points*`), `ArcLengthLUT` (`build`, `t_to_distance`, `distance_to_t`, `split_cubic`), `BezierPlacement` (`STRAIGHT`/`CURVE`/`S_CURVE`, `build_from_click_points`, `offset_curve_points*`), `Geom2D` (XZ projection, normals, ray/line/segment intersects, polygon cleanup & self-intersection).
- **`src/core/roads/`:**
  - `LaneDef` (`FORWARD`/`BACKWARD`, `index`, `width`, `lateral_offset`).
  - `RoadType` (`from_pattern`, `from_lanes`, `total_width`, `lanes`).
  - `RoadSegment` (`id`, `road_type`, `p0..p3`, `start_port_id`, `end_port_id`, `lut`, `t_cut_start`, `t_cut_end`, `tangent_lock_*`, `allow_lane_changes`, `speed_limit_kmh`, derived `is_swallowed_by_junction`, `swallowed_by_node_id`).
  - `RoadGraph` (`nodes`, `ports`, `segments`, `is_preview_graph`, `defer_junction_solve`, `add_segment_between_nodes`, `split_segment_at_t`, `remove_segment`, `solve_dirty_junctions`, `solve_all_junctions`, `push_undo_snapshot`, `undo`, `redo`, `to_snapshot`, `from_snapshot`, `clone_for_preview`).
  - `RoadEditOps` (`drag_edge_lanes`, `upgrade_road_type`, `reverse_road_direction`, `demolish_segment`).
- **`src/core/snapping/`:** `SnapResult`, `SnapConfig`, `SnapResolver` (length-adaptive polyline projection `24..96` samples, strictly local-relative priority `NODE > LANE > SEGMENT > ANGLE+GUIDELINE > ANGLE / GUIDELINE > FREE`).
- **`src/core/persistence/`:**
  - `NetworkSerializer` (`SCHEMA_VERSION = 1`, `DEFAULT_SAVES_DIR = "user://saves"`, `sanitize_name`, `build_save_path`, `build_payload`, `save_to_file`, `load_from_file`, `load_from_path`, `list_saves`, `delete_save`, `apply_payload_to_graph`, `encode_graph_snapshot`, `decode_graph_snapshot`).
  - `JunctionPreset` (`SCHEMA_VERSION = 1`, `DEFAULT_PRESETS_DIR = "user://presets"`, `describe_junction_layout` using `node.get_effective_port_ids()`, `capture_from_node`, `orientation_matches`, `find_valid_orientations`, `apply_to_node`, `save_preset`, `load_preset`, `load_preset_from_path`, `list_presets`, `delete_preset`).

### Junctions, Routing & Conflict Detection
- **`ConnectionPort`:** Persistent offset/alignment fields + solved `world_pos`, `out_dir`, `right_dir`, `cutback_dist`, `natural_cutback_dist`, `t_cut`, `lane_anchors` + derived compound fields (`is_compound_internal`, `effective_segment_id`, `effective_route_port_id`, `effective_is_start`, `effective_lane_map`, `swallowed_segment_ids`, `swallowed_node_ids`).
- **`JunctionNode`:** Persistent `id`, `anchor_pos`, `port_ids`, `has_manual_overrides`, `manual_overrides`, `port_signs`, `allow_enter_blocked`, `allow_u_turns`, `lights_enabled`, `signal_is_smart` (stub ready for Phase 7B), `signal_cycle_offset`, `has_custom_signal_plan`, `always_green_conns`, `signal_phases`; derived `kind`, `boundary_poly`, `boundary_polys`, `corner_records`, `is_degenerate`, `*_lane_connections`, `orphan_*_count`, `lane_conflicts`, `connector_conflicts`, `connector_lengths`, `control_topology_sig`, and spillover/compound fields (`is_swallowed_by_junction`, `compound_cluster_id`, `compound_host_id`, `compound_member_ids`, `compound_internal_segment_ids`, `effective_port_ids`). Key compound helpers: `is_compound_host()`, `is_compound_secondary()`, `get_effective_port_ids()`.
- **`JunctionSolver`:** `solve_junction()` -> `expand_region()` -> `solve_region()` (Step 0 reset -> Pass 1 continuation-chain & probe cutbacks -> Pass 2 strict 3-node cap clustering -> Pass 3 `_solve_node_geometry_and_controls()` with optional `cached_cutback_res` and `is_preview_graph` Step 4C fast path).
- **`LaneConnectorAlgo`:** `make_connection_key`, `get_sorted_port_lanes`, `compute_default_connections` (includes `< 30°` endpoint-tangent sharp-turn blocking), `compute_auto_fill_gap_keys` (uses `node.get_effective_port_ids()`).
- **`ConflictDetector`:** `CROSSING` / `MERGE` (reservation-blocking) and `DIVERGE` (non-blocking), `PriorityRole`, `analyze_junction(node)`.

### Traffic Simulation & Scene Overlays
- **`TrafficConfig`:** Central tuning scalars (`vehicle_length = 4.2`, `vehicle_width = 1.8`, `default_speed_limit = 14.0`, `max_speed = 36.5`, `u_turn_max_speed = 4.2`, `route_u_turn_penalty_sec = 6.0`, `min_segment_len_for_lane_change`, `spawn_clear_distance = 9.0`, `max_vehicles = 250`, etc.).
- **`LaneTrack`**, **`RouteGraph`**, **`RoutePathfinder`**, **`VehicleAgent`**, **`VehicleDriver`**, **`TrafficSpawner`**, **`JunctionReservationManager`**, **`TrafficSignalController`**, **`TrafficSimulation`:** Pure `RefCounted` traffic stack (O(1) caches `_track_occ`, `_active_mergers`, `_committed_exit_len`, `_od_spawn_cache`, `max_substep = 0.05s`, decoupled multi-junction `RED`/`STOP` lookahead, swept-corridor lane changes, Case 2 mutual-stall/overshoot deadlock recovery, Case 3 leader-gap guard).
- **Overlays under `src/core/traffic/` (`Node3D`, slated to move to `src/engine/` in 7C):** `TrafficRenderer`, `JunctionControlOverlay` (`_validate_selection()` redirects to `compound_host_id`), `SegmentRulesOverlay` (skips swallowed segments; `allow_lane_changes` & `speed_limit_kmh` presets).
- **Sandbox (`src/engine/debug/`):** `snap_placement_sandbox.gd` (3,700+ lines; modularization slated for Phase 7C) hosts all HUD trays (`Roads`, `Snaps`, `Saves`, `Traffic`, `Connector`, `Control`, `Rules`), `clone_for_preview()` live preview, `_validate_edit_junction()` host redirection, and `_consume_text_focus_if_needed()` text focus guard; paired with `OrbitCamera` (`_is_text_input_focused()`).

---

## 4. Automated headless tests (8 passing suites)

**Always set the `godot` alias once per PowerShell session first:**

```powershell
Set-Location -Path "D:\interchange_versions\interchange3"
Set-Alias godot 'D:\Godot_v4.8-stable_win64.exe\Godot_v4.8-stable_win64_console.exe'
godot --headless --import
godot --headless --script res://src/tests/test_save_load_presets.gd
godot --headless --script res://src/tests/test_phase5a_routing.gd
godot --headless --script res://src/tests/test_phase5b_simulation.gd
godot --headless --script res://src/tests/test_phase5c_reservations.gd
godot --headless --script res://src/tests/test_phase6_signals.gd
godot --headless --script res://src/tests/test_phase6c_controls.gd
godot --headless --script res://src/tests/test_milestone_a_spillover.gd
godot --headless --script res://src/tests/test_milestone_b_compound.gd
```

| Test | Coverage |
|---|---|
| `test_save_load_presets.gd` | Map JSON round-trip, ID continuity, legacy missing-key tolerance, rotated/reversed & mirrored junction presets, scope isolation |
| `test_phase5a_routing.gd` | A* routing, mirrored/reversed continuation, mandatory lane shifts, manual overrides/dead-ends |
| `test_phase5b_simulation.gd` | Movement, no-overlap, lane changes, zipper merges, spawn cap, live demolish safety, 120+ vehicle `< 16.6ms` tick budget (close heavy apps/editor if CPU contention causes a timing spike) |
| `test_phase5c_reservations.gd` | Crossing collision prevention, priority, early per-conflict release, spillback alternate exit, live-edit safety |
| `test_phase6_signals.gd` | Signs, STOP dwell/FIFO, phase cycling + `START_BUFFER` + `Always Green`, instant-RED dilemma grace, topology pruning, Undo/Redo |
| `test_phase6c_controls.gd` | Keep-clear + Case 3 leader-gap guard, open sibling-exit preference, no-lane-change enforcement, split/snapshot Undo/Redo |
| `test_milestone_a_spillover.gd` | Non-destructive cutback spillover across close degree-2 `CONTINUATION` nodes without warping, routing continuity, un-swallow on demolish |
| `test_milestone_b_compound.gd` | 8 tests: staggered T fusion/un-fusion, angled leg encroachment, 3-node cap & reverse build-order invariance (lane-disciplined E/W routes across 3m stub), compound+continuation spillover, pure 4-way <-> fused 4-way preset parity (and 3-way rejection), JSON save/load & snapshot undo/redo round-trip, host re-election & re-clustering on demolish, mixed-width one-way highway ramp weaving compound |

---

## 5. Design invariants & collaboration workflow

### Key invariants
1. **2D-first until Phase 8A:** XZ plane decisions only until vertical clearance arrives across snapping, `PlacementValidator`, and compound clustering.
2. **External legs on junctions:** Always call `node.get_effective_port_ids()` instead of raw `node.port_ids` in presets, autofill, UI, and external topology checks.
3. **Preview fast path:** Keep `clone_for_preview()` + `defer_junction_solve` + `is_preview_graph` skipping Steps 4A/4B.
4. **Compounds are non-destructive & capped at 3:** Never delete underlying nodes/segments when swallowing or fusing; redirect editor selection to `compound_host_id`.
5. **Legal waits & reservations:** `is_signal_held` / `is_stop_dwelling` suppress `stuck_timer`; conflict locks remain physical until rear bumper clears.
6. **Perf & regressions:** Maintain O(1) caches, `max_substep = 0.05s`, and keep all 8 test suites passing.

### Remaining caveats
- `project.godot` points to `road_placement_test.tscn`; `snap_placement_sandbox.tscn` is the primary active testbed.
- `traffic_renderer.gd`, `junction_control_overlay.gd`, and `segment_rules_overlay.gd` are `Node3D` scripts under `src/core/traffic/` (slated for Phase 7C move); `snap_placement_sandbox.gd` is 3,700+ lines (slated for Phase 7C split).
- Unimplemented planned systems: Phase 7A (`PlacementValidator` + median dummy lanes), 7B (smart signals, congestion routing, vehicle classes), 7C (roundabouts, cul-de-sacs, modularization), 8A (3D meshes + elevated/sunken), 8B (MoveIt), 9 (levels).

### Collaboration & PowerShell rules
- Local path: `D:\interchange_versions\interchange3` (remote `main`: `https://github.com/hrishavkhadka/interchange3_remote.git`).
- **Session alias:** Always start PowerShell testing instructions with `Set-Alias godot 'D:\Godot_v4.8-stable_win64.exe\Godot_v4.8-stable_win64_console.exe'`.
- **Drag-and-drop `.txt` dumps:** Before editing large scripts, give the user a short PowerShell script that extracts only the required functions, variable declarations, or symbol grep matches into a `.txt` file in the repo root (e.g., `Phase7A_inspect.txt`) for quick drag-and-drop into chat.
- **No `.patch` files:** Deliver full files when short, or complete functions with exact file paths and placement instructions for long files. Strictly typed GDScript always. Tagged `[TAG]` logs + 3D visual debug overlays on every new feature.
