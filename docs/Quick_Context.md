# interchange3 — AI Context & Codebase Handoff

> **Purpose:** Fast context restoration for an AI assistant entering or resuming a long development thread. This document is a navigation map and architectural briefing, not a replacement for reading current source code before editing it.
>
> **Last updated:** **2026-12-30** (Phase 6D + Map Save/Load JSON (`NetworkSerializer`), Reusable Junction Presets with live Rotate/Flip (`JunctionPreset`), and UI text-input focus protection complete; all 6 headless test suites passing. Next focus: Nearby Node & Close/Compound Junction handling, followed by Build Restrictions and Smart Lights / Congestion-Aware Routing.)

---

## 0. Fast context reload (read this first)

### Project identity and intent

`interchange3` is a Godot 4.8 / GDScript project for an offline 3D road, junction and interchange puzzle/editor game. Its design combines road-network construction, Cities: Skylines-style lane-level junction manipulation, and a traffic simulation. It is currently **2D-first in its engineering model**: road geometry is evaluated in the horizontal XZ plane, with the ground at approximately `Y = 0.05`. Full elevation, bridges, 3D road extrusion, Move-It-style object manipulation, and puzzle-level progression are future work.

### Architectural split

- `RoadGraph` is the **canonical editable road network**: junction nodes, connection ports, road segments, graph edits, serialization and Undo/Redo.
- `JunctionSolver` derives junction classification, port frames/lane anchors, cutbacks, lane-connection geometry (including opt-in same-port U-turns), asphalt envelope polygons, default/custom routing state, and conflict tables.
- `RouteGraph` is a **derived traffic-network compilation** of `RoadGraph`. It converts each directed road lane and active junction connector into a 1D `LaneTrack`.
- `RoutePathfinder` finds lane-level routes across `RouteGraph`.
- `TrafficSimulation` owns runtime vehicles and orchestrates movement, lane changes, spawning, junction reservations, signals and deadlock recovery. Runtime traffic is intentionally **not stored in `RoadGraph` snapshots**.
- `src/engine/debug/snap_placement_sandbox.gd` is the main integrated interactive testbed. It handles editor input and visuals, and delegates specialized junction controls and segment rules to overlay nodes.

### Critical data contracts

1. A road segment is a cubic Bezier `p0..p3`, connected at its ends by `ConnectionPort` objects. It has a `RoadType` containing ordered `LaneDef`s, `allow_lane_changes: bool`, and `speed_limit_kmh: int` (`0` = default).
2. `LaneDef.Direction.FORWARD` travels from `p0` to `p3`; `BACKWARD` travels from `p3` to `p0`. Lateral offsets are defined relative to the segment's `p0 -> p3` direction.
3. A `ConnectionPort` belongs to one `JunctionNode` and one `RoadSegment`. A port's `is_start` determines which segment endpoint and tangent sign are used.
4. Canonical lane-connector identity is `"from_port_id|from_lane|to_port_id|to_lane"`. Do not invent a different key encoding in new routing, conflicts, signals or reservations code.
5. `JunctionNode.all_lane_connections` is the fixed geometry pool. `default_lane_connections` is the solver's default active subset. `active_lane_connections` is the actual routable subset after `manual_overrides` are applied.
6. Junction asphalt geometry is built from the full possible lane-connection pool, not only currently active connectors. Connector-editor toggles therefore should not reshape the asphalt envelope.
7. Conflict data is precomputed by `ConflictDetector` into `JunctionNode.lane_conflicts`, `connector_conflicts`, and `connector_lengths`. Runtime reservation code consumes those tables rather than redoing curve intersections every tick.
8. `RouteGraph` uses dense integer track IDs. Never assume a track ID survives `RouteGraph.rebuild()`; vehicle recovery uses semantic locations (`segment_id + lane_index` or `conn_key`) to remap vehicles.
9. `TrafficSimulation` runtime state (vehicles, occupancy, reservation locks, signal clocks, spawn caches) is decoupled from graph snapshots. Rebuild the simulation after graph mutation/Load/Undo/Redo using `rebuild_from_graph()`.
10. Keep the pure/core logic vs scene/UI split in mind, noting the folder-layout exception: `traffic_renderer.gd`, `junction_control_overlay.gd`, and `segment_rules_overlay.gd` are `Node3D` presentation overlays currently living under `src/core/traffic/`.

### Current implementation status

- **Implemented & Verified (all 6 headless test suites passing):** road graph and edits; cubic Bezier placement; continuous length-adaptive polyline snapping; mid-segment split; lane-envelope junction solving; default lane routing (with S-curve `< 30°` endpoint-tangent blocking); manual connector overrides; conflict detection; lane-level RouteGraph/A* (preferring early spacious-segment merges); direct-lane traffic spawning (filtered by total route lane changes); smooth lane changes; junction reservations; yield/stop signs (6A); regular traffic lights (6B); segment no-lane-change toggle & junction keep-clear override (6C); opt-in U-turns & variable per-road speed limits (`30..130 km/h`) with decoupled multi-junction `RED`/`STOP` lookahead and overshoot/mutual-stall anti-deadlock recovery (6D); versioned JSON Map Save/Load (`user://saves/`), location-independent Reusable Junction Presets (`user://presets/`) with live Rotate/Flip & single-step Undo in both `T` and `C`, and global text-input focus protection.
- **Immediate Next Focus:** **Nearby Node & Close/Compound Junction Handling** (what happens when building a new road/junction close to an existing node or junction).
- **Upcoming Roadmap:** **Build Restrictions** (placement validation & future puzzle build zones); **Smart Traffic Lights**; **Congestion-Aware Routing**; optional Light/Heavy vehicle classes, Roundabout tool, Move-It, elevation/bridges, 3D road meshes, and puzzle levels.

### Main files to open first when resuming work

| Task | Open these first |
|---|---|
| Nearby Node & Close/Compound Junctions (Next) | `src/core/junctions/junction_solver.gd`, `src/core/roads/road_graph.gd`, `src/core/junctions/junction_node.gd`, `src/core/junctions/connection_port.gd`, `src/engine/debug/snap_placement_sandbox.gd` |
| Build Restrictions (Upcoming) | `src/core/roads/road_graph.gd`, `bezier_placement.gd`, `geom2d.gd`, `snap_placement_sandbox.gd` |
| Save / Load & Junction Presets | `src/core/persistence/network_serializer.gd`, `src/core/persistence/junction_preset.gd`, `junction_control_overlay.gd`, `snap_placement_sandbox.gd`, `test_save_load_presets.gd` |
| Road geometry / junction footprint / U-turns | `src/core/junctions/junction_solver.gd`, `junction_node.gd`, `connection_port.gd`, `road_graph.gd` |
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
interchange3_remote-main/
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
        └── test_phase6c_controls.gd
```

The archive has `.gd.uid` files adjacent to scripts. They are Godot resource identifiers, not additional implementation modules.

---

## 2. System architecture and runtime flow

### 2.1 Authoring / graph-edit flow

```text
Mouse / keyboard input
        │
        ▼
snap_placement_sandbox.gd
  ├─ SnapResolver.resolve(...)
  ├─ endpoint attachment / body-hit / segment splitting
  ├─ BezierPlacement builds p0..p3
  └─ RoadGraph mutation
        │
        ▼
RoadGraph (nodes + ports + segments)
        │
        ▼
JunctionSolver.solve_junction(...) for dirty nodes
  ├─ classify ORPHAN / ENDPOINT / CONTINUATION / TRANSITION / JUNCTION
  ├─ compute port frames, lane anchors, cutbacks and mouth boundaries
  ├─ build all possible lane curves
  ├─ solve default active connections + manual diffs
  ├─ compute conflicts and connector length tables
  └─ union lane envelopes into boundary_polys
        │
        ▼
_notify_traffic_graph_changed()
        ├─ TrafficSimulation.rebuild_from_graph(...)
        ├─ JunctionControlOverlay.on_graph_changed()
        └─ SegmentRulesOverlay.on_graph_changed()
```

### 2.2 Traffic compilation flow

```text
RoadGraph
   │
   ├─ each RoadType lane -> LaneTrack(SEGMENT_LANE)
   ├─ CONTINUATION nodes -> world-space lane-to-lane bridge links
   └─ active JunctionNode connections -> LaneTrack(JUNCTION_CONNECTOR)
          │
          ▼
       RouteGraph
          │
          ├─ valid origin/destination reachability tables
          └─ RoutePathfinder A* -> Array[int] of track IDs
                    │
                    ▼
              VehicleAgent.route_track_ids
```

### 2.3 Traffic tick flow

`TrafficSimulation.step(dt)` applies speed multiplier and subdivides long frames into maximum `0.05s` substeps. `_step_single()` performs roughly this sequence:

1. Rebuild dense occupancy index from the current vehicle positions.
2. Advance the spawner.
3. Advance signal phase clocks.
4. Register upcoming junction approaches and propagate legal signal holds to queued followers.
5. For every vehicle: find local leader; decide mandatory or optional lane change; calculate bend-aware speed limits; evaluate junction reservations/sign/signal state; call `VehicleDriver.compute_drive_command()`; run deadlock watchdog/recovery; integrate speed and 1D distance; update world pose.
6. Release reservations/despawn vehicles that leave the network; compact the active vehicle array.
7. `TrafficRenderer` updates the MultiMesh and optional debug lines from the simulation data.

### 2.4 Key object lifetimes

| Object | Lifetime / ownership | Snapshot behavior |
|---|---|---|
| `RoadGraph` | Editor owns the canonical graph | `to_snapshot()` / `from_snapshot()` serializes road topology and junction static config |
| `JunctionNode` | Stored by `RoadGraph` | Serializes manual connection overrides, signs, keep-clear and signal-plan configuration; computed geometry/conflicts are rebuilt |
| `ConnectionPort` | Stored by `RoadGraph` | Serializes attachment/offset data; lane anchors and solved frames are regenerated |
| `RoadSegment` | Stored by `RoadGraph` | Serializes Bezier control points, road type, cutbacks/rules including `allow_lane_changes` |
| `RouteGraph` / `LaneTrack` | Owned by `TrafficSimulation` | Rebuilt from `RoadGraph`; integer track IDs are ephemeral |
| `VehicleAgent` | Owned by `TrafficSimulation.vehicles` | Runtime-only; live vehicles are remapped/rerouted after a graph rebuild |
| `JunctionReservationManager` | Owned by `TrafficSimulation` | Runtime locks/queues; rebuilt from graph and live vehicles re-claim reservations as needed |
| `TrafficSignalController` | Owned by `TrafficSimulation` | Runtime phase clocks; static plan lives on `JunctionNode` |
| Visual overlays / renderer | Godot scene children | Not part of graph snapshots |

---

## 3. Core module map — math, roads, snapping

### 3.1 `src/core/math/`

#### `bezier4.gd` — `class_name Bezier4` (72 lines)
**Purpose:** Shared cubic Bezier mathematics for roads, junction connectors and lane-change curves.

- `eval_point(p0, p1, p2, p3, t)`: cubic position.
- `eval_tangent(...)`: unnormalized first derivative.
- `eval_unit_tangent(...)`: normalized tangent with fallback for degenerate tangents.
- `split_at(...)`: exact De Casteljau subdivision; returns split point and left/right control-point dictionaries.
- `sample_points(...)`, `sample_points_range(...)`: sample a full curve or parameter interval.

#### `arc_length_lut.gd` — `class_name ArcLengthLUT` (74 lines)
**Purpose:** Convert between Bezier parameter `t` and approximate physical distance `s`.

- Fields: `lengths` cumulative sample distances; `total_length`; `sample_count` (default 64).
- `build(p0..p3, steps)`: sample curve and build cumulative-length table.
- `t_to_distance(t)`: interpolate parameter-to-distance.
- `distance_to_t(dist_meters)`: binary-search inverse lookup.
- `split_cubic(...)`: exact De Casteljau split helper (parallel capability to `Bezier4.split_at`; return key names differ, so inspect caller expectations).

#### `bezier_placement.gd` — `class_name BezierPlacement` (158 lines)
**Purpose:** Turn editor clicks into a cubic road centerline and calculate horizontal lane offsets.

- `PlacementMode`: `STRAIGHT`, `CURVE`, `S_CURVE`.
- `build_control_points(start_pos, end_pos, mode, bend_offset)`: basic two-endpoint control layout.
- `build_from_click_points(points, mode, bend_offset)`: progressive click modes: Straight 2 clicks, Curve 3 clicks, S-Curve 4 clicks; early previews remain straight/simple until intermediate clicks are available.
- `offset_curve_points(...)`, `offset_curve_points_range(...)`: sample the curve and displace it along its horizontal right normal by lane offset.

#### `geom2d.gd` — `class_name Geom2D` (121 lines)
**Purpose:** XZ-plane geometry utilities. `xz(Vector3)` projects to `Vector2`; `to_v3(Vector2, y)` restores a point at chosen height.

- `cross2`, `right_normal`: orientation and normal helpers.
- `ray_ray_intersect`, `line_line_intersect`, `segments_intersect`: intersection primitives.
- `point_to_segment_distance`, `point_to_polygon_edge_distance`: proximity queries.
- `signed_area`, `clean_polygon`, `has_self_intersection`: polygon validation/cleanup.

### 3.2 `src/core/roads/`

#### `lane_def.gd` — `class_name LaneDef` (25 lines)
- `Direction`: `FORWARD`, `BACKWARD`.
- Fields: `index`, `direction`, `width` (default 3.5m), `lateral_offset` (metres from centerline; negative/positive relative to `p0 -> p3`).
- `from_char('F'/'B', lane_width)`: construct from road-pattern character.
- `direction_label()`: readable direction text.

#### `road_type.gd` — `class_name RoadType` (72 lines)
- Fields: `id`, `pattern`, `lane_width`, `total_width`, `lanes: Array[LaneDef]`.
- `from_pattern(pattern_str, lane_width)`: build a left-to-right lane sequence from F/B pattern.
- `from_lanes(custom_id, custom_lanes)`: build a type from custom lane definitions.
- Road examples in the specification include `F`, `B`, `FF`, `FFFFBBB`, `BF`, `FFBF`. Preserve arbitrary lane order; do not assume symmetric two-way layouts.

#### `road_segment.gd` — `class_name RoadSegment` (103 lines)
- Key fields: `id`, `road_type`, cubic control points `p0..p3`, `start_port_id`, `end_port_id`, `lut`, `t_cut_start`, `t_cut_end`, `tangent_lock_start`, `tangent_lock_end`, `allow_lane_changes`.
- `rebuild_lut(steps)`: rebuild length lookup after curve changes.
- `get_length()`: physical curve length.
- `to_snap_dict()`: compact curve data for snapping.
- `to_dict()` / static `from_dict()`: persistence. `allow_lane_changes` is serialized and defaults to `true` when absent.
- **Current absence:** no `speed_limit_mps` field in this archive.

#### `road_graph.gd` — `class_name RoadGraph` (480 lines)
**Purpose:** Main editable model and graph transaction/history layer.

- Storage: `nodes: Dictionary[node_id -> JunctionNode]`; `ports: Dictionary[port_id -> ConnectionPort]`; `segments: Dictionary[seg_id -> RoadSegment]`.
- Dirty tracking: `dirty_segments`, `dirty_junctions`.
- ID allocation: `_next_node_num`, `_next_port_num`, `_next_seg_num`.
- History: `_undo_stack`, `_redo_stack`, `max_history` (64).
- `is_preview_graph`: preview snapshots may skip expensive/noninteractive solver work.
- `clear()`, `clear_history()`, `mark_segment_dirty()`, `mark_junction_dirty()`, `clear_dirty()`.
- `ensure_node_at(pos, merge_radius=0.25)`: reuse nearby node or create an `ORPHAN` node.
- `add_segment_between_nodes(...)`: create two endpoint ports, a Bezier `RoadSegment`, mark local/neighbor junctions dirty and solve dirty nodes.
- `_mark_neighbor_junctions_dirty(node_id)`: propagate dirty status to opposite ends of attached segments.
- `split_segment_at_t(seg_id, t, min_end_margin_m=3.5)`: exact Bezier split with endpoint/cutback guards; creates a central continuation node, two new segments and two ports; carries segment no-lane-change flag across both resulting segments.
- `_refresh_node_kind(node_id)`: cheap graph-degree classification before/around full solving.
- `get_snap_nodes()`, `get_snap_segments()`: expose simplified geometry to `SnapResolver`.
- `push_undo_snapshot()`, `undo()`, `redo()`: graph history operations.
- `to_snapshot()`, `from_snapshot(snap, as_preview=false)`: serialize/restore network. Preview import is used by live ghost construction.
- `debug_summary()`: graph counts and status text.
- `get_segment_right_xz(seg_id, t)`: calculate segment-right basis for edge-lane dragging.
- `remove_segment(seg_id)`: detach segment and ports, refresh affected nodes and solve.
- `solve_dirty_junctions()`, `solve_all_junctions()`: dispatch `JunctionSolver.solve_junction()`.

#### `road_edit_ops.gd` — `class_name RoadEditOps` (173 lines)
- `EdgeSide`: `LEFT`, `RIGHT`.
- `drag_edge_lanes(graph, seg_id, side, delta_lanes)`: add/remove lanes at one outer edge while shifting the centerline to lock the opposite curb; updates port positions/offsets and solves affected junctions.
- `upgrade_road_type(...)`: replace lane pattern while preserving segment geometry; mark both endpoint junctions dirty.
- `reverse_road_direction(...)`: mirror lane order and invert F/B directions, with custom-width preservation.
- `demolish_segment(...)`: delegates to `RoadGraph.remove_segment()`.

### 3.3 `src/core/snapping/`

#### `snap_result.gd` — `class_name SnapResult` (32 lines)
- `SnapType`: `NONE`, `NODE`, `LANE`, `SEGMENT`, `ANGLE`, `GUIDELINE`, `ANGLE_AND_GUIDELINE`.
- Result fields: `snapped`, `snap_type`, `position`, `target_id`, `lane_index`, `curve_t`, first/second guide start/end pairs, and human-readable `label`.
- `free_point(pos)`: construct an unsnapped result.

#### `snap_config.gd` — `class_name SnapConfig` (47 lines)
- Feature flags: `all_enabled`, and per-mode `node_enabled`, `lane_enabled`, `segment_enabled`, `angle_enabled`, `guideline_enabled`.
- Tuning: `node_radius=2.5`, `lane_radius=1.2`, `segment_radius=2.0`, `angle_step_deg=15`, `angle_tolerance_deg=4`, `guideline_dist=1.5`.
- `set_all(enabled)`, `refresh_all_flag()`, `is_active(type)`: synchronized toggle logic.

#### `snap_resolver.gd` — `class_name SnapResolver`
- Main API: static `resolve(...)`.
- Uses `_estimate_curve_samples()` (`24..96` subdivisions, ~6m chords), `_sample_bezier_polyline()`, and `_closest_point_on_polyline_xz()` for continuous XZ polyline projection on `SEGMENT`, `LANE`, `road_tan`, and `SEG_PERP_GUIDE` (no dead zones on arbitrarily long segments).
- Priority: `NODE > LANE > SEGMENT > ANGLE_AND_GUIDELINE > ANGLE / GUIDELINE > FREE`.
- Angle references are strictly local-relative (no global-axis snap fallback) and coexist with guidelines via 2D ray intersection.

### 3.4 `src/core/persistence/`

#### `network_serializer.gd` — `class_name NetworkSerializer`
**Purpose:** Versioned JSON map save/load (`schema_version = 1`) in `user://saves/*.json`.

- Recursively encodes/decodes Godot `Vector2`/`Vector3` inside `RoadGraph.to_snapshot()`, `sim` settings, and `camera` framing.
- Main API: `ensure_dir()`, `sanitize_filename()`, `encode_graph_snapshot()`, `decode_graph_snapshot()`, `save_to_file()`, `load_from_path()`, `list_saves()`, `delete_save()`, `apply_payload_to_graph()`.
- `apply_payload_to_graph()` clears Undo/Redo history, loads the snapshot, advances `_next_node_num` / `_next_port_num` / `_next_seg_num` past existing IDs to prevent collisions, and solves all junctions.

#### `junction_preset.gd` — `class_name JunctionPreset`
**Purpose:** Reusable, location-independent junction blueprints stored in `user://presets/*.json`.

- Captures clockwise leg signatures `(in_count, out_count)` and translates port/lane connector keys into relative `(from_leg_idx, from_in_rank, to_leg_idx, to_out_rank)` indices, making presets independent of world position, IDs, and road draw direction.
- Main API: `capture_from_node()`, `find_valid_orientations()` (returns all matching `{rotation, mirrored}` pairs), `apply_to_node()` (supports `apply_lanes` and `apply_controls` scope flags), `save_preset()`, `load_preset_from_path()`, `list_presets()`, `delete_preset()`.

---

## 4. Junction topology, geometry and routing

### 4.1 `connection_port.gd` — `class_name ConnectionPort` (72 lines)
**Purpose:** The road-end attachment frame between a segment and a junction node. It decouples a junction's logical anchor from where a road leg actually enters/exits the junction.

- Enums: `OffsetMode` (center/free-local/alignment-based choices); `AlignRef` (lane/edge reference choices).
- Identity: `id`, `node_id`, `segment_id`, `is_start`.
- Placement/alignment: `offset_mode`, `lateral_offset`, `align_target_port_id`, source/destination alignment refs and lane indices, `local_offset_xz`.
- Solved frame: `world_pos`, outward `out_dir`, `right_dir`, `cutback_dist`, `t_cut`.
- `lane_anchors`: per-lane dictionaries with lane index, XZ position, direction, incoming/outgoing state and width.
- `to_dict()`, static `from_dict(d)`: persistence.

### 4.2 `junction_node.gd` — `class_name JunctionNode`
**Purpose:** Persistent junction identity/configuration plus regenerated geometry/routing/conflict outputs.

- `NodeKind`: `ORPHAN`, `ENDPOINT`, `CONTINUATION`, `TRANSITION`, `JUNCTION`.
- Signs: `SignType { NONE, YIELD, STOP }`.
- Signals: `SignalPreset { CYCLE_ENTRIES, CYCLE_EXITS }`, `DEFAULT_PHASE_START_BUFFER=0`, `DEFAULT_PHASE_DURATION=7`.
- Identity: `id`, `anchor_pos`, `port_ids`.
- Manual lane routing: `has_manual_overrides`, `manual_overrides` (`conn_key -> bool` diff from default).
- Static controls: `port_signs`, `allow_enter_blocked`, `allow_u_turns`, `lights_enabled`, `signal_is_smart` (placeholder), `signal_cycle_offset`, `has_custom_signal_plan`, `always_green_conns`, `signal_phases` (`name`, `active_conns`, `start_buffer`, `phase_duration`). All serialized in `to_dict()` / `from_dict()`.
- Derived geometry: `kind`, `boundary_poly`, `boundary_polys`, `corner_records`, `is_degenerate`.
- Derived routing: `all_lane_connections`, `default_lane_connections`, `active_lane_connections`, `orphan_entry_count`, `orphan_exit_count`.
- Derived conflict tables: `lane_conflicts`, `connector_conflicts`, `connector_lengths`.
- Runtime topology signature: `control_topology_sig` detects meaningful road/core-connector topology changes and resets custom signal configuration (excludes `is_u_turn` connectors so toggling U-turns preserves custom light plans; unserialized so Undo/Redo restores custom plans).
- Classification and diagnostics: `kind_label()`, static `sign_label()`, `has_orphan_lanes()`, `count_conflicts_by_type()`.
- Conflict access: `get_connector_conflicts()`, `get_first_blocked_conflict()`.
- Manual routing: `set_connection_override()`, `toggle_manual_lane_connection()`, `reset_to_default_connections()`, `get_active_conn_keys()`, `_build_active_conn_set()`.
- Port sign functions: `get_port_sign()`, `set_port_sign()`, `cycle_port_sign()`.
- Signal plan functions: `count_active_entry_ports()`, `count_active_exit_ports()`, `set_lights_enabled()`, `apply_default_signal_preset()`, `apply_signal_preset()`, `add_signal_phase()`, `remove_signal_phase()`, `move_signal_phase()`, `toggle_conn_in_phase()`, `toggle_conn_always_green()`, `apply_unconflicted_always_green()`, `get_unassigned_signal_conns()`, `get_total_signal_cycle_sec()`.
- Cleanup/persistence: `prune_control_config()`, static `from_dict()`, `to_dict()`, `reset_signals_to_default_preset()`.

### 4.3 `junction_solver.gd` — `class_name JunctionSolver`
**Purpose:** Central junction geometry and routing derivation pipeline. Most complex geometry script; inspect locally before changing cutbacks/curves/polygons.

Important constants include `MAX_CUTBACK_METERS=44`, `MAX_SHARED_SEGMENT_CUT_RATIO=0.48`, `MIN_REMAINING_SEGMENT_BODY=3`, `PARALLEL_GORE_DEG=4`, `ACUTE_GORE_DEG=24`, collinearity thresholds around 162–198 degrees, `CONTINUATION_MIN_DEG=170`, and `MAX_COMPATIBLE_TURN_DEG=150`.

`solve_junction(node, graph)` pipeline:

1. Clear prior derived boundary, corner, lane-connection, conflict and orphan outputs.
2. Collect valid attached ports, their segment endpoint tangents, lane flow metadata and widths; regenerate each port's outward frame and lane anchors.
3. Classify no-leg as `ORPHAN`, one-leg as `ENDPOINT` (coercing `node.allow_u_turns = false`); classify degree-2 nodes as `CONTINUATION` only when road profiles match in world space, ports coincide, outward directions are sufficiently opposed, and `node.allow_u_turns == false`. Otherwise degree-2 becomes `TRANSITION` (so mid-block U-turn splits persist while `allow_u_turns == true`); degree 3+ becomes `JUNCTION`.
4. Sort legs clockwise, calculate angular gaps and safe cutback budgets; account for opposite taper, compatible lane intersections, acute/parallel gore clearance and far-end remaining segment length.
5. Iterate up to 20 geometry rebalancing passes for forward-facing corners, lane-turn clearance, parallel sibling mouth alignment and mouth/ribbon collision avoidance.
6. Build all possible lane-connection Beziers via `_build_all_lane_connections(leg_entries, mouth_data, node.allow_u_turns)`: when `allow_u_turns and n_legs >= 2`, emits same-port `is_u_turn` curves on two-way legs (defaulting innermost lane pairs active via `is_default_u_turn = true`, with outer multi-lane pairs inactive/optional).
7. For committed graphs (not `is_preview_graph`), compute default routing, reapply `manual_overrides`, count orphan lanes, compute conflicts and connector lengths, prune stale controls (including removed U-turn keys when toggled off), and reset signal defaults only when non-U-turn topology changed.
8. Build a fixed lane-envelope polygon union from all possible lane connections; use curb/convex-hull fallback and mark degenerate polygons when necessary.

Do not change only the visible polygon builder when diagnosing a lane-curve problem: lane anchors, stream Beziers, mouth cutbacks and the envelope union are coupled.

Function map (line refs from this archive):

- `_cmp_poly_area_desc`, `_desired_fillet_arm`, `_sort_leg_entries_cw`, `_cmp_sort_key`, `_compute_corner_gaps`: perimeter ordering and corner-angle/fillet setup.
- `_compute_leg_max_cutback`, `_enforce_forward_facing_corners`, `_align_parallel_sibling_mouths`: safe leg shortening and mouth shaping.
- `_legs_have_compatible_flow`, `_max_compatible_lateral_shift`, `_compatible_lane_intersection_cutbacks`: detect compatible streams and derive offset lane intersection cutbacks.
- `_evaluate_all_mouths`, `_do_mouths_or_ribbons_collide`: evaluate cutback geometry and collision constraints.
- `_sample_curb_pair`, `_compute_safe_inward_depth`, `_assemble_boundary_polygon`, `_apply_port_cutback`, `_compute_acute_gore_cutback`: physical boundary/cutback construction.
- `_append_cubic_bridge_2d`, `_ports_match_seamlessly_in_world`, `_cmp_profile_lat`, `_sample_lane_curve_2d`: world-space profile matching and curve sampling.
- `_build_between_curves_poly`, `_is_strip_non_crossing_fast`, `_poly_aabb`, `_merge_two_if_overlapping`, `_union_polygons_tree`, `_union_polygons_2d`, `_build_lane_envelope_polygons`: build/union drivable asphalt envelopes.
- `_is_turn_allowed_default`, `_build_all_lane_connections`, `_enforce_lane_turn_clearance`, `_build_stream_beziers_2d`: valid lane movements and turn geometry. `_build_stream_beziers_2d` has multiple regimes for straight/shift, circular-arc turn, hairpin and short-arm cases.
- `_resolve_lane_connection_states`: invokes `LaneConnectorAlgo` and `ConflictDetector`, applies stateless manual overrides, counts orphan lane anchors and maintains topology signature.
- `_clip_polygons_to_mouths`, `_simplify_collinear_polygon`: make patch edges terminate cleanly at road mouths.
- `_untangle_shared_endpoint_curves`, `_resolve_shared_endpoint_pair`, `_apply_stream_handle_scales`, `_are_curves_opposite_sides`, `_sample_clustered_curve_2d`, `_polylines_cross_interior`: eliminate interior crossings between lane curves sharing endpoints.

Do not change only the visible polygon builder when diagnosing a lane-curve problem: lane anchors, stream Beziers, mouth cutbacks and the envelope union are coupled.

### 4.4 `lane_connector_algo.gd` — `class_name LaneConnectorAlgo` (670 lines)
**Purpose:** Assign plausible default movements from incoming lane anchors to outgoing lane anchors, without treating every possible curve as active.

- `make_connection_key(...)`: canonical lane-connector key `port|lane|port|lane`.
- `make_stream_key(from_port_id, to_port_id)`: group movements by road-leg stream.
- `get_sorted_port_lanes(port, mouth, want_incoming)`: left-to-right ordering from driver perspective.
- `_cmp_lat_key`, `_step_lane_index`: deterministic lane ordering and proportional lane-index mapping.
- `compute_default_connections(leg_entries, mouth_data)`: returns default active connector keys and sharp-turn-blocked stream metadata (the `-2`/sharp-block convention described in project docs).
- `_is_better_first_point`, `_is_better_second_point`: deterministic candidate/tie selection in mapping.
- `compute_auto_fill_gap_keys(node, graph)`, `_pick_best_gap_candidate`: propose connectors to fill orphan entry/exit gaps without changing unrelated manual routing.

### 4.5 `conflict_detector.gd` — `class_name ConflictDetector` (454 lines)
**Purpose:** Precompute physical interaction conflicts between active lane connector curves for the reservation system.

- Types: `CROSSING`, `MERGE`, `DIVERGE`; `PriorityRole` = `YIELD=-1`, `EQUAL=0`, `PRIORITY=1`.
- Constants: `CURVE_SAMPLES=16`, dedupe tolerances, `PRIORITY_TURN_DIFF_DEG=25`.
- `type_label()`, `priority_label()`: UI/test labels.
- `analyze_junction(node)`: produces canonical conflict records, connector-indexed directed records sorted by encounter distance, and per-connector lengths.
- `detect_junction_conflicts(node)`: compatibility/helper API returning conflict records.
- `_register_directed_entries`, `_cmp_directed_by_s_enter`: index records for each side's connector traversal.
- `_compute_priority_a_vs_b`: derive straight/turn preference metadata.
- `_bake_connection`: sample/parameterize connector curve for conflict calculations.
- `_build_diverge_record`, `_build_merge_record`, `_find_crossing_records`: detect the three conflict categories.
- `_eval_cubic_2d`, `_eval_cubic_dir_2d`, `_segment_intersect_2d`, `_min_dist_sq_to_polyline`: geometric primitives.

`DIVERGE` is recorded for diagnostics but does not block reservation. `CROSSING` and `MERGE` are reservation-blocking in the current design. The 16-sample conflict distances are scaled to `LaneTrack` arc length via `LaneTrack.s_scale`.

---

## 5. Traffic simulation and route subsystem

### 5.1 `traffic_config.gd` — `class_name TrafficConfig` (63 lines)
Central tuning object; distances are metres, speeds m/s, accelerations m/s², times seconds.

- Vehicle dynamics: `vehicle_length`, `vehicle_width`, `default_speed_limit`, `max_speed`, `max_accel`, `comfort_decel`, `max_decel`, `max_lateral_accel`, `min_curve_speed`.
- Following: `min_bumper_gap`, `time_headway`, `follow_lookahead_steps`.
- Lane changes: `enable_lane_changes`, `min_segment_len_for_lane_change`, `lc_min_merge_length`, `lc_merge_time`, front/rear gap minimums and time factors, cooldown and return-avoid duration.
- Junction control: approach max/margin, commit min/max/margin, exit clearance gap, caution speed factor, conflict-distance margin, priority-role toggle.
- Route build: segment/connector sample counts, continuation match radius and direction dot threshold, lane-change penalty, junction tiebreak, pathfinder iteration cap.
- Spawn/deadlock: `spawn_clear_distance`, `max_vehicles`, stuck threshold/nudge/abort values.
- Defaults in the source are intentionally tuneable. Avoid duplicating these values as independent constants in new code unless required by the design.

### 5.2 `lane_track.gd` — `class_name LaneTrack` (355 lines)
**Purpose:** Uniform 1D arc-length representation of either a directed road lane or one junction turn connector.

- `TrackKind`: `SEGMENT_LANE`, `JUNCTION_CONNECTOR`.
- Identity/topology: dense `id`, `kind`, `segment_id`, `lane_index`, `lane_width`, `is_forward_dir`, from/to port and node IDs, `junction_node_id`, `conn_key`.
- Conflict distance mapping: `detector_length`, `s_scale`, `detector_s_to_track_s()`.
- Geometry arrays: `points`, `tangents`, `cum_dists`, `speed_profile`; scalar `length`, `base_speed_limit`, `avg_speed_limit`, start/end pose/direction.
- Links: `next_track_ids`, `prev_track_ids`, `lane_change_neighbor_ids`.
- `build_from_segment_lane(...)`: sample a cutback-aware lane offset curve, in travel direction (F ascending Bezier t, B descending), then finalize geometry/speed profile.
- `build_from_connector(...)`: sample one active junction connector Bezier; retain conflict detector length scaling.
- `sample_pos(s)`, `sample_dir(s)`, `sample_speed_limit(s)`: arc-length geometry/speed queries.
- `project_point_xz(world_pos)`: map a world point onto closest track distance.
- `_find_segment_index(s)`: binary search cumulative distances.
- `_finalize_from_points(raw_pts, config)`: cumulative distances, tangents, curvature-based speed profile and backward pre-braking pass.
- `_extract_xz_v3(...)`: defensive conversion/fallback for connector points.

### 5.3 `route_graph.gd` — `class_name RouteGraph` (380 lines)
**Purpose:** Build the directed lane network used by pathfinding and traffic. Rebuilt after each committed graph edit.

- Main storage: `tracks`.
- Indices: `segment_tracks`, `arriving_by_port_lane`, `departing_by_port_lane`, `node_arriving_tracks`, `node_departing_tracks`, `node_connector_tracks`, `connector_by_key`, `node_positions`.
- Endpoint registries: `endpoint_node_ids`, `spawner_node_ids`, `sink_node_ids`.
- Reachability: `_reachability_with_lc`, `_reachability_no_lc` (target endpoint -> packed byte reachability across tracks).
- Metrics: continuation bridge, connector and lane-change-link counts.
- `clear()`, `rebuild(graph, config)`: reconstruct indexes and tracks; respects `RoadSegment.allow_lane_changes` when creating lateral links.
- `get_track()`, `get_node_pos()`.
- `can_reach_node(track_id, target_node_id, allow_lane_changes)`: O(1) lookup after cached reverse-BFS table construction.
- `get_valid_od_pairs(allow_lane_changes)`: enumerate reachable endpoint source/destination pairs.
- `get_alternate_connectors(...)`: find another connector on the same outgoing segment/direction that can still reach the target; used for spillback avoidance.
- `debug_summary()`.
- `_build_segment_lane_change_links()`: link adjacent same-direction lanes only when segment length and segment rule permit it.
- `_bridge_continuation_node()`: connect lanes by matching **world-space position and direction**, never raw lane index.
- `_build_junction_connectors()`: create connector tracks from active junction connections.
- `_link_forward()`, `_compute_reachability_for_node()`, `_run_reverse_bfs()`: topology linking and reachability caches.
- `_port_lane_key()`, `_get_road_speed_limit()`: helpers. Current speed-limit logic derives from the global/default config; there is no per-segment speed-limit field yet.

### 5.4 `route_pathfinder.gd` — `class_name RoutePathfinder`
**Purpose:** A* over `LaneTrack` graph to build a route from a start lane/track to destination endpoint.

- `find_route(route_graph, start_track_id, target_node_id, config, allow_lane_changes)`: returns `{ok, track_ids, cost_sec, lane_changes, iterations}`. Applies `config.route_u_turn_penalty_sec` on U-turn connectors and adds a short-segment lane-change penalty (`shortness^2 * 4.5` below `max(65m, 2.5s × speed)`) + mild early-shift tiebreaker (`min(cur_g * 0.03, 0.9)`) so A* aligns vehicles on long pre-ramp segments rather than cramped post-ramp segments.
- `find_best_route_from_node(...)`: evaluate departure tracks from a source node and choose a suitable route.
- `_track_travel_time()`, `_heuristic_sec()`, `_heap_push()`, `_heap_pop()`: cost/heuristic and binary min-heap primitives.

### 5.5 `vehicle_agent.gd` — `class_name VehicleAgent` (193 lines)
**Purpose:** Runtime state for one simulated vehicle; no scene node per car.

- `DriveState`: `CRUISING`, `FOLLOWING`, `LANE_CHANGING`, `APPROACHING_JUNCTION`, `YIELDING`, `IN_JUNCTION`, `STUCK`.
- Identity/dimensions: `id`, `color_seed`, `length`, `width`.
- Route/kinematics: `target_node_id`, `route_track_ids`, `step_idx`, `s`, `speed`, `accel`, `state`.
- Cached render pose: `world_pos`, `world_dir`.
- Lane change: `is_changing_lanes`, `lc_is_mandatory`, `lc_force_crawl`, source/target track IDs and start/end distances, sampled Bezier polyline/cumulative lengths, merge length/progress.
- Timers: `lc_cooldown`, `avoid_track_id`, `avoid_timer`, `stuck_timer`, `deadlock_recoveries`.
- Junction reservation: reserved node/connector, committed flag, held conflict IDs, FIFO ticket, wait time.
- Signals/signs: `is_signal_held`, `is_stop_dwelling`, stop timer and last stopped node.
- `current_track_id()`, `next_track_id()`, `is_next_step_same_segment()`.
- `begin_smooth_lane_change(...)`: create sampled cubic-Bezier lane-change trajectory and asymmetric cooldown/return block.
- `lc_progress()`, `lc_projected_target_s()`, `finish_lane_change()`.
- `sync_world_pose(route_graph)`: sample the lane-change curve while merging, otherwise current track.

### 5.6 `vehicle_driver.gd` — `class_name VehicleDriver` (109 lines)
**Purpose:** Swappable per-vehicle longitudinal-driving policy. It receives local sensor results rather than orchestrating all vehicles globally.

- `compute_drive_command(v, track_speed_limit, has_leader, leader_gap, leader_speed, stop_distance, junction_speed_cap, config)`: returns `accel` and `DriveState`. Applies free acceleration, IDM-style leader following and hard gap protection, then stop-line braking.
- `should_attempt_overtake(...)`: local check whether a slower/near leader makes an overtake worthwhile.
- Architecture note: can be subclassed/replaced by assigning `TrafficSimulation.driver` to a custom `VehicleDriver` implementation.

### 5.7 `traffic_spawner.gd` — `class_name TrafficSpawner` (109 lines)
**Purpose:** Rate-controlled endpoint traffic generation, with optional fixed-demand plan.

- Fields: `spawn_rate_per_sec`, `max_total_spawns`, `_accum`, seeded `_rng`, `valid_od_pairs`, `_demand_plan`, `use_demand_plan`.
- `_init(seed_val)`, `reset(seed_val)`.
- `refresh_valid_pairs(route_graph, allow_lane_changes)`.
- `set_demand_plan(plan)`, `clear_demand_plan()`.
- `is_spawn_limit_reached(sim)`, `step(dt, sim)`.
- `_try_spawn_one()`, `_try_spawn_from_plan()`, `_try_spawn_random_od()`.
- Spawn attempts defer when entry lanes are full rather than forcing an unsuitable lane.

### 5.8 `junction_reservation_manager.gd` — `class_name JunctionReservationManager` (549 lines)
**Purpose:** Runtime reservation/priority manager over precomputed junction conflict tables.

- Tunables: `PRIORITY_ETA_WINDOW=2.2`, `REAR_CLEAR_MARGIN=0.35`, `MAX_PLATOON_SIZE=7`; optional `fairness_wait_sec` defaults to 0 (disabled); optional `signal_controller` reference.
- Graph caches: node lookup, connector-to-node, blocking conflict arrays, whether connector has conflicts, effective port sign, sibling connectors sharing an entry lane, conflict point positions.
- Runtime state: `_conflict_holders` (`node -> conflict_id -> held vehicle records`), `_waiting_by_node`, `_committed_by_conn`, FIFO ticket counter, grant count.
- `rebuild(graph)`, `clear_all()`.
- Lookups: `get_node_id_for_connector()`, `is_enter_blocked_allowed()`, `get_sibling_connectors()`, `get_effective_sign()`, `connector_requires_stop_sign()`.
- Approach arbitration: `begin_tick_approaches()`, `register_approach()`, `has_approaching_priority_conflict()`, `query_soft_lookahead()`.
- Core lock API: `try_claim_reservation(...)`, `release_cleared_conflicts(v, cur_s)`, `release_vehicle(v)`.
- Diagnostics: `get_active_reservation_count()`, `get_reserved_conn_keys()`, `get_reserved_conflict_points()`, `has_conflicting_double_lock()`.
- Signal/priority helpers: `_is_conn_signal_green()`, `_get_effective_sign_rank()`, `_compute_effective_priority_role()`, `_build_other_role_map()`.
- Platooning/fairness: `_can_join_active_stream()`, `_has_starved_conflicting_waiter()`.
- Lock helpers: `_is_conflict_held_by_same()`, `_is_conflict_held_by_other()`, `_is_conflict_held_by_any()`, `_remove_holder()`.

Design: Stage 1 soft lookahead warns/brakes before a conflict; Stage 2 hard commit locks blocking conflict IDs after exit-lane spillback checks. Each conflict lock can release after the vehicle's rear bumper passes that conflict's `my_s_exit + 0.35m`. Same-connector platooning is allowed up to the configured cap unless a conflicting waiter has starved. Keep signal state, signs, FIFO and fairness behavior consistent when editing this class.

### 5.9 `traffic_signal_controller.gd` — `class_name TrafficSignalController` (226 lines)
**Purpose:** Runtime-only signal-cycle clocks and O(1) connector signal lookup.

- `SignalState`: `NONE`, `GREEN`, `RED`; there is deliberately no yellow state.
- `PhaseSubstate`: `INACTIVE`, `START_BUFFER`, `ACTIVE_GREEN`.
- State dictionaries: `_runtime_by_node`, `_signalized_node_ids`, `_conn_state` (`conn_key -> SignalState`).
- `rebuild(graph)`: build runtime phase definitions from persistent node signal plans, preserve previous clocks across unrelated graph rebuilds, apply initial states.
- `clear_all()`, `step(dt)`.
- Queries: `get_signal_state(conn_key)`, `is_node_signalized()`, `get_signalized_node_count()`, `get_node_runtime_info()`, `get_active_green_conns_for_node()`.
- `_resolve_phase_at_time()`: resolve cycle time to phase/substate.
- `_apply_node_conn_states()`: GREEN only for selected phase connectors and Always Green; regular connectors RED during start buffer.

### 5.10 `traffic_simulation.gd` — `class_name TrafficSimulation` (1,445 lines)
**Purpose:** Main traffic runtime orchestrator. Large and performance-sensitive; read the relevant function and call chain before editing.

- Owned systems: `config`, `route_graph`, `driver`, `spawner`, `reservations`, `signals`.
- Tunables: early lane-change seek distance/speed ratio; `max_spawn_lane_change_offset=0` (direct-lane spawn); mandatory merge smooth length and stop-line reservation; stuck display and staged deadlock timers/crawl speed; STOP dwell time.
- Runtime: `vehicles`, `running`, `speed_multiplier`; counters for spawned, cleared, lane changes, reroutes, alternate exits, deadlock recoveries.
- Caches: `_last_spawn_track_by_node`, `_track_occ`, `_active_mergers`, `_committed_exit_len`, `_od_spawn_cache`.

Main lifecycle:

- `_init()`: wire reservation manager to signal controller.
- `rebuild_from_graph(graph)`: snapshot semantic location of each vehicle, rebuild RouteGraph/signals/reservations/valid OD pairs, map vehicles to new tracks, reroute those still valid, drop only vehicles whose road/route vanished, and re-claim conflict locks for cars already inside junctions.
- `clear_vehicles()`: reset active vehicles, runtime managers, counters and spawn state.
- `step(dt)`: run only when enabled; apply speed multiplier and <=0.05s substeps.
- `try_spawn_between(src_node_id, dst_node_id)`: choose a clear direct lane, use cached A* candidate routes and round-robin tie-break, then create a `VehicleAgent`.
- `_get_cached_spawn_candidates()`: per-OD cache around route candidate selection.
- `debug_summary()`: compact traffic totals.

Tick / movement:

- `_step_single(dt)`: one fixed tick; occupancy, spawner/signals/approaches, per-car decisions, movement, exits/despawn.
- `_advance_vehicle(v, move_dist)`: advance within route track sequence, handle connector entry/exit and vehicle completion.
- `_rebuild_occupancy()`: rebuild dense per-track sorted vehicle occupancy and merge caches.
- `_sort_occ_by_s()`, `_is_lane_entrance_clear()`: occupancy order and spawn check.
- `_find_leader()`, `_find_next_on_track()`, `_find_first_on_track()`, `_find_prev_on_track()`: local ahead/behind sensing across connected tracks as needed.
- `_sample_effective_speed_limit()`: local track speed, with lookahead into upcoming connector/curve constraints.

Junction approach / control:

- `_compute_approach_distances(speed)`: dynamic soft-approach and hard-commit braking distances.
- `_can_participate_in_junction_claim()`: allows legitimate rolling followers to join committed junction streams.
- `_prepare_junction_approaches()`: collect vehicles within approach region, register priority/waiting records, mark RED-held cars and propagate signal hold to following queued cars.
- `_record_committed_exit()`: reserve projected exit-lane length for spillback checks.
- `_evaluate_junction_reservation(v, cur_tr, dt)`: signal RED / dilemma grace, STOP dwell, keep-clear rule, Stage 1 soft lookahead, alternate exit selection, Stage 2 hard reservation claim.
- `_is_connector_exit_clear()`, `_committed_length_targeting_exit()`: determine whether the receiving lane has sufficient room, accounting for committed arrivals.
- `_try_switch_to_open_exit_connector()`: switch to a sibling connector only when it remains compatible with target route, signal and sign behavior, speed and exit space.

Driving / deadlock:

- `_try_deadlock_recovery(...)`: progressive recovery for a stalled mid-merge car, blocked mandatory shift, in-junction stall, or genuine stopped junction queue head; must not run on legal RED or STOP dwells. Case 3 currently checks leader gap before nudging.
- `_has_moving_vehicle_in_junction()`: avoid recovery if active traffic is inside the same junction.

Lane-change policy:

- `_count_route_initial_lcs()`, `_count_consecutive_mandatory_lcs()`, `_count_consecutive_mandatory_lcs_from()`: evaluate route lane-change demands.
- `_compute_mandatory_deadline()`, `_compute_early_lc_speed_cap()`: reserve enough distance/time for mandatory shifts and seek earlier merge gaps.
- `_try_mandatory_lane_change()`: perform required shift with safe merge window and fallback zipper behavior.
- `_check_zipper_merge_override()`: controlled merge sequencing when normal gap check fails in a queue.
- `_try_overtake_lane_change()`: optional overtake only if target remains route-valid and does not add future mandatory lane changes.
- `_is_swept_corridor_safe()`: validates clearance along full merge corridor at start and predicted end, including closing rear traffic.
- `_is_overtake_polite_and_safe()`: prevent overtakes that force rear followers into harsh braking.
- `_has_conflicting_active_merge()`, `_register_merge_occupancy()`: avoid overlapping merge trajectories and reserve temporary target-lane occupancy.
- `_match_track_after_rebuild(loc)`: semantic mapping of old vehicle location to new track ID.

Important behavior contracts from the phase docs/source:

- Direct-lane-only spawning; defer if those entrances are occupied.
- Lane changes use cubic-Bezier polylines and dual occupancy; the old lane remains occupied until 85% merge progress.
- Mandatory route shifts have priority over optional overtakes.
- Soft junction approach then hard conflict-lock commit; check exit spillback before commitment.
- RED legal waits and STOP-sign dwell must not accumulate stuck state or trigger deadlock recovery.
- Keep-clear override bypasses exit-clear rejection only after trying an available sibling connector; do not remove the signal/sign compatibility checks.
- Per-tick performance relies on dense occupancy and caches; avoid repeated all-vehicle scans or repeated A* in hot paths.

### 5.11 `traffic_renderer.gd` — `class_name TrafficRenderer` (161 lines)
**Purpose:** Scene-facing MultiMesh rendering of `VehicleAgent`s.

- `show_debug_overlay`, `_mm_instance`, `_multimesh`, `_dbg_instance`, `_dbg_mesh`; palette/height constants.
- `_ready()`: configure instances/materials.
- `sync_from_sim(sim)`: transform/color vehicles into MultiMesh instances and update debug if enabled.
- `_rebuild_debug_lines(sim)`, `_add_dbg_line()`: draw reservation/traffic diagnostics.
- `_state_color(state)`: map DriveState to visual color.

---

## 6. Scene / editor integration

### 6.1 `src/engine/debug/snap_placement_sandbox.gd` (3,073 lines)
**Purpose:** Integrated editor, input router, test network authoring tool and live traffic testbed. This is the main UI orchestrator; avoid allowing it to become the owner of core algorithms.

Key state groups:

- Road creation: `road_pattern`, `lane_width`, `placement_mode`, `bend_offset`, `_draft_points`, `_draft_start_snap`, `_first_point_guided`, `_current_snap`.
- Model/snap: `_snap_config`, `_graph`, `_preview_graph`, preview cache key/replaced/extra segments/affected nodes.
- View: line/polygon ImmediateMeshes, OrbitCamera and camera refs, junction debug toggle.
- Active tool + lane drag: `ActiveTool` enum (`BUILD`, `LANE_DRAG`, `UPGRADE`, `FLIP`, `DEMOLISH`, `CONNECTOR`, `SIGNALS`, `RULES`), hovered segment/edge, drag start/normal/delta.
- Connector editor: edited/hovered junction, hover lane node/connector, drag source/destination and connector panel refs.
- Traffic: `_traffic_sim`, `_traffic_renderer`, traffic controls and HUD timer.
- Delegated overlays: `_control_overlay: JunctionControlOverlay`, `_rules_overlay: SegmentRulesOverlay`.

Important functions (line references):

- `_ready()` (123): initialize ground/light, camera, HUD, sample graph, meshes, renderer, overlays; call `_notify_traffic_graph_changed()` and redraw.
- `_required_clicks_for_mode()` (168): 2/3/4 clicks by placement mode.
- `_raycast_ground()` (178): project mouse ray onto ground plane.
- `_seed_sample_network()` (190): seed an initial `FFFFBBB` road.
- Tray/pattern handlers `_set_*_tray_minimized`, `_on_select_pattern`, `_on_apply_custom_pattern`, `_on_toggle_all`, `_on_toggle_mode`, `_sync_snap_buttons`, `_log_snap_status`.
- Geometry picking `_pick_nearest_segment()`, `_pick_nearest_edge()`, `_find_junction_containing_point()`, `_find_segment_body_hit()`.
- `_handle_tool_left_click()` (440): dispatch non-Build tool click behavior.
- `_build_lane_block_offsets()`, `_refine_lane_block_snap()`: parity-aware lane alignment snap refinement.
- `_invalidate_preview_cache()`, `_refresh_live_preview()` (1261): build a temporary preview graph from snapshot; mark it `is_preview_graph=true` so costly routing/conflict/control work is skipped while cursor moves.
- `_draw_road_segment()`, `_rebuild_visuals()` (1345), `_rebuild_junction_polygons()` (2494): draw roads, directions, patches, ports and connection diagnostics.
- `_resolve_endpoint_attachment()` (765), `_handle_left_click()` (874): attach to existing node/patch/endpoint or split a segment body; commit road and solve.
- `_unhandled_input()` (987): main mouse/keyboard event router (inspect this before changing controls or tool priority).
- Connector editor: `_find_editable_junction_at()`, `_pick_junction_lane_node()`, `_pick_junction_connector()`, `_find_connection_record()`, `_connector_hover_signature()`, `_update_connector_hover_or_drag()`, `_handle_connector_left_press()`, `_toggle_junction_connection()`.
- Connector rendering: `_append_ribbon_strip_tris()`, `_append_bezier_ribbon_tris()`, `_append_disc_tris()`, `_append_ring_tris()`, `_append_connector_editor_tris()`, `_append_orphan_warning_badge_tris()`, `_append_diamond_tris()`.
- `_setup_ui_trays()` (2198): constructs road-type, tool, snap, connector and traffic HUDs.
- `_sync_connector_panel()`, `_on_conn_autofill_pressed()`, `_on_conn_reset_pressed()`: connector editor UI operations.
- Traffic controls `_on_traffic_play_toggled()`, `_on_traffic_cycle_speed()`, `_on_traffic_cycle_rate()`, `_on_traffic_clear_pressed()`, `_on_traffic_reset_pressed()`, `_on_traffic_debug_toggled()`, `_on_traffic_limit_changed()`, `_sync_traffic_ui()`.
- `_physics_process()` (2796): step sim, render vehicles, update signal overlay and HUD.
- `_notify_traffic_graph_changed()` (2808): authoritative bridge after graph modifications; rebuild sim and notify both overlays.
- `_on_control_overlay_graph_modified()`, `_on_rules_overlay_graph_modified()`: return delegated overlay mutations into the main refresh path.
- `_draw_no_lane_change_dividers()`: visually show solid lane separators on segments with lane changes disabled.
- `_set_active_tool()`, `_sync_tool_buttons()`, `_tool_name()`: editor mode lifecycle and labels.
- `_draw_junction_debug_overlay()`: junction patch, connections, cutback bars, ports and lane-anchor arrows.
- `_consume_text_focus_if_needed()` (top of `_unhandled_input()`): blocks single-key shortcuts while typing in any `LineEdit`/`TextEdit`, lets `Escape` leave the field, and lets left/right clicks on the 3D map release focus without triggering a tool click.
- Map Saves tray: `_setup_saves_tray()`, `_set_saves_tray_minimized()`, `_refresh_saves_list()`, `_apply_loaded_map_payload()`, `_on_save_map_pressed()`, `_on_load_map_pressed()`, `_on_delete_map_pressed()`.
- Connector Tool presets: `_setup_connector_preset_row()`, `_refresh_cp_list()`, `_sync_cp_row()`, `_on_cp_save_pressed()`, `_on_cp_apply_pressed()`, `_on_cp_rotate_pressed()`, `_on_cp_flip_pressed()`, `_on_cp_delete_pressed()` (single-step Undo live Rotate/Flip session).

### 6.2 `junction_control_overlay.gd` — `class_name JunctionControlOverlay` (1,326 lines)
**Important location note:** This file is under `src/core/traffic/` but extends `Node3D` and owns UI controls/mesh drawing. It is scene/presentation code, not a pure core model.

- `graph_modified` signal; references `_graph`, `_traffic_sim`, `_hud_layer`.
- Tool/edit selection state: `_tool_active`, edited/hovered junction/port/connector, Always Green mode, selected phase.
- ImmediateMesh and HUD refs for sign badges, signals, phase controls, warnings and `Enter Blocked` toggle.
- `setup(graph, traffic_sim, hud_layer)`, `get_edit_junction_id()`, `set_tool_active()`.
- Graph lifecycle: `on_graph_changed()`, `on_graph_replaced_or_undone()`, `tick_live_ui()`.
- Input: `handle_mouse_motion()`, `handle_left_click()`, `handle_right_click()`.
- Mutations: `_cycle_port_sign()`, `_toggle_connector_in_active_target()`, `_on_lights_toggled()`, `_on_enter_blocked_toggled()`, preset/Always Green/phase callbacks, name commit, offset change.
- UI: `_build_ui_tray()`, `_sync_panel_full()`, `_update_live_status_label()`, `_refresh_phase_box_borders()`.
- Visuals: `sync_live_visuals()`, `_append_edited_junction_overlay()`, `_append_node_traffic_lights_3d()`, `_append_sign_3d()`, polygon/ribbon/disc/quad/post drawing helpers.
- Selection helpers: `_get_edit_node()`, `_validate_selection()`, `_port_has_incoming_lanes()`, `_compute_port_sign_anchor()`, `_pick_port_sign_badge()`, `_pick_active_connector_key()`, `_find_editable_junction_at()`.
- `graph_modified` is emitted so sandbox can rebuild derived traffic state after control/topology edits.
- `presets_changed` signal, `refresh_presets()`, and `_jp_*` preset UI & live single-step Undo `Rotate`/`Flip` session (`Save`, `Del`, `[ok]`/`[x]` compatibility dropdown, `Both` / `Signals Only` / `Lanes Only` scope).

### 6.3 `segment_rules_overlay.gd` — `class_name SegmentRulesOverlay` (535 lines)
**Important location note:** Also a `Node3D`/UI/ImmediateMesh presentation script under `src/core/traffic/`.

- `graph_modified` signal; `_graph`, `_hud_layer`; selected/hovered segment and no-lane-change icon state.
- `setup()`, `set_tool_active()`, `on_graph_changed()`, `on_graph_replaced_or_undone()`.
- Input: `handle_mouse_motion()`, `handle_left_click()`, `handle_right_click()`.
- `_toggle_segment_lane_changes()`, `_on_panel_nlc_toggled()`: mutate `RoadSegment.allow_lane_changes` and emit graph change.
- `_build_ui_panel()`, `_sync_panel()`: current selected segment information and toggle UI.
- `sync_visuals()`, `_append_nlc_icon_3d()`, `_append_segment_outline()`: rules visualization.
- Selection helpers `_validate_selection()`, `_compute_segment_nlc_icon_anchor()`, `_pick_nlc_icon_at()`, `_pick_segment_at()`.
- Polygon/ribbon/disc/quad drawing helpers render selection/no-lane-change state.

### 6.4 Other debug scripts/scenes

#### `orbit_camera.gd` — `class_name OrbitCamera` (190 lines)
- Exports: pan/orbit/zoom speeds and min/max camera distances.
- State: `_pivot`, `_yaw`, `_pitch`, `_distance`, focus-distance limit, panning flag, `$Camera3D` ref.
- `_ready()`, `_process()`, `_unhandled_input()`, `_apply()`: orbit/pan/zoom behavior.
- `focus_on_bounds(bounds, padding)`: fit camera to an AABB; returns focus/distance info.
- `_effective_max_distance()`, `_is_finite_vector3()`: camera safety helpers.

#### `debug_sandbox.gd` / `.tscn` — basic Bezier inspector
- Exports Bezier points `p0..p3`, sample count and tangent toggle.
- Creates environment/camera, handles simple camera input, draws sampled curve and tangent ticks/crosses, logs debug summary.
- Functions: `_ready`, `_unhandled_input`, `_process`, `_setup_environment`, `_setup_camera`, `_update_camera_transform`, `_rebuild_debug_geometry`, `_add_line`, `_add_cross`, `_log_debug_summary`.

#### `road_placement_test.gd` / `.tscn` — basic lane-offset test
- Exports start/end points, placement mode, bend offset, road pattern/width, curve samples and line/handle toggles.
- `rebuild_and_log()` creates control points and road type, draws centerline/lane offsets/handles; simple environment and camera helpers.

---

## 7. Automated tests and what they cover

All 6 test scripts extend `SceneTree`, run as headless scripts, and are currently passing.

| Test | Main test functions | Coverage |
|---|---|---|
| `test_save_load_presets.gd` | `_test_map_round_trip_and_id_continuity`, `_test_missing_optional_keys_compatibility`, `_test_preset_rotation_reversed_road_and_independence`, `_test_preset_mirror_flip_t_junction`, `_test_preset_scope_isolation` | Full map JSON round-trip (rules, overrides, signs, U-turns, keep-clear, signals, sim, camera), ID counter continuity, sim sanity, stripped legacy JSON compatibility, 90° rotated + reversed-road junction preset & independence, mirrored 3-way T-junction, and scope isolation |
| `test_phase5a_routing.gd` | `_test_basic_two_way_route`, `_test_mirrored_reversed_continuation`, `_test_mandatory_lane_change_to_turn`, `_test_shortest_path_optimality`, `_test_manual_override_reroute_and_dead_end` | Base A* routing, mirrored/reversed continuation mapping, mandatory lane shift routing, route cost, manual connector overrides/dead ends |
| `test_phase5b_simulation.gd` | `_test_two_way_flow_and_no_overlaps`, `_test_mirrored_continuation_smooth_crossing`, `_test_mandatory_lane_change_completion`, `_test_high_volume_performance_and_live_edit_safety`, `_test_cross_lane_zipper_and_spawn_limit` | Vehicle movement, overlap avoidance, continuation, lane changes, high-volume performance, live graph edits, zipper merge and spawn cap |
| `test_phase5c_reservations.gd` | `_test_four_way_crossing_zero_collisions_and_drain`, `_test_priority_straight_vs_left_turn_yield`, `_test_early_per_conflict_release_inside_junction`, `_test_spillback_alternate_exit_lane_switch`, `_test_live_edit_safety_with_active_reservations` | Junction collision prevention, priority, early release, exit spillback and active reservation rebuild |
| `test_phase6_signals.gd` | `_test_stop_yield_priority_and_conflict_free_bypass`, `_test_all_way_stop_fifo`, `_test_regular_lights_cycle_buffer_always_green_and_drain`, `_test_instant_red_dilemma_grace_and_red_hold`, `_test_serialization_undo_redo_and_edit_pruning` | Signs, STOP dwell/FIFO, cycle signals/start buffer, Always Green, RED dilemma grace, legal waits, serialization, topology pruning and Undo/Redo |
| `test_phase6c_controls.gd` | `_test_keep_clear_and_case3_guard`, `_test_keep_clear_still_prefers_open_sibling`, `_test_no_lane_change_enforcement`, `_test_split_and_snapshot_undo_redo` | Keep-clear entry override and no-telescoping guard; still prefer open sibling exit; no lane-change enforcement; persistence through split/snapshot/Undo/Redo |

Commands from the repository's workflow document (Windows PowerShell; run from the repo root):

```powershell
Set-Location -Path "D:\interchange_versions\interchange3"
godot --headless --import
godot --headless --script res://src/tests/test_save_load_presets.gd
godot --headless --script res://src/tests/test_phase5a_routing.gd
godot --headless --script res://src/tests/test_phase5b_simulation.gd
godot --headless --script res://src/tests/test_phase5c_reservations.gd
godot --headless --script res://src/tests/test_phase6_signals.gd
godot --headless --script res://src/tests/test_phase6c_controls.gd
```

---

## 8. Design invariants and debugging watchlist

1. **2D-first:** Geometry decisions use XZ; do not quietly add world-Y assumptions into road/junction logic.
2. **Direction semantics:** `FORWARD` means `p0 -> p3`; `BACKWARD` means `p3 -> p0`. Respect port start/end and direction-dependent parameter traversal.
3. **Continuation matching:** Match lanes by world position and direction across a continuation, not matching raw lane indices. Mirrored/reversed patterns are intentional test cases.
4. **Junction geometry is coupled:** port outward frames, lane anchors, cutbacks, lane turn curves, envelope polygons and conflict paths interact. Make changes incrementally and inspect the actual debug sandbox.
5. **The connection pools have different meanings:** possible geometry (`all`), solver default (`default`), and final active routes (`active`). Keep patch footprint independent from active toggles.
6. **Manual overrides are sparse diffs:** store only deviations from current defaults; prune missing/default-matching keys when topology changes.
7. **Preview fast path:** `_preview_graph` is created from snapshot with `as_preview=true`; do not accidentally run full routing/conflict/control reset on every cursor movement.
8. **Conflict units:** detector uses sampled connector distances; `LaneTrack.detector_s_to_track_s()` applies `s_scale` to map into runtime track distance.
9. **Snapshot boundary:** graph and persisted control configuration are snapshotted; active traffic and reservation runtime are not. Always refresh `TrafficSimulation` after graph replacement/edit/Undo/Redo.
10. **No-lane-change behavior:** `RoadSegment.allow_lane_changes=false` prevents lane-change-neighbor links in `RouteGraph`, and the sandbox draws a solid white divider. `TrafficConfig.enable_lane_changes` is a separate simulation-wide switch.
11. **Keep-clear behavior:** `JunctionNode.allow_enter_blocked` affects whether blocked exit-lane spillback prevents entering; code still tries an available valid sibling connector first, and Case 3 deadlock recovery guards against leader-gap telescoping.
12. **Opt-in U-turns:** `JunctionNode.allow_u_turns` defaults `false` and is mirrored in both `JunctionControlOverlay` (`T`) and `_conn_panel` (`C`); toggling must call `JunctionSolver.solve_junction()` before rebuilding traffic/visuals. `ENDPOINT` nodes force `allow_u_turns = false`; 2-leg matching nodes persist as `TRANSITION` while `allow_u_turns == true`; `control_topology_sig` excludes `is_u_turn` so custom signal plans survive (new U-turn curves on custom plans start unassigned/RED until added to a phase or Always Green). Spawner intentionally excludes `origin == destination` loops; vehicles take U-turns to reach a different endpoint.
13. **Legal waiting:** RED-held (`is_signal_held`) and STOP-dwelling (`is_stop_dwelling`) vehicles must not become STUCK or trigger anti-deadlock recovery.
14. **Reservations are physical locks:** Signals/signs affect permission/priority but do not revoke an already committed vehicle; keep conflict-point lock safety in place.
15. **Performance:** avoid O(N²) global scans inside per-tick code. Preserve occupancy caches and route caches; retain the `max_substep=0.05s` anti-tunnelling behavior.
16. **Regression tests:** after changing geometry, persistence, routing, simulation, reservation or controls, run all six headless test suites.

---

## 9. Remaining repository caveats

- **Main scene vs documented primary testbed:** `project.godot` points to `road_placement_test.tscn`; `snap_placement_sandbox.tscn` is the primary active testbed.
- **Folder placement exception:** `traffic_renderer.gd`, `junction_control_overlay.gd`, and `segment_rules_overlay.gd` are under `src/core/traffic/` even though they extend `Node3D` and own rendering/UI work.
- **Unused legacy stub:** `RouteGraph._get_road_speed_limit()` is unused (`route_graph.gd` reads `seg.get_effective_speed_mps()`).
- **Historical milestone docs:** `PHASE3_COMPLETION.md`, `PHASE4_COMPLETION.md`, and `PHASE5_COMPLETION.md` are point-in-time milestone logs; use `docs/01`–`05`, `Quick_Context.md`, and current `.gd` source as the authoritative baseline.
- **Unimplemented planned modules:** Nearby Node & Close/Compound Junctions (immediate next), Build Restrictions, Smart Traffic Lights, Congestion-Aware Routing, optional `LIGHT`/`HEAVY` vehicle classes, Roundabout tool, `src/core/levels/`, `src/engine/` 3D road mesh builders, and optional `test_phase6d_controls.gd`.

---

## 10. Collaboration / change workflow recorded in the repository

`docs/03_workflow_and_paths.md` records:

- Local repo path: `D:\interchange_versions\interchange3`; remote: `https://github.com/hrishavkhadka/interchange3_remote.git` (`main`).
- Shell: Windows PowerShell; Godot 4.8-stable; strictly typed GDScript.
- **Targeted PowerShell inspection:** Ask the user to run short PowerShell snippets (`Get-Content` / `Select-String` / function-range dumps) to read only the relevant functions or files rather than pasting entire multi-thousand-line scripts into chat.
- Prefer creating scene/node hierarchies and project settings through the Godot Editor UI when cleaner.
- **No `.patch` files:** Deliver complete files when short, or complete functions with exact placement instructions for longer files.
- Debug changes visibly using both tagged console logs and 3D visual overlays.

---

## 11. Recommended AI context-refresh procedure

When this document is supplied to a new or context-stale assistant, it should:

1. Read **Section 0** completely before proposing changes.
2. Identify the requested feature and use targeted **PowerShell inspection commands** to read the current source files listed in Section 0 (line references here are navigation hints only).
3. Preserve the data contracts in Section 0 and invariants in Section 8.
4. Distinguish persisted graph state (`RoadGraph.to_snapshot()`) from regenerated solver output and runtime traffic state (`TrafficSimulation`).
5. Make clean, verifiable changes delivered as full files or complete functions (no `.patch` files), and give PowerShell commands to run the relevant headless test suites.
6. After a successful milestone, update the project docs so the next assistant does not inherit stale roadmap information.

**Source-of-truth order:** current `.gd` implementation and its tests → current architecture/design docs where consistent → phase completion/history docs.

---

## Appendix A — files not covered above

- `.editorconfig`, `.gitattributes`, `.gitignore`: repository/editor/line-ending/ignore configuration; no application logic.
- `project.godot`: project metadata; declares app name `interchange3`, Godot feature version `4.8`, Forward Plus renderer, 1280×720 viewport, and the `road_placement_test.tscn` main scene UID.
- `icon.svg`: project icon.
- `.gd.uid` sidecars: Godot resource UIDs; keep them paired with corresponding scripts when moving/renaming assets.
