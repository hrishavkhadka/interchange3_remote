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
- `RoadSegment`: `p0..p3`, `t_cut_start`, `t_cut_end`, `is_swallowed_by_junction: bool = false` (derived solver flag for continuation spillover and compound internal stubs), `start_port_id`, `end_port_id`, `road_type`, `lut`, `allow_lane_changes: bool = true`, `speed_limit_kmh: int = 0` (`0` = default from `TrafficConfig`), `get_effective_speed_mps(default_mps)`, `get_length()`, `to_dict()`, `from_dict()`.
- `RoadGraph`: Holds `nodes`, `ports`, `segments`, `is_preview_graph: bool`; provides `add_segment_between_nodes()`, `split_segment_at_t()` (preserves both `allow_lane_changes` and `speed_limit_kmh` on both halves), `remove_segment()`, `solve_dirty_junctions()`, `solve_all_junctions()`, `push_undo_snapshot()`, `undo()`, `redo()`, `to_snapshot()`, `from_snapshot(snap, as_preview = false)`, `clone_for_preview()` (lightweight preview copy without full dictionary serialize/deserialize), `get_snap_nodes()`, and `get_snap_segments()`.
- `RoadEditOps`: `drag_edge_lanes()` with opposite-edge lock, plus upgrade, flip, and demolish edits.

### `snapping/snap_result.gd`, `snap_config.gd` & `snap_resolver.gd`
- `SnapResult`: `enum SnapType { NONE, NODE, LANE, SEGMENT, ANGLE, GUIDELINE, ANGLE_AND_GUIDELINE }`.
- `SnapConfig`: `all_enabled`, `node_enabled`, `lane_enabled`, `segment_enabled`, `angle_enabled`, `guideline_enabled`, radii/tolerances.
- `SnapResolver`: `resolve(...)` with strict priority `NODE > LANE > SEGMENT > ANGLE+GUIDELINE > ANGLE / GUIDELINE > FREE`. Uses `_estimate_curve_samples()` (`24..96` samples, ~6m chords), `_sample_bezier_polyline()`, and `_closest_point_on_polyline_xz()` for continuous projection on `SEGMENT`, `LANE`, `road_tan`, and `SEG_PERP_GUIDE` (zero dead zones on long segments).

### `junctions/connection_port.gd` (`class_name ConnectionPort`)
- Tracks `segment_id`, `node_id`, `is_start`, `offset_mode`, `align_ref`, `local_offset_xz`, `world_pos`, `out_dir`, `right_dir`, `cutback_dist`, `t_cut`, and `lane_anchors` (`{lane_index, pos, dir, is_incoming, width}`).

### `junctions/junction_node.gd` (`class_name JunctionNode`)
- **Enums & Constants (Phase 6A/6B):**
  - `enum SignType { NONE, YIELD, STOP }`
  - `enum SignalPreset { CYCLE_ENTRIES, CYCLE_EXITS }`
  - `DEFAULT_PHASE_START_BUFFER`, `DEFAULT_PHASE_DURATION`
- **Persistent Graph Fields:** `id`, `anchor_pos`, `port_ids`, `has_manual_overrides: bool`, `manual_overrides: Dictionary` (`conn_key -> bool`), plus Phase 6 control fields: `port_signs: Dictionary`, `allow_enter_blocked: bool = false`, `allow_u_turns: bool = false`, `lights_enabled: bool`, `signal_is_smart: bool` (placeholder), `signal_cycle_offset: float`, `always_green_conns: Array[String]`, `signal_phases: Array[Dictionary]` (`{name, active_conns, start_buffer, phase_duration}`), `has_custom_signal_plan: bool`. Serialized via `to_dict()` / `from_dict()`.
- **Computed Spillover & Compound Fields (Milestones A & B — derived, non-serialized):**
  - `is_swallowed_by_junction: bool` (true on `CONTINUATION` nodes absorbed by a nearby junction's cutback spillover).
  - `compound_cluster_id: String`, `compound_host_id: String`, `compound_member_ids: Array[String]`, `compound_internal_segment_ids: Array[String]`, `effective_port_ids: Array[String]`.
  - Helpers: `is_compound_host() -> bool`, `is_compound_secondary() -> bool`, `get_effective_port_ids() -> Array[String]` (returns `effective_port_ids` when populated, else raw `port_ids`—use this everywhere external junction legs are inspected).
- **Computed Geometry & Routing Fields:** `kind` (`ORPHAN`, `ENDPOINT`, `CONTINUATION`, `TRANSITION`, `JUNCTION`), `boundary_poly`, `boundary_polys`, `corner_records`, `is_degenerate`, `all_lane_connections`, `default_lane_connections`, `active_lane_connections`, `orphan_entry_count`, `orphan_exit_count`, and runtime `control_topology_sig: String` (unserialized so Undo/Redo snapshot restores bypass topology-change reset).
- **Computed Conflict & Reservation Fields:**
  - `lane_conflicts: Array[Dictionary]`: Canonical unique conflict records with stable integer `id`.
  - `connector_conflicts: Dictionary`: `conn_key -> Array[Dictionary]` pre-sorted by `my_s_enter` (exact encounter order along the connector).
  - `connector_lengths: Dictionary`: `conn_key -> float` (meters).
- **Helper Methods:** `has_orphan_lanes()`, `get_connector_conflicts(conn_key, blocking_only = true)`, `get_first_blocked_conflict(conn_key, reserved_conns)`, `count_conflicts_by_type()`, `set_connection_override()`, `toggle_manual_lane_connection()`, `reset_to_default_connections()`.
- **Control & Signal Helpers (Phase 6A/6B):** `sign_label(sign_type)`, `get_port_sign(pid)`, `set_port_sign(pid, sign_type)`, `cycle_port_sign(pid)`, `set_lights_enabled(enabled)`, `reset_signals_to_default_preset()`, `apply_signal_preset(preset)`, `apply_unconflicted_always_green()`, `toggle_conn_always_green(conn_key)`, `toggle_conn_in_phase(phase_idx, conn_key)`, `move_signal_phase(phase_idx, delta)`, `remove_signal_phase(phase_idx)`, `add_signal_phase()`, `get_unassigned_signal_conns()`, `prune_control_config()`.

### `junctions/junction_solver.gd` (`class_name JunctionSolver`)
- `MAX_COMPATIBLE_TURN_DEG = 150.0`, `MAX_CUTBACK_METERS = 44.0`, `MIN_REMAINING_SEGMENT_BODY = 3.0`, strict **3-node compound cap**.
- **Region-Based Solver Pipeline:**
  - `solve_junction(node, graph)` delegates to `expand_region([node.id], graph)` -> `solve_region(region_ids, graph)`, ensuring all single-node edit calls automatically expand across neighboring continuation chains and compound members.
  - `solve_region(region_node_ids, graph)` runs deterministic multi-pass solving:
	1. **Step 0 (Non-Destructive Reset):** Resets derived cutbacks, `is_swallowed_by_junction`, and compound state across affected region segments/nodes without deleting any underlying graph entities.
	2. **Pass 1 (Classification & Continuation Chain Walking — Milestone A):** Classifies `ORPHAN`/`ENDPOINT`/`CONTINUATION`/`TRANSITION`/`JUNCTION` (respecting `allow_u_turns` on degree-2 nodes), builds continuation leg chains past degree-2 `CONTINUATION` nodes along original Bezier curves without distortion, and computes baseline cutback demand.
	3. **Pass 2 (Deterministic Compound Clustering — Milestone B):** Detects mouth/cutback overlap and angled leg encroachment between close junctions; greedily forms build-order-invariant clusters strictly capped at **3 nodes** (tightest pairs win), elects a deterministic host node (lowest numeric ID), marks internal connecting stubs `is_swallowed_by_junction = true`, and aggregates external legs onto the host (`effective_port_ids`) while keeping secondary members inactive/non-destructive.
	4. **Pass 3 (Unified Geometry, Routing & Controls — `_solve_node_geometry_and_controls()`):** Commits cutbacks along continuation chains (swallowing covered intermediate segments/nodes cleanly), builds full lane connections (including opt-in U-turns) + `_untangle_shared_endpoint_curves()` + `_resolve_lane_connection_states()` + `JOIN_ROUND` flush mouth-clipped lane-envelope polygons.
	5. **Preview Fast Path (`graph.is_preview_graph == true`):** Skips Steps 4A/4B (lane connection untangling, routing, conflicts, control pruning, and Clipper lane-envelope unions) and builds the fast filleted curb polygon (Step 4C) directly from solved mouths for smooth live drag FPS.

### `routing/lane_connector_algo.gd` (`class_name LaneConnectorAlgo`)
- `make_connection_key(from_port_id, from_lane, to_port_id, to_lane) -> String` (`"portA|laneA|portB|laneB"`).
- `make_stream_key(from_port_id, to_port_id) -> String`.
- `get_sorted_port_lanes(port, mouth, want_incoming) -> Array[Dictionary]` (left-to-right from driver perspective).
- `compute_default_connections(leg_entries, mouth_data) -> Dictionary` (includes `< 30°` endpoint-tangent sharp-turn blocking on straight, curve, and S-curve legs).
- `compute_auto_fill_gap_keys(node, graph) -> Array[String]` (uses `node.get_effective_port_ids()` for full compound-junction parity).

### `routing/conflict_detector.gd` (`class_name ConflictDetector`)
- `enum ConflictType { CROSSING, MERGE, DIVERGE }`
- `enum PriorityRole { YIELD = -1, EQUAL = 0, PRIORITY = 1 }` (`PRIORITY_TURN_DIFF_DEG = 25.0`)
- `analyze_junction(node: JunctionNode) -> Dictionary`: Detects `DIVERGE` (`blocks_reservation = false`), `MERGE` (`blocks_reservation = true`), and `CROSSING` (`blocks_reservation = true`, angle-scaled `[s_enter, s_exit]`). Returns `{conflicts, by_connector, connector_lengths}`.

---

### `persistence/` (`src/core/persistence/` — Save / Load & Junction Presets)

#### `persistence/network_serializer.gd` (`class_name NetworkSerializer`)
- Pure static JSON persistence for complete maps stored in `user://saves/*.json` (`SCHEMA_VERSION = 1`).
- Recursive JSON-safe encoding/decoding for Godot `Vector2` / `Vector3` types inside `RoadGraph.to_snapshot()`, `sim`, and `camera` payloads.
- Key API: `ensure_dir(dir_path)`, `sanitize_name(raw_name)`, `encode_graph_snapshot(snap)`, `decode_graph_snapshot(raw)`, `build_payload(...)`, `save_to_file(...)`, `load_from_file(...)`, `load_from_path(...)`, `list_saves(...)`, `delete_save(...)`, `apply_payload_to_graph(graph, payload)` (clears history, loads snapshot, advances ID counters past existing IDs, solves all junctions—re-forming compound clusters and preserving host overrides/signs/signal plans deterministically).

#### `persistence/junction_preset.gd` (`class_name JunctionPreset`)
- Pure static serializer & matcher for reusable, location-independent junction blueprints stored in `user://presets/*.json` (`SCHEMA_VERSION = 1`).
- `describe_junction_layout(node, graph)` iterates `node.get_effective_port_ids()`, making fused compound junctions (e.g., two 3-ways fused into a 4-way) fully interchangeable with pure junctions of the same external leg signature.
- Key API: `capture_from_node(node, graph, name)`, `find_valid_orientations(preset, node, graph) -> Array[Dictionary]` (`{rotation, mirrored}`), `apply_to_node(preset, node, graph, rotation, mirrored, apply_lanes, apply_controls) -> Dictionary`, `save_preset(...)`, `load_preset_from_path(...)`, `list_presets(...)`, `delete_preset(...)`.

---

### `traffic/` (`src/core/traffic/` — Phases 5 & 6A–6D)

#### `traffic/traffic_config.gd` (`class_name TrafficConfig`)
- Centralized tuning object: `vehicle_length = 4.2`, `vehicle_width = 1.8`, `default_speed_limit = 14.0` (~50 km/h), `max_speed = 36.5` (~131 km/h), `max_accel = 7.0`, `comfort_decel = 4.5`, `max_decel = 7.5`, `max_lateral_accel = 4.2`, `min_curve_speed = 4.5`, `u_turn_max_speed = 4.2` (~15 km/h), `speed_limit_presets_kmh = [30, 50, 70, 90, 110, 130]`, `min_bumper_gap`, `time_headway`, `follow_lookahead_steps`, `enable_lane_changes`, `lc_*` merge/gap/cooldown fields, `approach_lookahead_max`, `commit_min_dist`, `commit_max_dist`, `route_lane_change_penalty_sec = 1.8`, `route_u_turn_penalty_sec = 6.0`, `spawn_clear_distance = 9.0`, `max_vehicles = 250`, and stuck timers.

#### `traffic/lane_track.gd` (`class_name LaneTrack`)
- `enum TrackKind { SEGMENT_LANE, JUNCTION_CONNECTOR }`
- Uniform 1D arc-length track for segment lanes and active junction connectors (U-turn connectors capped by `minf(speed_limit, config.u_turn_max_speed)`): `id`, `kind`, `segment_id`, `lane_index`, `conn_key`, `is_u_turn`, `base_speed_limit`, `avg_speed_limit`, `length`, `detector_length`, `s_scale`, `lane_change_neighbor_ids`, `next_track_ids`, `prev_track_ids`, `speed_profile`.
- Queries: `sample_pos(s)`, `sample_dir(s)`, `sample_speed_limit(s)`, `project_point_xz(world_pos)`, `detector_s_to_track_s(det_s)`.

#### `traffic/route_graph.gd` (`class_name RouteGraph`) & `traffic/route_pathfinder.gd` (`class_name RoutePathfinder`)
- `RouteGraph`: Compiles `RoadGraph` into dense indexed `LaneTrack`s using `seg.get_effective_speed_mps(config.default_speed_limit)` for visible segments (skipping `is_swallowed_by_junction` segments, swallowed continuation nodes, and compound secondary nodes) and `minf(from_tr.base_speed_limit, to_tr.base_speed_limit)` for junction connectors (including compound host connectors and same-port U-turns). Bridges `CONTINUATION` nodes in world space and suppresses lateral `lane_change_neighbor_ids` when `RoadSegment.allow_lane_changes == false` or segment length `< config.min_segment_len_for_lane_change`.
- `RoutePathfinder`: Lane-level A* (`find_route(...)`, `find_best_route_from_node(...)`) with `config.route_u_turn_penalty_sec`, room-aware lane-change cost (short-segment merge penalty + mild early-shift tiebreaker preferring long pre-ramp highways over short post-ramp merges), and O(1) reachability pruning.

#### `traffic/vehicle_agent.gd` (`class_name VehicleAgent`) & `traffic/vehicle_driver.gd` (`class_name VehicleDriver`)
- `VehicleAgent`: Pure runtime vehicle state (`DriveState`, route/kinematics, smooth cubic-Bezier lane-change trajectory & progress, reservation/ticket/wait state, `is_signal_held`, `is_stop_dwelling`, `stuck_timer`).
- `VehicleDriver`: Swappable per-vehicle longitudinal policy (`compute_drive_command(...)`, `should_attempt_overtake(...)`).

#### `traffic/traffic_spawner.gd` (`class_name TrafficSpawner`)
- Rate-controlled deterministic spawner (`spawn_rate_per_sec`, `max_total_spawns`, `valid_od_pairs`, optional fixed `_demand_plan`). Only spawns between distinct reachable origin/destination endpoints (`origin != destination`); defers cleanly when direct entry lanes are full.

#### `traffic/junction_reservation_manager.gd` (`class_name JunctionReservationManager`)
- Runtime per-conflict locking over `ConflictDetector` tables (`PRIORITY_ETA_WINDOW = 2.2`, `REAR_CLEAR_MARGIN = 0.35`, `MAX_PLATOON_SIZE = 7`). Skips swallowed and compound-secondary nodes; operates seamlessly on compound hosts.
- Exposes `rebuild(graph)`, `clear_all()`, `is_enter_blocked_allowed(conn_key)`, `get_effective_sign(conn_key)`, `connector_requires_stop_sign(conn_key)`, `begin_tick_approaches()`, `register_approach(...)`, `has_approaching_priority_conflict(...)` (ignores stalled waiters `speed < 0.5 && stuck_timer >= 5.0`), `query_soft_lookahead(...)`, `try_claim_reservation(...)`, `release_cleared_conflicts(v, cur_s)`, `release_vehicle(v)`, and `has_conflicting_double_lock()`.

#### `traffic/traffic_signal_controller.gd` (`class_name TrafficSignalController`)
- Runtime phase clocks and O(1) `conn_key -> SignalState` (`NONE`, `GREEN`, `RED`; no `YELLOW` state; `PhaseSubstate`: `INACTIVE`, `START_BUFFER`, `ACTIVE_GREEN`). Preserves elapsed phase clocks across unrelated graph rebuilds; operates cleanly on compound host nodes.

#### `traffic/traffic_simulation.gd` (`class_name TrafficSimulation`)
- Pure `RefCounted` simulation orchestrator owning `config`, `route_graph`, `driver`, `spawner`, `reservations`, `signals`, `vehicles`, and O(1) caches (`_track_occ`, `_active_mergers`, `_committed_exit_len`, `_od_spawn_cache`).
- Key lifecycle & control methods:
  - `rebuild_from_graph(graph)`, `step(dt)` (`max_substep = 0.05s`), `try_spawn_between(...)`, `_get_cached_spawn_candidates()` (filters by total route `lane_changes`).
  - `_sample_effective_speed_limit()` (dynamic multi-track speed-drop and downstream mandatory-LC deadline pre-braking across up to 12 tracks).
  - `_compute_approach_distances(speed)` (returns decoupled `stop_sight`, `d_approach`, and `d_commit`) + `_find_upcoming_red_or_stop_dist()` (multi-junction & mid-merge `RED`/`STOP` lookahead past upstream ramps).
  - `_prepare_junction_approaches()`, `_evaluate_junction_reservation(...)`, `_try_switch_to_open_exit_connector()` (refuses exits that introduce extra mandatory lane changes).
  - `_try_mandatory_lane_change()`, `_try_overtake_lane_change()`, `_is_swept_corridor_safe()`, and `_try_deadlock_recovery()` (includes Case 2 mutual-stall `hard_override` and overshoot compressed-merge/lane-step fallbacks).

#### Scene-Facing Overlays Currently Under `src/core/traffic/` (`Node3D`)
- `traffic_renderer.gd` (`class_name TrafficRenderer`): `MultiMeshInstance3D` vehicle rendering + optional reservation/traffic debug lines.
- `junction_control_overlay.gd` (`class_name JunctionControlOverlay`): `SIGNALS` (`T`) tool UI tray & 3D overlays—road-leg sign badges, roadside signal posts, per-lane stop bars, phase editor, `Enter Blocked: ON/OFF`, `U-Turns: ON/OFF`, and Reusable Junction Preset controls (`Save`, `Del`, scope selector, `Apply`, live `Rotate`/`Flip` single-step Undo session, `refresh_presets()`, `presets_changed` signal). `_validate_selection()` automatically redirects selection to `compound_host_id` if a live edit/undo absorbs the edited node into a compound (or deselects if swallowed).
- `segment_rules_overlay.gd` (`class_name SegmentRulesOverlay`): `RULES` (`G`) tool UI panel & 3D overlays for toggling `RoadSegment.allow_lane_changes` and setting `RoadSegment.speed_limit_kmh` (`[30, 50, 70, 90, 110, 130]`, Default button, and 3D speed badges). Skips swallowed segments.

---

## Scene & Debug Integration (`src/engine/debug/`)
- `snap_placement_sandbox.gd` / `.tscn`: Primary interactive editor & traffic testbed hosting `OrbitCamera`, minimizable HUD trays (including right-side **Map Saves** tray), snapping/preview (`clone_for_preview()` + fast curb-fillet preview)/splitting, `ActiveTool` (`BUILD`, `LANE_DRAG`, `UPGRADE`, `FLIP`, `DEMOLISH`, `CONNECTOR`, `SIGNALS`, `RULES`), Connector Editor (`_conn_panel` with mirrored `Allow U-Turns` `CheckButton`, `Auto-Fill Gaps`, `Reset to Default`, and Reusable Junction Preset controls with live `Rotate`/`Flip`; `_validate_edit_junction()` automatically redirects to `compound_host_id` on absorption or clears if swallowed), solid white no-lane-change divider rendering, Traffic HUD controls, `_consume_text_focus_if_needed()` UI text-box focus guard, and `_notify_traffic_graph_changed()` wiring to `TrafficSimulation` + overlays.
- `orbit_camera.gd`: Orbit/pan/zoom camera with `_is_text_input_focused()` guard so typing in any `LineEdit`/`TextEdit` never pans/rotates/zooms the camera.
- `debug_sandbox.gd`, `road_placement_test.gd`: Early Phase 0/1 visual test scenes.
