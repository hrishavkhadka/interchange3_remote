# Design Brief: Close Nodes & Overlapping (Compound) Junctions — interchange3

> **Purpose:** Implementation-ready architectural design for handling (1) a nearby degree-2 `CONTINUATION` node and (2) a nearby/overlapping `JUNCTION` or `TRANSITION` when building or editing roads.
> **Pair this document with:** `WhenANodeAlreadyExistsNearby.png` and `WhenAnotherJunctionIsNearby.png`.

---

## 1. Problem Statement & Current Root Cause

### Problem A — Nearby Degree-2 Node (`WhenANodeAlreadyExistsNearby.png`)
When a junction is built close to an existing degree-2 `CONTINUATION` node, the junction's natural setback on that leg is pinned short by the stub segment between the junction and the `CONTINUATION` node. The mouth is forced too close to the intersection center, kinking the adjacent curbs sharply inward.

### Problem B — Nearby Overlapping Junction (`WhenAnotherJunctionIsNearby.png`)
When Junction B is built close enough to Junction A that their natural setbacks on the connecting segment overlap (`A1` and `B1` collide), both mouths get crushed onto the tiny remaining stub segment, producing pinched/degenerate geometry and creating a 3–8 m micro-segment that causes traffic spillback and double-reservation bottlenecks.

### Exact Code Cause (Verified in Current Codebase)
In `src/core/junctions/junction_solver.gd`:
- `_compute_leg_max_cutback(seg, port, graph)` clamps every leg strictly to its single attached `RoadSegment`:
  - Against a `CONTINUATION` (or `ENDPOINT`) node: `minf(MAX_CUTBACK_METERS, maxf(0.0, seg_len - MIN_REMAINING_SEGMENT_BODY))` (`3.0m`).
  - Against another `JUNCTION`/`TRANSITION`: if `other_cut > 0.05`, clamps to `seg_len - other_cut - MIN_REMAINING_SEGMENT_BODY`; otherwise `seg_len * MAX_SHARED_SEGMENT_CUT_RATIO` (`0.48`).
- `_apply_port_cutback(port, seg, cutback_m)` assumes a port's cutback and `lane_anchors` always live on `port.segment_id`.
- `RoadGraph.solve_dirty_junctions()` / `solve_all_junctions()` solves nodes one-by-one in dictionary order, making shared-segment caps order-dependent whenever `other_cut > 0.05`.

---

## 2. Core Architectural Principle: 100% Non-Destructive & Reversible

**Do NOT delete underlying `JunctionNode`s, `ConnectionPort`s, or `RoadSegment`s from `RoadGraph`, and do NOT refit cubic Beziers.**

Why:
1. Refitting two chained segments into one cubic Bezier warps curved roads and cannot reproduce straight-to-curve transitions faithfully.
2. Destructive merging destroys per-segment rules (`speed_limit_kmh`, `allow_lane_changes`) and per-junction configs (`manual_overrides`, `port_signs`, `signal_phases`) permanently.
3. Deleting or demolishing the newly built ramp/cross-street later could never cleanly restore the original road or junction.

Instead, **both features are implemented as derived solver state** recomputed by `JunctionSolver` from the intact underlying `RoadGraph`. When an encroaching road or junction is edited or demolished, deactivated mouths, collapsed stub segments, and original individual junction configs reactivate automatically.

---

## 3. Solution Part 1 — Nearby Degree-2 Node: Non-Destructive "Continuation Spill-Over"

### Behavior
When a junction leg's desired cutback reaches within `SPILLOVER_MARGIN_M` (e.g., `4.0m`) of a far-end node `N_mid` classified as `JunctionNode.NodeKind.CONTINUATION`:
1. The solver walks the cutback distance **straight through** `N_mid` onto the far segment `S_far` along `S_far`'s exact original Bezier curve (zero curve warping).
2. The swallowed stub segment `S_stub` is marked `is_swallowed_by_junction = true` and collapsed (`t_cut_start = 0.5, t_cut_end = 0.5`, zero visible body).
3. `N_mid` is marked `is_swallowed_by_junction = true` (derived, unserialized).
4. The remaining cutback (`rem_cutback = cutback_m - S_stub.length`) is applied onto `S_far`, trimming `S_far.t_cut_start` or `S_far.t_cut_end` and placing the junction mouth and `port.lane_anchors` directly on `S_far`.
5. Chain walking may traverse more than one close `CONTINUATION` node if needed, stopping immediately at any `ENDPOINT`, `TRANSITION` (e.g., road-type change or mid-block U-turn node), `JUNCTION`, or `MAX_CUTBACK_METERS` (`44.0m`).

### Critical Invariant — Keep `conn_key` Stable!
Keep canonical connector keys (`"from_port_id|from_lane|to_port_id|to_lane"`) keyed to the junction's **original** `port.id` and `lane_index` (not the far segment's port ID).
- Benefit: `manual_overrides`, `port_signs`, `signal_phases`, and `always_green_conns` remain 100% valid whether a leg is currently spilled over or un-spilled.
- Store the routing redirection purely as derived fields on `ConnectionPort`:
  - `effective_segment_id: String` (defaults to `segment_id`; becomes `S_far.id` when spilled)
  - `effective_route_port_id: String` (defaults to `port.id`; becomes the port on `S_far` attached to `N_mid` when spilled)
  - `effective_lane_map: Dictionary` (`orig_lane_index -> far_lane_index`, matched by **world-space lane position and travel direction** — never raw lane index — so mirrored/reversed `CONTINUATION` segments work seamlessly, matching `RouteGraph._bridge_continuation_node()`).
  - `swallowed_segment_ids: Array[String]`
  - `swallowed_node_ids: Array[String]`

### Eligibility & Reversibility
- Only spill through `NodeKind.CONTINUATION` (which already guarantees matching world-space lane profile, aligned position `<= 0.05m`, angle `>= CONTINUATION_MIN_DEG`, and `allow_u_turns == false`).
- If the junction later shrinks (e.g., a side street is demolished) so `desired_cutback < S_stub.length - SPILLOVER_MARGIN_M`, the next solve clears `is_swallowed_by_junction` and restores `S_stub` and `N_mid` with all original rules intact.

---

## 4. Solution Part 2 — Nearby Overlapping Junctions: Non-Destructive "Compound / Cluster Junctions"

Directly formalizes the deactivation model shown in `WhenAnotherJunctionIsNearby.png` (Junction A and Junction B with colliding inner setbacks `A1` and `B1`):

### Step-by-Step Multi-Pass Solver Pipeline

#### Pass 1 — Independent Natural Setback Probe (No Ballooning & Order-Invariant)
For every active `JUNCTION` / `TRANSITION` node in the solve region:
- Compute its **independent natural cutbacks** (allowing `CONTINUATION` spill-over and honoring `MAX_CUTBACK_METERS`, **without** capping against neighboring junctions' cutbacks on shared segments).
- Store each port's `natural_cutback_dist`.
- *Why this prevents ballooning:* Outer legs (A's West/North/South and B's East/Ramp) are sized strictly by their own local junction geometry, not by the giant bounding box of A+B combined.
- *Bonus:* Removes the current solve-order dependency in `_compute_leg_max_cutback()`.

#### Pass 2 — Overlap Detection & Connected-Component Clustering
For every direct connection between two active `JUNCTION`/`TRANSITION` nodes `A` and `B` (either a single shared segment `S_inner` or a chain of segments linked only by `CONTINUATION` nodes):
- Let `L_chain` be the total arc length between `A` and `B`, and `cut_A`, `cut_B` be the Pass-1 `natural_cutback_dist` of facing ports `A1` and `B1`.
- Flag `(A, B)` as **overlapping** if:
  `cut_A + cut_B > L_chain - COMPOUND_MIN_STUB_M` (recommended `COMPOUND_MIN_STUB_M = 4.0` to `5.0` meters).
- Group overlapping junctions into connected components (BFS/Union-Find):
  - **Safety cap (`MAX_CLUSTER_NODES = 4`):** Never weld more than 4 junctions into one compound cluster (if a dense grid chain exceeds 4, prioritize the most-overlapping / shortest-stub pairs and leave boundary edges as standard clamped separate junctions).
  - **Deterministic cluster identity:** Sort member node IDs lexicographically:
    - `cluster_id = "+".join(sorted_member_ids)` (e.g., `"node_2+node_5"`)
    - `host_node_id = sorted_member_ids[0]` (the single deterministic node that owns derived polygons, lane connections, conflicts, and runtime signals/reservations for the cluster).

#### Pass 3 — Deactivate Inner Mouths & Inner Segment(s), Solve Unified Outer Mouths
For each cluster of `>= 2` nodes:
1. **Deactivate internal geometry (non-destructively):**
   - Every internal port (`A1`, `B1`, etc., whose chain connects two member nodes) sets `port.is_compound_internal = true`.
   - Every internal segment (`S_inner`, plus any intermediate `CONTINUATION` segments/nodes between members) sets `is_swallowed_by_junction = true` and collapses (`t_cut_start = 0.5, t_cut_end = 0.5`).
   - Non-host member nodes set `compound_cluster_id = cluster_id`, `compound_host_id = host_node_id`, `compound_member_ids = sorted_member_ids`, and clear their derived `boundary_polys`, `all_lane_connections`, `active_lane_connections`, and conflict tables so nothing double-renders or double-routes them.
2. **Collect remaining outer legs:**
   - Gather all non-internal ports across all member nodes (e.g., A's West, North, South + B's East, Ramp).
   - Start each outer leg from its **Pass-1 independent natural cutback** (preserving tight, non-ballooned footprints).
   - Run a lightweight collision check among outer mouths from different member nodes; nudge only colliding outer mouths outward just enough to clear each other (capped by each leg's available chain length).
3. **Run unified junction solve on `host_node`:**
   - Perimeter-sort outer legs clockwise around the cluster's anchor centroid (average of member `anchor_pos` weighted by leg count).
   - Build all possible lane-connection Beziers across the combined outer mouths (`_build_all_lane_connections`) and untangle shared-endpoint curves (`_untangle_shared_endpoint_curves`).
     - *Note on elongated clusters:* Verify `_build_stream_beziers_2d()` handle scales when `from_mouth` and `to_mouth` belong to different member nodes 15–35 m apart so diagonal curves stay smooth and inside the corridor.
     - *Note on parallel same-side legs (e.g., two close T-ramps on the same side of a highway):* Their outward vectors are near-parallel (`angle < 30°`), so `LaneConnectorAlgo`'s endpoint-tangent `< 30°` sharp-turn blocker naturally blocks hairpin turns between them. Double-check `_sort_leg_entries_cw` tie-breaking and `arm_deg` math in `LaneConnectorAlgo` when two outer legs share a similar bearing from the centroid.
   - Run `LaneConnectorAlgo.compute_default_connections()` -> apply compound `manual_overrides` -> run `ConflictDetector.analyze_junction()`.
   - Run `_build_lane_envelope_polygons()`: the existing `Geometry2D.merge_polygons` over connector ribbons **already produces tight, non-convex, staggered, or L-shaped compound polygons with zero new hull algorithm required**.
4. **Apply compound control config & reversibility:**
   - Store persistent compound overrides/controls in `RoadGraph.compound_configs[cluster_id]` (serialized in `RoadGraph.to_snapshot()` / `from_snapshot()`):
     - `{manual_overrides, has_manual_overrides, port_signs, allow_enter_blocked, allow_u_turns, lights_enabled, signal_is_smart, signal_cycle_offset, always_green_conns, signal_phases, has_custom_signal_plan}`
   - **Never overwrite individual member `JunctionNode` control fields** while clustered. Load `compound_configs[cluster_id]` into the host's active solve/runtime view (or mirror onto runtime fields backed by `compound_configs`), and write user edits from `CONNECTOR` (`C`) / `SIGNALS` (`T`) back into `compound_configs[cluster_id]`.
   - When the cluster dissolves (e.g., Junction B is demolished or moved away):
     - `A1` and `S_inner` automatically reactivate; Junction A re-solves using its untouched original `JunctionNode` fields!
     - Prune stale `compound_configs` entries only when explicitly appropriate (keep them in Undo/Redo snapshots so Undo restores compound plans identically).
   - *First-formation signal UX:* If a brand-new `cluster_id` has no saved entry in `compound_configs`, and at least one member node already had `lights_enabled == true`, initialize the compound config with `lights_enabled = true` and a clean default signal preset over the unified outer legs.

---

## 5. Exact Codebase Impact Map (Verified Against Current `src/`)

| File | Required Changes |
|---|---|
| `src/core/roads/road_segment.gd` | Add derived (unserialized) `is_swallowed_by_junction: bool = false` and `swallowed_by_node_id: String = ""`. |
| `src/core/junctions/connection_port.gd` | Add derived (unserialized) `is_compound_internal: bool = false`, `effective_segment_id: String = ""`, `effective_route_port_id: String = ""`, `effective_lane_map: Dictionary = {}`, `swallowed_segment_ids: Array[String] = []`, `swallowed_node_ids: Array[String] = []`. |
| `src/core/junctions/junction_node.gd` | Add derived (unserialized) `is_swallowed_by_junction: bool = false`, `compound_cluster_id: String = ""`, `compound_host_id: String = ""`, `compound_member_ids: Array[String] = []`, plus helper `is_compound_secondary() -> bool`. |
| `src/core/roads/road_graph.gd` | 1. Add persistent `compound_configs: Dictionary = {}` serialized in `to_snapshot()` / `from_snapshot()`.<br>2. Update `solve_dirty_junctions()` / `solve_all_junctions()` to expand dirty sets across `CONTINUATION` chains, neighboring junctions, and prior cluster members, then invoke `JunctionSolver.solve_region(node_ids, self)` (Pass 1 → Pass 2 → Pass 3).<br>3. `split_segment_at_t()` already guards via `seg.t_cut_start` / `seg.t_cut_end`; add explicit early return if `seg.is_swallowed_by_junction`. |
| `src/core/junctions/junction_solver.gd` | Refactor `solve_junction()` into Pass-1 natural probe (with `CONTINUATION` chain-walk cutback), Pass-2 overlap cluster detector (`MAX_CLUSTER_NODES = 4`), and Pass-3 solo/compound solve + chain-aware `_apply_port_cutback()`. Keep `is_preview_graph` fast path (geometry-only Pass 1–3, skipping routing/conflicts/signals). |
| `src/core/routing/lane_connector_algo.gd` | Audit `compute_default_connections()` for elongated compound clusters where two outer legs have parallel `out_dir`s on opposite or same sides of the cluster; ensure `< 30°` sharp-turn blocking handles parallel same-side arms cleanly. |
| `src/core/traffic/route_graph.gd` | 1. Step 2 (`rebuild()`): skip segments where `seg.is_swallowed_by_junction` or `seg.t_cut_end <= seg.t_cut_start + 0.001`.<br>2. Step 4 (`rebuild()`): skip nodes where `node.is_swallowed_by_junction` or `node.is_compound_secondary()`.<br>3. `_build_junction_connectors()`: resolve `from_port` / `to_port` through `effective_route_port_id` and `effective_lane_map` when a leg spilled over a `CONTINUATION` node. |
| `src/core/traffic/junction_reservation_manager.gd` & `traffic_signal_controller.gd` | Skip `node.is_compound_secondary()` and `node.is_swallowed_by_junction` during `rebuild(graph)`. Because the host node owns the unified `active_lane_connections`, `lane_conflicts`, `connector_conflicts`, `port_signs`, and `signal_phases`, runtime reservations and signals work out of the box with zero per-tick changes. |
| `src/engine/debug/snap_placement_sandbox.gd` | 1. Skip drawing/picking collapsed or swallowed segments (`_draw_road_segment`, `_refresh_live_preview`, `_find_segment_body_hit`; `_draw_no_lane_change_dividers` already checks `t_cut_end <= t_cut_start + 0.001`).<br>2. In `CONNECTOR` (`C`) tool: picking/editing hits the host node's `boundary_polys`; edits write to `compound_configs[cluster_id]` when `not node.compound_cluster_id.is_empty()`.<br>3. Show compound badge/status in HUD panel (e.g., `Compound: 2 nodes`). |
| `src/core/traffic/junction_control_overlay.gd` & `segment_rules_overlay.gd` | 1. `SegmentRulesOverlay`: skip `seg.is_swallowed_by_junction` (already checks `t_cut_end <= t_cut_start + 0.002` at icon placement; also guard outline/picking).<br>2. `JunctionControlOverlay`: skip `is_compound_secondary()` nodes; route sign/signal/keep-clear/U-turn edits on a compound host node into `compound_configs[cluster_id]`. |

---

## 6. Recommended Staged Implementation Plan

Do **not** implement both parts in one giant edit. Split cleanly into two verifiable milestones:

### Milestone A — Continuation Spill-Over + Order-Invariant Pass-1 Probe
1. Add derived spill-over fields to `RoadSegment`, `ConnectionPort`, `JunctionNode`.
2. Add Pass-1 natural cutback probing + `CONTINUATION` chain walking in `JunctionSolver`, plus chain-aware `_apply_port_cutback()` with world-space `effective_lane_map`.
3. Update `RouteGraph.rebuild()` + `_build_junction_connectors()` and sandbox/overlay collapsed-segment guards.
4. **Verify:** Reproduces `WhenANodeAlreadyExistsNearby.png` cleanly with smooth curbs, works across mirrored/reversed continuation roads, restores the stub segment immediately when the cross-road is demolished, and passes all existing headless tests.

### Milestone B — Non-Destructive Compound / Cluster Junctions
1. Add `RoadGraph.compound_configs` (with JSON/snapshot serialization) and Pass-2 overlap detection + connected-component clustering (`MAX_CLUSTER_NODES = 4`).
2. Add Pass-3 compound solve in `JunctionSolver` (deactivate inner mouths/stubs, keep Pass-1 outer setbacks, unify outer-mouth connectors, conflicts, and Lane-Envelope polygon union on the host node).
3. Wire `CONNECTOR` (`C`) and `SIGNALS` (`T`) overlays to edit/persist `compound_configs[cluster_id]` while keeping individual member `JunctionNode` configs untouched underneath.
4. **Verify:** Reproduces `WhenAnotherJunctionIsNearby.png` with a single tight non-ballooned compound patch, smooth multi-leg connectors, zero micro-segment spillback, clean traffic flow with `has_conflicting_double_lock() == false`, and 100% clean restoration of Junction A when Junction B is deleted or undone.

---

## 7. Dedicated Headless Regression Tests to Add
Create `src/tests/test_close_nodes_and_compound_junctions.gd` covering:
1. **Continuation Spill-Over & Reversibility:** 4-way built 5 m from a `CONTINUATION` node spills cleanly onto the far segment, collapses stub, routes traffic across seamlessly (including mirrored/reversed far segment), and un-spills cleanly on cross-road demolish + Undo/Redo.
2. **Compound Junction Formation & Non-Ballooning:** Two junctions 10 m apart merge into a 2-node cluster, deactivate `S_inner` and inner mouths, keep outer setbacks close to their independent Pass-1 values, produce valid non-degenerate `boundary_polys`, and drain traffic with zero double-locks.
3. **Clean Dissolution & Config Preservation:** Junction A has custom signs/overrides → Junction B built nearby forms compound cluster → compound receives its own overrides/signals → Junction B is demolished → Junction A immediately restores its original signs/overrides intact.
4. **Cluster Size Cap (`MAX_CLUSTER_NODES = 4`):** Chain of 6 tightly spaced junctions never fuses all 6 into one runaway cluster.
5. **Save/Load & Snapshot Round-Trip:** `RoadGraph.to_snapshot()` / `from_snapshot()` preserves `compound_configs` and re-solves identical clusters after reload.