# Phase 3 & 3.5 Completion Summary — Junction Geometry, Splitting, Lane Envelopes & Routing Foundations

**Repository:** `D:\interchange_versions\interchange3` (Godot 4.8-stable / Strictly Typed GDScript)  
**Status:** Complete — Ready for Phase 4 (Custom Default Lane-Connector Algorithm, Manual Overrides & Conflict Detection)

---

## 1. Delivered Capabilities

### Junction Solver & Lane-Envelope Geometry (`src/core/junctions/junction_solver.gd`, `junction_node.gd`)
* **World-Space Node Classification:** Classifies every `JunctionNode` as `ORPHAN` (0 legs), `ENDPOINT` (1 leg), `CONTINUATION` (2 aligned collinear legs `>= 170°` whose localized world-space lane positions, widths, and complementary flows match via `_ports_match_seamlessly_in_world()`), `TRANSITION` (2 mismatched/offset/angled/flow-colliding legs), or `JUNCTION` (3+ legs). Properly handles reversed + mirrored equivalent roads (`FBBBBBF` + reversed `BFFFFFB`) and reversed flow-colliding roads (`BBFFFFF` + reversed `BBFFFFF`).
* **Perimeter-Aware CW Ordering & Origin-Invariant Cutbacks:** Sorts attached ports clockwise using radial probes at `R_ports + 4.0m` from the port centroid, anchors cutback baselines and opposing tapers to `node.anchor_pos`, enforces far-end-aware cutback budgets (`min(44.0m, seg_len - 3.0m)` or `48%` shared), and sorts parallel/acute leg pairs left-to-right before measuring `0.25m` inner-curb gore clearance (`_compute_acute_gore_cutback`).
* **Iterative Multi-Leg Rebalancing (up to 20 passes):**
  1. Forward-facing corner fillet arms (`_enforce_forward_facing_corners`).
  2. Turning-stream `t_cut` lane-ray clearance (`_enforce_lane_turn_clearance`, `22°..135°`, enforcing `u, v >= 1.6m` and obtuse-turn non-crossing bounds).
  3. Co-planar mouth alignment for near-parallel siblings (`<= 14°`, `_align_parallel_sibling_mouths`).
  4. Physical mouth and curb-ribbon non-overlap (`_do_mouths_or_ribbons_collide`).
* **Stream-Consistent Non-Overlapping Lane Beziers (`_build_stream_beziers_2d`):** Assigns one consistent handle formula per `(Port A -> Port B)` stream across 4 regimes (`<= 16°` straight/shift, `16°..135°` circular-arc ratio `k(theta)`, `> 135°` homothetic hairpin scaling, and short-road uniform fallback), eliminating intra-stream curve crossings and hook-backs.
* **Fast Hierarchical Lane-Envelope Polygons (`_build_lane_envelope_polygons`, `_union_polygons_tree`):**
  * Samples 10-step lane curves, thickens with `Geometry2D.offset_polyline(..., lw * 0.5 + 0.03, JOIN_MITER, END_BUTT)`, bridges genuinely separated adjacent curves using a fast $O(V)$ non-crossing check, collapses each stream with AABB-filtered binary-tree `Geometry2D.merge_polygons()`, and unions stream envelopes into `node.boundary_polys` (and `node.boundary_poly`).
  * Automatically eliminates unused gore asphalt wedges and scales smoothly to degree 4+ multi-lane junctions.
  * Preserves `out_cut`-aware curb-fillet assembly (`_assemble_boundary_polygon`) + red convex-hull safety fallback (`node.is_degenerate = true`) when zero compatible flows exist.

### Mid-Segment Splitting & Sandbox UX (`src/core/math/bezier4.gd`, `road_graph.gd`, `snap_placement_sandbox.gd`)
* **Exact De Casteljau Subdivision:** `Bezier4.split_at()` and `RoadGraph.split_segment_at_t()` split any straight or curved segment mid-body without geometric drift and dirty adjacent junctions automatically.
* **Unified Endpoint Resolution:** Strict priority `NODE > PATCH/ENDPOINT > SNAP_SPLIT > BODY_SPLIT > NEW_NODE` lets users attach to junction patches directly or split road bodies even with snapping turned off, with full live split & cutback previews (`_preview_replaced_segs`, `_preview_extra_segs`).
* **Interactive Tools & Debug Overlay:** `BUILD` (`B`), `LANE_DRAG` (`L`), `UPGRADE` (`U`), `FLIP` (`V`), `DEMOLISH` (`X`), Undo/Redo (`Ctrl+Z` / `Ctrl+Shift+Z` / `Ctrl+Y`), parity-aware lane-block/curb-flush snapping, and `J` overlay displaying `boundary_polys`, stream-colored `default_lane_connections`, mouth bars, port diamonds, and lane anchor arrows.

---

## 2. Routing Foundations Ready for Phase 4
* **Primary Hook:** `JunctionSolver._build_default_lane_connections(leg_entries, mouth_data)` runs in Step 4A after all cutbacks and final `t_cut` mouth frames are locked.
* **Available Inputs:** CW-sorted `leg_entries`, final `mouth_data`, `port.lane_anchors` (`{lane_index, pos, dir, is_incoming, width}`), and `_get_sorted_port_lanes(port, mouth, want_incoming)` returning incoming/outgoing lanes ordered strictly **left-to-right from the driver's perspective**.
* **Automatic Downstream Pipeline:** Returned connection records `{stream_id, src_idx, dst_idx, from_port_id, from_lane, to_port_id, to_lane, width, p0, p1, p2, p3}` automatically drive `J` overlay visualization and reshape `node.boundary_polys` around the active lane footprint.

---

## 3. Known Placeholders & Temporary Patch-Ups (Carry Forward to Phase 4/5)
1. **Temporary All-to-All Lane Pairing:** `_build_default_lane_connections()` currently connects every incoming lane on port `i` to every outgoing lane on port `j != i` (all angles). Replace in Phase 4 with the user's custom default lane-connector assignment algorithm and update `_build_stream_beziers_2d()` + pinhole-guard strip indexing for sparse `(src_idx, dst_idx)` pair lists.
2. **Cutback vs. Active Connection Decoupling:** Step 2 (`MAX_DEFAULT_TURN_DEG = 120.0`) and Step 3 (`_enforce_lane_turn_clearance`, `22°..135°` all-pairs) run before lane assignment. Align with active/overridden connections in Phase 4 so unused lanes don't over-expand setbacks and manually added turns always get adequate clearance.
3. **`manual_lane_connections` Not Wired Yet:** Persists on `JunctionNode` serialization, but not yet consumed or validated by `JunctionSolver`.
4. **Interior Holes & Disjoint Polygons:** `_merge_two_if_overlapping()` keeps only CCW outer rings (dropping CW interior holes) and `boundary_poly` mirrors only `boundary_polys[0]`. Revisit for Phase 5 3D mesh generation.
5. **Clipper2 `+0.03m` Seam Margin & `JOIN_MITER`:** Verify exact 3D mouth vertex welding at `t_cut` in Phase 5 so no 3cm lip appears.
6. **Live-Preview Snapshot Cloning:** `_refresh_live_preview()` clones the entire `_graph` per `0.01m` cursor move; optimize to local neighborhood cloning when map sizes grow.
7. **2D Planar Assumptions & Same-Port U-Turns:** Body/patch hit tests are XZ-only (`Y = 0.05`) until elevation/bridges are introduced; same-port U-turns (`j == i`) remain disabled by default.
