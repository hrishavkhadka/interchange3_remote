# Phase 3 Completion Summary — Junction Geometry, Cutbacks & Placement UX

**Repository:** `D:\interchange_versions\interchange3` (Godot 4.x / GDScript)  
**Status:** Complete — Ready for Phase 4 (Lane-to-Lane Connectors & Junction Routing)

---

## 1. Delivered Capabilities

### Junction Solver (`src/core/junctions/junction_solver.gd`)
* **Node Classification:** Automatically classifies every `JunctionNode` as `ORPHAN` (0 legs), `ENDPOINT` (1 leg), `CONTINUATION` (2 collinear aligned identical-pattern legs, `>= 170°`), `TRANSITION` (2 mismatched/offset/angled legs), or `JUNCTION` (3+ legs).
* **Perimeter-Aware CW Ordering:** Sorts attached ports clockwise using radial probes at `R_ports + 4.0m` from the port centroid, preventing figure-8 bowtie polygons on offset or slightly converging ramps.
* **Origin-Invariant Staggered Port Solving:** Anchors baseline cutbacks and opposing-taper projections relative to `node.anchor_pos` so dragging a sibling branch from the junction plane vs. an existing cutback bar produces identical world-space geometry.
* **Far-End-Aware Cutback Budgets:** Dead-end and continuation legs may cut back up to `min(44.0m, seg_len - 3.0m)`, while legs linking two junctions share length cleanly (`48%` or remaining clearance minus `3.0m`).
* **Cliff-Free Cutback Calculation:** Blends opposing lane-shift tapers (`115°–180°`) continuously into angle-capped compatible lane intersections and curb intersections, eliminating sudden jump discontinuities at shallow fork angles.
* **Iterative Multi-Leg Rebalancing:** Runs up to 20 passes enforcing:
  1. Forward-facing corner fillet arms (`_enforce_forward_facing_corners`).
  2. Co-planar mouth alignment for near-parallel siblings (`<= 14°`, `_align_parallel_sibling_mouths`).
  3. Physical mouth and curb-ribbon non-overlap (`_do_mouths_or_ribbons_collide`).
* **Boundary Polygon Assembly:**
  * `OUTER_SPAN` (`162°–198°`): Tangent-matched cubic S-taper.
  * `OUTER_BEND` (`> 198°`): Smooth outer arc pulled `0.65` toward the natural outer curb apex.
  * `GORE_SEAM` (`<= 4°`): Clean straight gore seam between parallel/converging branches.
  * `FILLET_CORNER` / `GORE_CORNER` (`4°–162°`): Tangent extension + symmetric cubic fillet (`max_r = 9.0m` compatible, `3.8m` incompatible), depth-clamped to preserve the interior throat for lane curves.
  * **Safety Fallback:** Retries straight spans if fillets self-intersect, and falls back to a red-flagged `convex_hull` (`node.is_degenerate = true`) only if triangulation fails.
* **Phase 4 Anchor Output:** Every solved `ConnectionPort` populates `port.cutback_dist`, `port.t_cut`, `seg.t_cut_start` / `seg.t_cut_end`, and `port.lane_anchors` (`lane_index`, `pos`, `dir`, `is_incoming`) at the exact final cutback mouth.

### Interactive Sandbox & Placement UX (`src/engine/debug/snap_placement_sandbox.gd`)
* **Tools:** `BUILD` (`B`), `LANE_DRAG` (`L`), `UPGRADE` (`U`), `FLIP` (`V`), `DEMOLISH` (`X`), Junction Debug Overlay (`J`), Undo/Redo (`Ctrl+Z` / `Ctrl+Shift+Z` / `Ctrl+Y`).
* **Curve Modes:** `STRAIGHT` (`1`, 2 clicks), `CURVE` (`2`, 3 clicks), `S_CURVE` (`3`, 4 clicks) with `250ms` click debounce and OS double-click filtering.
* **Live Junction Preview:** Evaluates a sandboxed `_preview_graph` while hovering to display live cutback adjustments and junction outlines before committing.
* **Parity-Aware Lane-Block & Curb-Flush Snapping:** `_build_lane_block_offsets` and `_refine_lane_block_snap` snap new road centers to exact flush-border (`LANE_FLUSH_L`, `LANE_FLUSH_R`) and contiguous lane-to-lane (`LANE_ALIGN`) offsets regardless of odd/even lane count parity, with a green visual alignment bracket at the cursor.

---

## 2. Known Minor Polish Items (Deferred, Non-Blocking)
* Very short segments (`< 12m`) connected to wide highways hit `MIN_REMAINING_SEGMENT_BODY = 3.0m`, which can tighten corner geometry; Phase 4 lane validation should flag or gracefully adapt to tight mouths.
* Incompatible ramp-to-ramp outer boundaries can optionally be tightened further once Phase 4 generates exact compatible lane curves and envelopes.

---

## 3. Handoff Contract for Phase 4 (Lane Connections)
1. Read start/end anchors exclusively from `ConnectionPort.lane_anchors` (already positioned at `t_cut` with exact outward/inward travel tangents).
2. Route turning lane Beziers using **apex-aware / tangent-extended handles** (matching `JunctionSolver`'s inner fillet geometry) rather than naive `0.5 * chord` handles, so inner turning lanes never cut across concave `FILLET_CORNER` boundaries.
3. Validate sampled lane connector centerlines (and `±lane_width * 0.5` edges where applicable) against `JunctionNode.boundary_poly` via `Geometry2D.is_point_in_polygon()`.
