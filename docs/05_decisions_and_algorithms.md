# Architectural Decisions & Algorithm Log — interchange3

## Locked Architectural Decisions
1. **Engine & Language:** Godot 4.8 + GDScript (strictly typed) with pure `src/core/` logic separated from `src/engine/` rendering/UI.
2. **2D-First Geometry:** Keep `Y = 0` planar logic until curves, snapping, offset ports, junction polygons, lane routing, and traffic simulation are solid.
3. **No Global Axis Snapping:** All angle and guideline snaps are strictly local-relative to nearby road geometry, first-point guideline (for click 2 only), or previous draft leg (for clicks 3 & 4). Angle + guideline coexist via 2D ray intersection.
4. **Decoupled Junction Model (`JunctionNode` + `ConnectionPort` + `RoadSegment`):** Separates junction center from individual leg attachment offsets/tangents, cutback state, and `lane_anchors`.
5. **Perimeter-Aware CW Ordering & Origin-Invariant Cutbacks:** Sorts legs using radial probes at `R_ports + 4.0m` from the port centroid, anchors cutback baselines and opposing tapers to `node.anchor_pos`, aligns near-parallel siblings (`<= 14°`), and blends opposing tapers continuously into angle-capped lane/curb intersections.
6. **Tangent-Extension + Symmetric Corner Fillets:** Diverging corners (`4°–162°`) extend along curb rays and apply symmetric cubic fillets (`max_r = 9.0m` compatible, `3.8m` incompatible) with depth-ratio clamping (`0.58` compatible, `0.34` incompatible) to preserve interior routing space.
7. **Parity-Aware Lane-Block Snapping:** Refines `LANE` snaps in the sandbox to include flush-border (`LANE_FLUSH_L`, `LANE_FLUSH_R`) and contiguous lane-boundary (`LANE_ALIGN`) offsets regardless of odd/even lane parity.
8. **Edge Lane-Dragging with Opposite-Edge Lock:** Adding/removing lanes on one edge shifts the segment and its ports by `±0.5 * delta_width` so the opposite curb remains stationary.
9. **Snapshot Undo/Redo:** Serialize pure-data `RoadGraph` state per edit action for bug-free Undo/Redo across complex splits/merges.

## Pending Human Algorithm Integrations (Phase 4+)
1. **Default Junction Lane-Connector Algorithm:**
   - *Contract:* Consumes `ConnectionPort.lane_anchors` at `t_cut` and returns default `(from_port, from_lane) -> (to_port, to_lane)` pairs using apex/tangent-aware Bezier handles and `Geometry2D.is_point_in_polygon()` containment checks.
2. **Individual Vehicle Movement & Behavior Algorithm:**
   - *Contract:* Operates in 1D arc-length space `s` along lane curves and junction connector splines (`sample_at_distance(s)`).
3. **Edge-Case Polish:**
   - Revisit very short segment clamping (`< 12m`) and incompatible ramp-to-ramp outer boundaries alongside Phase 4 routing validation.
