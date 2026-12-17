# Architectural Decisions & Algorithm Log — interchange3

## Locked Architectural Decisions
1. **Engine & Language:** Godot 4.8 + GDScript (strictly typed) with pure `src/core/` logic separated from `src/engine/` rendering/UI.
2. **2D-First Geometry:** Keep `Y = 0` until curves, snapping, offset ports, junction polygons, lane routing, and traffic simulation are solid.
3. **No Global Axis Snapping:** All angle and guideline snaps are strictly local-relative to nearby road geometry, first-point guideline (for click 2 only), or previous draft leg (for clicks 3 & 4). Angle + guideline coexist via 2D ray intersection.
4. **Decoupled Junction Model (`JunctionNode` + `ConnectionPort` + `RoadSegment`):** Separates junction center from individual leg attachment offsets/tangents so offset intersections, lane drops, and highway ramps share one unified geometry and routing pipeline.
5. **Cutbacks via Adjacent Curb Intersection:** Compute each leg's setback distance from the 2D intersection of neighboring legs' outer curbs (clamped for shallow angles), rather than ad-hoc width formulas.
6. **Edge Lane-Dragging with Opposite-Edge Lock:** Adding/removing lanes on one edge shifts the segment and its ports by `±0.5 * delta_width` so the opposite curb remains stationary.
7. **Snapshot Undo/Redo:** Serialize pure-data `RoadGraph` state per edit action for bug-free Undo/Redo across complex splits/merges.

## Pending Human Algorithm Integrations (To Be Shared by User)
1. **Default Junction Lane-Connector Algorithm:**
   - *Planned Contract:* Takes sorted junction ports (`port_id`, `approach_angle`, `in_lanes`, `out_lanes`) -> returns default `(from_port, from_lane) -> (to_port, to_lane)` pairs.
   - *Status:* Awaiting user docs/notes at Phase 4.
2. **Individual Vehicle Movement & Behavior Algorithm:**
   - *Planned Contract:* Operates in 1D arc-length space `s` along lane curves and junction connector splines (`sample_at_distance(s)`).
   - *Status:* Awaiting user docs/notes at Phase 4.
3. **User's Rough Junction Formation & Geometry Ideas:**
   - *Status:* To be reviewed and reconciled with our Port + Curb-Intersection Cutback model before Phase 3 coding begins.
