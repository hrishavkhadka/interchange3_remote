# Debug & Visual Verification Playbook — interchange3

## Active Debug Scenes
- `src/engine/debug/debug_sandbox.tscn`: Phase 0 Bezier curve, `P0..P3` handles, and tangent ticks.
- `src/engine/debug/road_placement_test.tscn`: Phase 1 lane offsets across `STRAIGHT`, `CURVE`, `S_CURVE`.
- `src/engine/debug/snap_placement_sandbox.tscn` *(Primary Active Testbed)*: `OrbitCamera`, minimizable `Roads`/`Snaps` HUD trays, local snapping, snap-free mid-segment splitting, progressive multi-click placement, `LANE_DRAG`/`UPGRADE`/`FLIP`/`DEMOLISH`, `CONNECTOR` (`C`) live lane-connector & conflict editor, `J` debug overlay, live preview cutbacks & splits, parity-aware lane-block brackets, global Undo/Redo, and **Traffic Simulation** controls (Play/Pause, Reset, Speed Multiplier, live vehicle/reservation stats).

## Visual Color Legend (`snap_placement_sandbox`)

### Road & Build Layer
- **Yellow line:** Road centerline (`0.0m`) and cutback mouth bars (`J` overlay)
- **Cyan line / arrow:** Forward (`F`) lane centerline; incoming lane anchors (`J` overlay)
- **Orange-Red line / arrow:** Backward (`B`) lane centerline; outgoing lane anchors (`J` overlay)
- **Blue / Orange / Mint fill:** Solved `JUNCTION` (blue), `TRANSITION` (orange), and live preview (mint) lane-envelope polygons
- **Mint Green curve / outline:** Live draft preview, hovered junction patch outline, and ghost junction boundary
- **Mint/Emerald bracket with edge ticks:** Parity-aware `LANE_FLUSH_L` / `LANE_FLUSH_R` / `LANE_ALIGN` alignment at cursor
- **Red polygon / fallback:** Degenerate or self-intersecting junction hull (`is_degenerate = true`)
- **Snap crosses:** Green (`NODE`), Cyan (`LANE`), Yellow (`SEGMENT`), Magenta + ray (`LOCAL_ANGLE`), Orange + ray (`GUIDELINE`), White + dual rays (`ANGLE+GUIDE`)

### Connector Editor (`C`) & Conflict/Reservation Layer
- **Junction border:** Cyan = `DEFAULT` routing; Gold = `CUSTOM` (has `manual_overrides`)
- **Solid Sky-Cyan circle:** Incoming Entry lane anchor (white halo on hover/select)
- **Hollow Warm-Amber ring:** Outgoing Exit lane anchor (white halo on hover/snap; dimmed gray if on same port during drag)
- **Small Red dot inside circle/ring:** Orphan lane (0 active connections)
- **Warning badge on non-edited junctions:** Indicates `node.has_orphan_lanes() == true`
- **Cyan-to-Amber gradient ribbon with chevron:** Active lane connector (`active_lane_connections`)
- **Faint Gray / Violet ribbon:** Inactive lane connector (Violet = `is_sharp_blocked`)
- **Bright Red / Emerald hover ribbon:** Hovered connector (`Red` = click will deactivate; `Emerald` = click will activate)
- **Magenta-to-Orange highlighted ribbons:** Reservation-block preview—every active connector that would be blocked/forced to yield (`blocks_reservation == true`) if a vehicle reserved the currently hovered active connector
- **Red diamond:** `CROSSING` conflict point (enlarged with white rim when part of hovered connector's conflicts)
- **Amber diamond:** `MERGE` conflict point at shared Exit anchor (enlarged with white rim when hovered; `DIVERGE` is counted in the panel but omitted on-map)

### Traffic Simulation Layer (Phase 5)
- **Vehicle State Colors:**
  - Free-flowing / cruising / following on segment lanes
  - **Purple:** Active smooth lane change (`DriveState.LANE_CHANGING`)
  - **Bright Green:** Committed & traversing inside a junction connector (`DriveState.IN_JUNCTION`)
  - **Bright Red:** Queue-head vehicle stalled beyond `stuck_display_sec` (`7.0s`) (`DriveState.STUCK`)
- **Traffic HUD Stats (`TrafficSimulation.debug_summary()`):** `Cars`, `Spawned`, `Cleared`, `LC` (lane changes), `Res` (active junction reservations), `AltExit` (spillback alternate-exit switches), `DL` (deadlock recoveries), `OD` (valid origin-destination pairs).

## Console Log Prefixes
- `[MODE]`, `[SNAP]`, `[SNAP CONFIG]`, `[GUIDE1]`, `[ATTACH]`, `[BUILD]`, `[BUILD CLICK]`, `[BUILD COMMIT]`, `[PREVIEW]`
- `[LANE DRAG]`, `[UNDO]`, `[REDO]`, `[GRAPH]`, `[CONNECTOR]`, `[DEBUG]`, `[WARN]`
- `[TRAFFIC GRAPH]` RouteGraph rebuild summary (`ValidOD`, `Kept`, `Dropped` vehicles on live edits)
- `[DEADLOCK RECOVERY]` Targeted queue-head fallback triggers (`mid-merge force-crawl`, `stalled-merge recovery`, `in-junction nudge`, `stalled-junction nudge`, `queue-head nudge`, plus strike count)

## Automated Headless Tests
- `src/tests/test_phase5b_simulation.gd`: Core 1D arc-length movement, lane changing, live-edit preservation, and 120+ vehicle high-volume tick performance (must stay well under `16.6ms` avg).
- `src/tests/test_phase5c_reservations.gd`: Two-stage junction reservations, zero cross-connector double-locks (`has_conflicting_double_lock()`), straight-over-turn priority, FIFO arbitration, early per-conflict release, spillback checks, and anti-starvation fairness.

## Regression Checks & Watchlist
- **Localized world-space degree-2 joins & flush mouth borders:** Seamless `CONTINUATION` on mirrored/reversed roads; razor-straight mouths with zero miter spikes.
- **Zero wrong-lane spawn bursts:** Vehicles spawn strictly on direct (`0`-extra-LC) lanes and defer cleanly when busy, alternating round-robin across equally open direct lanes.
- **No lane-change corner-clipping:** Swept-corridor check (`start_s` + predicted `end_s`), midpoint zipper clearance, and `85%` departed-lane dual occupancy prevent rear/front bumper overlaps during merges.
- **Mixed-destination queue discharge:** Queued followers roll smoothly behind committed leaders even when exiting onto different (non-conflicting) junction connectors.
- **No unintended deadlock recovery on legal stops (Phase 6 Watchlist!):** Once traffic signals are added, vehicles legally stopped at a RED light MUST NOT turn `STUCK` (red) or trigger `[DEADLOCK RECOVERY]` Case 4!
- **Performance budget:** High-volume Test 5B must remain well below `16.6ms`/tick after adding Phase 6 signal evaluation.
