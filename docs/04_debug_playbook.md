# Debug & Visual Verification Playbook — interchange3

## Active Debug Scenes
- `src/engine/debug/debug_sandbox.tscn`: Phase 0 Bezier curve, `P0..P3` handles, and tangent ticks.
- `src/engine/debug/road_placement_test.tscn`: Phase 1 lane offsets across `STRAIGHT`, `CURVE`, `S_CURVE`.
- `src/engine/debug/snap_placement_sandbox.tscn` *(Primary Active Testbed)*: `OrbitCamera`, minimizable `Roads`/`Snaps` HUD trays, local snapping, snap-free mid-segment splitting, progressive multi-click placement, `LANE_DRAG` (`L`)/`UPGRADE` (`U`)/`FLIP` (`V`)/`DEMOLISH` (`X`), `CONNECTOR` (`C`) live lane-connector, U-turn & conflict editor, `SIGNALS` (`T`) signs, keep-clear, U-turns & regular traffic-light editor + Junction Control Tray, `RULES` (`G`) segment rules overlay (No-Lane-Change), `J` debug overlay, live preview cutbacks & splits, parity-aware lane-block brackets, global Undo/Redo, and **Traffic Simulation** controls (Play/Pause, Reset, Clear, Speed Multiplier, Spawn Rate/Limit, Debug, live vehicle/reservation stats).

## Visual Color Legend (`snap_placement_sandbox`)

### Road & Build Layer
- **Yellow line:** Road centerline (`0.0m`) and cutback mouth bars (`J` overlay)
- **Cyan line / arrow:** Forward (`F`) lane centerline; incoming lane anchors (`J` overlay)
- **Orange-Red line / arrow:** Backward (`B`) lane centerline; outgoing lane anchors (`J` overlay)
- **Solid white lane dividers:** Rendered on multi-lane segments where `RoadSegment.allow_lane_changes == false` (`RULES` / `G` tool)
- **Blue / Orange / Mint fill:** Solved `JUNCTION` (blue), `TRANSITION` (orange), and live preview (mint) lane-envelope polygons
- **Mint Green curve / outline:** Live draft preview, hovered junction patch outline, and ghost junction boundary
- **Mint/Emerald bracket with edge ticks:** Parity-aware `LANE_FLUSH_L` / `LANE_FLUSH_R` / `LANE_ALIGN` alignment at cursor
- **Red polygon / fallback:** Degenerate or self-intersecting junction hull (`is_degenerate = true`)
- **Snap crosses:** Green (`NODE`), Cyan (`LANE`), Yellow (`SEGMENT`), Magenta + ray (`LOCAL_ANGLE`), Orange + ray (`GUIDELINE`), White + dual rays (`ANGLE+GUIDE`)

### Connector Editor (`C`) & Conflict/Reservation Layer
- **Junction border:** Cyan = `DEFAULT` routing; Gold = `CUSTOM` (has `manual_overrides`)
- **Bottom-left Connector Panel:** Shows `Active / Total`, `Sharp -2`, `U-Turn: N` (when U-turns exist), conflict counts, orphan lane warnings, plus `Allow U-Turns` toggle (disabled on `< 2` legs), `Auto-Fill Gaps`, and `Reset to Default`.
- **Solid Sky-Cyan circle:** Incoming Entry lane anchor (white halo on hover/select)
- **Hollow Warm-Amber ring:** Outgoing Exit lane anchor (white halo on hover/snap; dimmed gray if on same port when U-turns are disabled)
- **Small Red dot inside circle/ring:** Orphan lane (0 active connections)
- **Warning badge on non-edited junctions:** Indicates `node.has_orphan_lanes() == true`
- **Cyan-to-Amber gradient ribbon with chevron:** Active lane connector (`active_lane_connections`, including active U-turns)
- **Faint Gray / Violet ribbon:** Inactive lane connector (Violet = `is_sharp_blocked` or inactive optional outer-lane U-turn)
- **Bright Red / Emerald hover ribbon:** Hovered connector (`Red` = click will deactivate; `Emerald` = click will activate)
- **Magenta-to-Orange highlighted ribbons:** Reservation-block preview—every active connector that would be blocked/forced to yield (`blocks_reservation == true`) if a vehicle reserved the currently hovered active connector
- **Red diamond:** `CROSSING` conflict point (enlarged with white rim when part of hovered connector's conflicts)
- **Amber diamond:** `MERGE` conflict point at shared Exit anchor (enlarged with white rim when hovered; `DIVERGE` is counted in the panel but omitted on-map)

### Junction Control & Signal Layer (`T` — Phase 6A/6B/6C/6D-UTurns)
- **Control Tray toggles:** `Lights: ON/OFF`, `Smart (Soon)` placeholder, `Enter Blocked: ON/OFF` (`allow_enter_blocked`), `U-Turns: ON/OFF` (`allow_u_turns`, synced with Connector Editor).
- **Centered single-layer road-leg sign badges:** Slate disc (`NONE` slot when editing), Red/White inverted triangle (`YIELD`), Red/White octagon with white bar (`STOP`), White halo on hover.
- **Roadside 3D traffic-light posts & per-lane stop-bar strips:** Bright Green (`GREEN`), Bright Red (`RED`); split half-green/half-red when a single lane/port serves mixed-state connectors.
- **Edited junction border (`T`):** Amber (`Lights: OFF`) or Mint Green (`Lights: ON`).
- **Edited connector ribbons (`T`):** Bright Green (in selected phase or live `ACTIVE_GREEN`), Cyan/Teal (`Always Green`, remaining Cyan/Teal through `START_BUFFER`), Orange (`! N unassigned` active connector—check this after enabling U-turns on a junction with a custom light plan), dim Red (inactive or `START_BUFFER` regular connectors in deselected live view), dim Gray (unselected regular connectors while editing a phase), Red/Mint hover toggle (active only when a phase or `Always Green` box is selected).
- **Phase box borders (Control Tray):** 2px glowing Bright Green (live active `ACTIVE_GREEN`), 2px glowing Amber (live active `START_BUFFER`), 2px Sky-Blue (selected for curve editing), 1px Gray (inactive).

### Segment Rules Layer (`G` — Phase 6C & 6D)
- **3D No-Lane-Change icon, speed-limit badge & segment outline (`SegmentRulesOverlay`):** Click road segments or use the panel controls to toggle `RoadSegment.allow_lane_changes` (solid white dividers, lateral `RouteGraph` links removed) and set `RoadSegment.speed_limit_kmh` (`Default` = `14.0 m/s` / ~50 km/h, or `30 / 50 / 70 / 90 / 110 / 130 km/h`).

### Traffic Simulation Layer (Phase 5+)
- **Vehicle State Colors:**
  - Free-flowing / cruising / following on segment lanes
  - **Purple:** Active smooth lane change (`DriveState.LANE_CHANGING`)
  - **Bright Green:** Committed & traversing inside a junction connector (`DriveState.IN_JUNCTION`)
  - **Bright Red:** Queue-head vehicle stalled beyond `stuck_display_sec` (`7.0s`) (`DriveState.STUCK`)
- **Traffic HUD Stats (`TrafficSimulation.debug_summary()`):** `Cars`, `Spawned`, `Cleared`, `LC` (lane changes), `Res` (active junction reservations), `AltExit` (spillback alternate-exit switches), `DL` (deadlock recoveries), `OD` (valid origin-destination pairs).

## Console Log Prefixes
- `[MODE]`, `[SNAP]`, `[SNAP CONFIG]`, `[GUIDE1]`, `[ATTACH]`, `[BUILD]`, `[BUILD CLICK]`, `[BUILD COMMIT]`, `[PREVIEW]`
- `[LANE DRAG]`, `[UNDO]`, `[REDO]`, `[GRAPH]`, `[CONNECTOR]`, `[CONTROL]`, `[RULES]`, `[DEBUG]`, `[WARN]`
- `[TRAFFIC]`, `[TRAFFIC GRAPH]` RouteGraph rebuild summary (`ValidOD`, `Kept`, `Dropped` vehicles on live edits)
- `[DEADLOCK RECOVERY]` Targeted queue-head fallback triggers (`mid-merge force-crawl`, `stalled-merge recovery`, `in-junction nudge`, `stalled-junction nudge`, `queue-head nudge`, plus strike count)
- `[TEST 6]` Phase 6 headless sign/signal/control test output

## Automated Headless Tests
- `src/tests/test_phase5a_routing.gd`: Base A* routing, mirrored/reversed continuation mapping, mandatory lane-change routing, shortest-path optimality, and manual override rerouting/dead-ends.
- `src/tests/test_phase5b_simulation.gd`: Core 1D arc-length movement, lane changing, live-edit preservation, zipper merges/spawn cap, and 120+ vehicle high-volume tick performance (must stay well under `16.6ms` avg).
- `src/tests/test_phase5c_reservations.gd`: Two-stage junction reservations, zero cross-connector double-locks (`has_conflicting_double_lock()`), straight-over-turn priority, FIFO arbitration, early per-conflict release, spillback checks, and live-edit safety.
- `src/tests/test_phase6_signals.gd`: Yield/Stop priority + conflict-free bypass + `apply_unconflicted_always_green()`, All-Way `STOP` strict FIFO + halt dwell, 4-phase regular light cycling + `START_BUFFER` + `Always Green` + zero `STUCK` on `RED` + 24-car drain, instant-RED dilemma grace + opposing `RED` hold, unassigned-connector detection, snapshot round-trip, auto-reset on leg demolish, and Undo/Redo restoration.
- `src/tests/test_phase6c_controls.gd`: Keep-Clear override + Case 3 leader-gap no-telescoping guard, open sibling-exit preference when Keep-Clear is ON, No-Lane-Change enforcement, and persistence across segment split, snapshot, and Undo/Redo.

## Regression Checks & Watchlist
- **Localized world-space degree-2 joins & flush mouth borders:** Seamless `CONTINUATION` on mirrored/reversed roads; razor-straight mouths with zero miter spikes.
- **Zero wrong-lane spawn bursts:** Vehicles spawn strictly on direct (`0`-extra-LC) lanes and defer cleanly when busy, alternating round-robin across equally open direct lanes.
- **No lane-change corner-clipping:** Swept-corridor check (`start_s` + predicted `end_s`), midpoint zipper clearance, and `85%` departed-lane dual occupancy prevent rear/front bumper overlaps during merges.
- **Mixed-destination queue discharge:** Queued followers roll smoothly behind committed leaders even when exiting onto different (non-conflicting) junction connectors.
- **Signal legal-wait safety (Verified in `test_phase6_signals.gd`):** Vehicles legally stopped on `RED` (`is_signal_held`) or dwelling at `STOP` (`is_stop_dwelling`) must stay free of `stuck_timer`, `STUCK` display, and deadlock recovery.
- **Keep-Clear & No-Lane-Change (Verified in `test_phase6c_controls.gd`):** Queued vehicles inside a Keep-Clear junction never telescope; No-Lane-Change persists across mid-segment splits and Undo/Redo.
- **Opt-In U-Turns & Variable Speed Limits (Phase 6D):**
  - Vehicles take U-turns (`u_turn_max_speed = 4.2`, `route_u_turn_penalty_sec = 6.0`) when needed to reach a distinct destination endpoint (`S1 != S2`); `origin == destination` loops intentionally do not spawn. Verify newly enabled U-turns on custom signal plans are assigned to a phase or `Always Green`.
  - Confirm `split_segment_at_t()` carries `speed_limit_kmh` onto both split halves and `_sample_effective_speed_limit()` decelerates smoothly from `130 km/h` into `30 km/h` ramps and U-turns.
  - **Open 6D Watchlist:** `_compute_approach_distances()` still caps `d_approach = 38.0m` (~59 km/h) and `d_commit = 16.0m` (~46 km/h). Verify `130 km/h` -> steady `RED` / `STOP` braking and add `test_phase6d_*.gd` before closing Phase 6D completely.
- **Performance budget:** High-volume Test 5B must remain well below `16.6ms`/tick across all Phase 6E additions.
- **Phase 6E Watchlist:** Scale merge lengths (~1.8×) and spawn clearance (`v.length + 3.5m`), and confirm 9.5m trucks never deadlock at short exit ramps.
