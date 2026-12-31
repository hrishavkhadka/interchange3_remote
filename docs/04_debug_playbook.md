# Debug & Visual Verification Playbook — interchange3

## Active Debug Scenes
- `src/engine/debug/debug_sandbox.tscn`: Phase 0 Bezier curve, `P0..P3` handles, and tangent ticks.
- `src/engine/debug/road_placement_test.tscn`: Phase 1 lane offsets across `STRAIGHT`, `CURVE`, `S_CURVE`.
- `src/engine/debug/snap_placement_sandbox.tscn` *(Primary Active Testbed)*: `OrbitCamera` (with text-input focus guard), minimizable `Roads`/`Snaps`/`Map Saves` HUD trays, continuous local snapping, snap-free mid-segment splitting, progressive multi-click placement, `LANE_DRAG` (`L`)/`UPGRADE` (`U`)/`FLIP` (`V`)/`DEMOLISH` (`X`), `CONNECTOR` (`C`) live lane-connector, U-turn, conflict & junction-preset editor, `SIGNALS` (`T`) signs, keep-clear, U-turns, regular traffic-light & junction-preset editor + Junction Control Tray, `RULES` (`G`) segment rules overlay (No-Lane-Change & Variable Speed Limits), `J` debug overlay, fast live preview cutbacks & splits (`clone_for_preview()` + Step 4C curb-fillet), parity-aware lane-block brackets, global Undo/Redo, and **Traffic Simulation** controls (Play/Pause, Reset, Clear, Speed Multiplier, Spawn Rate/Limit, Debug, live vehicle/reservation stats).

## Visual Color Legend (`snap_placement_sandbox`)

### Road & Build Layer
- **Yellow line:** Road centerline (`0.0m`) and cutback mouth bars (`J` overlay)
- **Cyan line / arrow:** Forward (`F`) lane centerline; incoming lane anchors (`J` overlay)
- **Orange-Red line / arrow:** Backward (`B`) lane centerline; outgoing lane anchors (`J` overlay)
- **Solid white lane dividers:** Rendered on multi-lane segments where `RoadSegment.allow_lane_changes == false` (`RULES` / `G` tool)
- **Blue / Orange / Mint fill:** Solved `JUNCTION` (blue, including fused compound hosts), `TRANSITION` (orange), and live preview (mint) polygons
- **Mint Green curve / outline:** Live draft preview, hovered junction patch outline, and ghost junction boundary
- **Mint/Emerald bracket with edge ticks:** Parity-aware `LANE_FLUSH_L` / `LANE_FLUSH_R` / `LANE_ALIGN` alignment at cursor
- **Red polygon / fallback:** Degenerate or self-intersecting junction hull (`is_degenerate = true`)
- **Snap crosses:** Green (`NODE`), Cyan (`LANE`), Yellow (`SEGMENT`), Magenta + ray (`LOCAL_ANGLE`), Orange + ray (`GUIDELINE`), White + dual rays (`ANGLE+GUIDE`)

### Connector Editor (`C`) & Conflict/Reservation Layer
- **Junction border:** Cyan = `DEFAULT` routing; Gold = `CUSTOM` (has `manual_overrides`)
- **Bottom-left Connector Panel:** Shows `Active / Total`, `Sharp -2`, `U-Turn: N` (when U-turns exist), conflict counts, orphan lane warnings, plus `Allow U-Turns` toggle (disabled on `< 2` effective legs), `Auto-Fill Gaps`, `Reset to Default`, and **Junction Presets** row (`Save`, `Del`, `[ok]`/`[x]` compatibility dropdown using `get_effective_port_ids()`, Scope defaulting to `Lanes Only`, `Apply`, live `Rotate` & `Flip` with single-step Undo).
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

### Junction Control & Signal Layer (`T` — Phase 6A–6D)
- **Control Tray toggles & presets:** `Lights: ON/OFF`, `Smart (Soon)` placeholder, `Enter Blocked: ON/OFF` (`allow_enter_blocked`), `U-Turns: ON/OFF` (`allow_u_turns`, synced with Connector Editor), plus **Junction Presets** row (`Save`, `Del`, `[ok]`/`[x]` fit markers over effective ports, Scope defaulting to `Both`, `Apply`, live `Rotate` & `Flip` with single-step Undo; status shows `Fit k/N [Flip] *` while live session is active).
- **Centered single-layer road-leg sign badges:** Slate disc (`NONE` slot when editing), Red/White inverted triangle (`YIELD`), Red/White octagon with white bar (`STOP`), White halo on hover.
- **Roadside 3D traffic-light posts & per-lane stop-bar strips:** Bright Green (`GREEN`), Bright Red (`RED`); split half-green/half-red when a single lane/port serves mixed-state connectors.
- **Edited junction border (`T`):** Amber (`Lights: OFF`) or Mint Green (`Lights: ON`).
- **Edited connector ribbons (`T`):** Bright Green (in selected phase or live `ACTIVE_GREEN`), Cyan/Teal (`Always Green`, remaining Cyan/Teal through `START_BUFFER`), Orange (`! N unassigned` active connector—check this after enabling U-turns on a junction with a custom light plan), dim Red (inactive or `START_BUFFER` regular connectors in deselected live view), dim Gray (unselected regular connectors while editing a phase), Red/Mint hover toggle (active only when a phase or `Always Green` box is selected).
- **Phase box borders (Control Tray):** 2px glowing Bright Green (live active `ACTIVE_GREEN`), 2px glowing Amber (live active `START_BUFFER`), 2px Sky-Blue (selected for curve editing), 1px Gray (inactive).

### Map Saves Tray & Text-Input Focus Ergonomics
- **Map Saves Tray (Right side under Snaps, minimized by default as `Saves Tray`):** Save, load, delete, and refresh JSON maps in `user://saves/` with full graph, rules, controls, sim settings, and camera framing.
- **Text Focus Guard:** While any `LineEdit` or `TextEdit` is focused (Save name, Preset name, Phase name, Custom road pattern, SpinBox), `W/A/S/D/Q/E/R/F/T/G` camera movement and sandbox hotkeys are disabled. Left/right-clicking the 3D map or pressing `Escape` releases focus cleanly without placing a road or toggling anything.

### Segment Rules Layer (`G` — Phase 6C & 6D)
- **3D No-Lane-Change icon, speed-limit badge & segment outline (`SegmentRulesOverlay`):** Click visible road segments or use the panel controls to toggle `RoadSegment.allow_lane_changes` (solid white dividers, lateral `RouteGraph` links removed) and set `RoadSegment.speed_limit_kmh` (`Default` = `14.0 m/s` / ~50 km/h, or `30 / 50 / 70 / 90 / 110 / 130 km/h`). Swallowed spillover/compound internal stubs are skipped.

### Traffic Simulation Layer (Phase 5+)
- **Vehicle State Colors:**
  - Free-flowing / cruising / following on segment lanes
  - **Purple:** Active smooth lane change (`DriveState.LANE_CHANGING`)
  - **Bright Green:** Committed & traversing inside a junction connector (`DriveState.IN_JUNCTION`)
  - **Bright Red:** Queue-head vehicle stalled beyond `stuck_display_sec` (`7.0s`) (`DriveState.STUCK`)
- **Traffic HUD Stats (`TrafficSimulation.debug_summary()`):** `Cars`, `Spawned`, `Cleared`, `LC` (lane changes), `Res` (active junction reservations), `AltExit` (spillback alternate-exit switches), `DL` (deadlock recoveries), `OD` (valid origin-destination pairs).

## Console Log Prefixes
- `[MODE]`, `[SNAP]`, `[SNAP CONFIG]`, `[GUIDE1]`, `[ATTACH]`, `[BUILD]`, `[BUILD CLICK]`, `[BUILD COMMIT]`, `[PREVIEW]`
- `[LANE DRAG]`, `[UNDO]`, `[REDO]`, `[GRAPH]`, `[CONNECTOR]`, `[CONTROL]`, `[RULES]`, `[SAVE]`, `[LOAD]`, `[PRESET]`, `[DEBUG]`, `[WARN]`
- `[TRAFFIC]`, `[TRAFFIC GRAPH]` RouteGraph rebuild summary (`ValidOD`, `Kept`, `Dropped` vehicles on live edits)
- `[DEADLOCK RECOVERY]` Targeted queue-head fallback triggers (`mid-merge force-crawl`, `stalled-merge recovery`, `short-overshoot merge recovery`, `mouth-overshoot lane step`, `in-junction nudge`, `stalled-junction nudge`, `queue-head nudge`, plus strike count)
- `[TEST 6]`, `[TEST A]`, `[TEST B]` Headless regression test output

## Automated Headless Tests (8 Passing Suites)
Remember to set the PowerShell alias first:
`Set-Alias godot 'D:\Godot_v4.8-stable_win64.exe\Godot_v4.8-stable_win64_console.exe'`

- `src/tests/test_save_load_presets.gd`: Full map JSON round-trip (segment rules, junction overrides, signs, U-turns, keep-clear, custom light plans, sim/camera metadata), post-load ID counter continuity, traffic sim sanity on loaded graph, stripped legacy JSON compatibility, 90° rotated + reversed-road junction preset application & independence, mirrored 3-way T-junction preset, and scope isolation (`Lanes Only` vs `Signals Only`).
- `src/tests/test_phase5a_routing.gd`: Base A* routing, mirrored/reversed continuation mapping, mandatory lane-change routing, shortest-path optimality, and manual override rerouting/dead-ends.
- `src/tests/test_phase5b_simulation.gd`: Core 1D arc-length movement, lane changing, live-edit preservation, zipper merges/spawn cap, and 120+ vehicle high-volume tick performance (must stay well under `16.6ms` avg; close heavy apps/Godot editor if CPU contention causes a timing flake).
- `src/tests/test_phase5c_reservations.gd`: Two-stage junction reservations, zero cross-connector double-locks (`has_conflicting_double_lock()`), straight-over-turn priority, FIFO arbitration, early per-conflict release, spillback checks, and live-edit safety.
- `src/tests/test_phase6_signals.gd`: Yield/Stop priority + conflict-free bypass + `apply_unconflicted_always_green()`, All-Way `STOP` strict FIFO + halt dwell, 4-phase regular light cycling + `START_BUFFER` + `Always Green` + zero `STUCK` on `RED` + 24-car drain, instant-RED dilemma grace + opposing `RED` hold, unassigned-connector detection, snapshot round-trip, auto-reset on leg demolish, and Undo/Redo restoration.
- `src/tests/test_phase6c_controls.gd`: Keep-Clear override + Case 3 leader-gap no-telescoping guard, open sibling-exit preference when Keep-Clear is ON, No-Lane-Change enforcement, and persistence across segment split, snapshot, and Undo/Redo.
- `src/tests/test_milestone_a_spillover.gd`: Non-destructive cutback spillover across close degree-2 `CONTINUATION` nodes without curve distortion, swallowed segment/node flags, traffic routing continuity, and clean restoration when legs are demolished.
- `src/tests/test_milestone_b_compound.gd`: 8 tests covering staggered T-junction fusion & un-fusion, angled leg encroachment fusion, strict 3-node compound cap & reverse build-order invariance, compound + continuation spillover, pure-4-way <-> fused-4-way preset interoperability (and 3-way rejection), NetworkSerializer JSON save/load & snapshot undo/redo round-trip on customized compounds, 3-node host re-election & re-clustering on demolish, and mixed-width one-way highway ramp weaving compounds.

## Regression Checks & Watchlist
- **Localized world-space degree-2 joins & flush mouth borders:** Seamless `CONTINUATION` on mirrored/reversed roads; razor-straight mouths with zero miter spikes; `< 30°` endpoint-tangent sharp-turn blocking on S-curves.
- **Continuous long-segment snapping:** Sweeping cursor along 300+ m segments must stay continuously snapped (`LANE` / `SEGMENT`) with zero discrete-point gaps.
- **Spillover & Compound Junction invariants (Milestones A & B):** Always read external legs via `node.get_effective_port_ids()` (never raw `node.port_ids` on user-facing/preset/autofill logic); verify strict 3-node cap, build-order invariance, non-destructive un-fusion, and selection redirection to `compound_host_id` when editing.
- **Live drag preview FPS:** Keep `is_preview_graph` skipping Steps 4A/4B (`_build_all_lane_connections` + Clipper lane-envelope unions) and using `RoadGraph.clone_for_preview()`.
- **Zero wrong-lane spawn bursts & early pre-ramp merges:** Spawn filtering counts total route `lane_changes`; A* penalizes short-segment merges so cars align early on long highways; `_try_switch_to_open_exit_connector()` never jumps into an adjacent lane that adds extra mandatory merges.
- **High-speed (`130 km/h`) smooth braking:** `_sample_effective_speed_limit()` and `_find_upcoming_red_or_stop_dist()` decelerate vehicles smoothly past upstream exit ramps for steady `RED` lights, `STOP` signs, slow ramps, and downstream mandatory-LC deadlines.
- **Signal legal-wait safety (`test_phase6_signals.gd`):** Vehicles legally stopped on `RED` (`is_signal_held`) or dwelling at `STOP` (`is_stop_dwelling`) must stay free of `stuck_timer`, `STUCK` display, and deadlock recovery.
- **Save/Load & Junction Preset integrity (`test_save_load_presets.gd` & `test_milestone_b_compound.gd`):** Re-verify whenever new fields are added to `RoadSegment`, `JunctionNode`, or `ConnectionPort`; all new fields must serialize in `to_dict()` / `from_dict()` with safe `.get(..., default)` fallbacks, and live `Rotate`/`Flip` sessions must stay single-step undoable.
- **Performance budget:** High-volume Test 5B must remain well below `16.6ms`/tick across all future additions.
