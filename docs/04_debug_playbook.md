# Debug & Visual Verification Playbook — interchange3

## Active Debug Scenes
- `src/engine/debug/debug_sandbox.tscn`: Phase 0 Bezier curve, `P0..P3` handles, and tangent ticks.
- `src/engine/debug/road_placement_test.tscn`: Phase 1 lane offsets across `STRAIGHT`, `CURVE`, `S_CURVE`.
- `src/engine/debug/snap_placement_sandbox.tscn` *(Primary Active Testbed)*: `OrbitCamera`, minimizable `Roads`/`Snaps` HUD trays, local snapping, snap-free mid-segment splitting, progressive multi-click placement, `LANE_DRAG`/`UPGRADE`/`FLIP`/`DEMOLISH`, `CONNECTOR` (`C`) live lane-connector & conflict editor, `J` debug overlay, live preview cutbacks & splits, parity-aware lane-block brackets, and global Undo/Redo.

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
- **Amber diamond:** `MERGE` conflict point at shared Exit anchor (enlarged with white rim when hovered; `DIVERGE` is counted in the panel but omitted on-map to keep Entry circles unobstructed)

## Console Log Prefixes
- `[MODE]` Active placement mode and click count
- `[SNAP]` / `[SNAP CONFIG]` Active snap transitions and synced toggle state
- `[GUIDE1]` Captured first-point guideline heading used for click 2
- `[ATTACH]` Endpoint resolution mode (`NODE`, `PATCH`, `SNAP_SPLIT`, `BODY_SPLIT`, `NEW_NODE`)
- `[BUILD]` / `[BUILD CLICK]` / `[BUILD COMMIT]` / `[PREVIEW]` Draft progress, debounce guards, and committed segments
- `[LANE DRAG]` / `[UNDO]` / `[REDO]` / `[GRAPH]` Edit operations and graph summaries
- `[CONNECTOR]` Connector toggles, resets, and orphan autofills
- `[DEBUG]` Junction overlay toggle state
- `[WARN]` Rejected micro-segments or degenerate/convex-hull fallback junctions

## Regression Checks & Watchlist
- **Localized world-space degree-2 joins:** Reversed + mirrored equivalent roads (`FBBBBBF` + reversed `BFFFFFB`) resolve as seamless `CONTINUATION`; reversed flow-colliding roads (`BBFFFFF` + reversed `BBFFFFF`) resolve as `TRANSITION`.
- **Flush mouth borders:** Junction borders along every cutback mouth (including skewed/curved legs and wide roads) must be razor-straight with zero miter teeth or jagged spikes.
- **No merge/diverge interior crossings & smooth exit tangents:** Merging curves sharing an Exit ring and diverging curves sharing an Entry circle must never cross mid-junction, and skewed turns into narrow exits must arrive smoothly tangent without hooking sharply at the ring.
- **Reservation hover preview & live counts:** Hovering an active connector in `C` mode must highlight only truly conflicting (`CROSSING`/`MERGE`) paths in magenta; toggling any conflicting connector OFF must update diamonds and panel counts immediately.
- **Stateless override persistence:** Custom overrides must survive unrelated edits/Undo/Redo, auto-prune when an edited leg removes a lane, and revert to `DEFAULT` automatically if manually toggled back to the default state.
- **Snap toggles:** Clicking `All` vs individual mode buttons must stay strictly in sync with `_snap_config` and button labels.
- **Degree 4+ preview responsiveness:** Hovering near complex 4-way+ junctions in `BUILD` mode must remain smooth (`is_preview_graph` skips routing & conflict solving).
