# Debug & Visual Verification Playbook — interchange3

## Active Debug Scenes
- `src/engine/debug/debug_sandbox.tscn`: Verifies single cubic Bezier curve, `P0..P3` handles, and tangent ticks.
- `src/engine/debug/road_placement_test.tscn`: Verifies lane offsets (`F`/`B` coloring) across `STRAIGHT`, `CURVE`, `S_CURVE` (`1`/`2`/`3` keys).
- `src/engine/debug/snap_placement_sandbox.tscn` *(Primary Active Testbed)*: Verifies `OrbitCamera`, minimizable `Roads`/`Snaps` HUD trays, local snapping, progressive multi-click placement, `LANE_DRAG`/`UPGRADE`/`FLIP`/`DEMOLISH`, `J` junction overlay, live preview cutbacks, parity-aware lane-block brackets, and Undo/Redo.

## Visual Color Legend (`snap_placement_sandbox`)
- **Yellow line:** Road centerline (`0.0m`)
- **Cyan line:** Forward (`F`) lane centerline
- **Orange-Red line:** Backward (`B`) lane centerline
- **Mint Green curve / outline:** Live draft placement preview and ghost junction boundary
- **Mint/Emerald bracket with edge ticks:** Parity-aware `LANE_FLUSH_L` / `LANE_FLUSH_R` / `LANE_ALIGN` alignment at cursor
- **Red polygon / fallback:** Degenerate or self-intersecting junction hull (`is_degenerate = true`)
- **Green cross:** Node / `NODE` snap
- **Cyan cross:** `LANE` snap
- **Yellow cross:** `SEGMENT` snap
- **Magenta cross + ray:** `LOCAL_ANGLE` snap
- **Orange cross + ray:** Local `GUIDELINE` snap
- **White cross + Magenta & Orange rays:** Simultaneous `ANGLE+GUIDE` intersection snap

## Console Log Prefixes
- `[MODE]` Active placement mode and click count
- `[SNAP]` / `[SNAP CONFIG]` Active snap transitions and toggle state
- `[GUIDE1]` Captured first-point guideline heading used for click 2
- `[BUILD]` / `[BUILD CLICK]` / `[BUILD COMMIT]` / `[PREVIEW]` Draft progress, debounce guards, and committed segments
- `[LANE DRAG]` / `[UNDO]` / `[REDO]` / `[GRAPH]` Edit operations and graph summaries
- `[DEBUG]` Junction overlay toggle state
- `[WARN]` Rejected micro-segments or degenerate/convex-hull fallback junctions

## Regression Checks & Watchlist
- **Staggered parallel ramps:** Confirm `AJ2` and `AJ3` exit on the same plane without diagonal notches.
- **3rd-leg angle sweep (`j1`–`j9`):** Confirm no bowties, no sudden cutback cliff when crossing gore angles, and curved fillets instead of straight-line collapses.
- **Short segments (`< 12m`) & wide lane drops:** Watch `MIN_REMAINING_SEGMENT_BODY` clamping and validate Phase 4 lane connectors against `boundary_poly`.
- **UI anchors:** Replace any remaining hardcoded panel positions with Godot `Control` right-edge anchors as HUD evolves.
