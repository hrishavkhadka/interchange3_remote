### `docs/04_debug_playbook.md`

```markdown
# Debug & Visual Verification Playbook — interchange3

## Active Debug Scenes
- `src/engine/debug/debug_sandbox.tscn`: Verifies single cubic Bezier curve, `P0..P3` handles, and tangent ticks.
- `src/engine/debug/road_placement_test.tscn`: Verifies lane offsets (`F`/`B` coloring) across `STRAIGHT`, `CURVE`, `S_CURVE` (`1`/`2`/`3` keys).
- `src/engine/debug/snap_placement_sandbox.tscn` *(Primary Active Testbed)*: Verifies `OrbitCamera`, minimizable `Roads`/`Snaps` HUD trays, local snapping, progressive multi-click placement, and right-click step-back.

## Visual Color Legend (`snap_placement_sandbox`)
- **Yellow line:** Road centerline (`0.0m`)
- **Cyan line:** Forward (`F`) lane centerline
- **Orange-Red line:** Backward (`B`) lane centerline
- **Mint Green curve:** Live draft placement preview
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
- `[BUILD]` / `[PREVIEW]` Draft click progress, step-back, and committed segments
- `[WARN]` Rejected micro-segments or degenerate input

## Known Technical Debt / Watchlist
- Migrate `_nodes`/`_segments` dictionaries in `snap_placement_sandbox.gd` into `RoadGraph` before implementing junctions.
- Replace hardcoded `_snap_panel.position` with Godot `Control` right-edge anchors.
- Add minimum bend-radius guard for wide roads (`FFFFBBB`) to prevent inner-edge self-intersection.
