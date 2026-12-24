# Debug & Visual Verification Playbook — interchange3

## Active Debug Scenes
- `src/engine/debug/debug_sandbox.tscn`: Verifies single cubic Bezier curve, `P0..P3` handles, and tangent ticks.
- `src/engine/debug/road_placement_test.tscn`: Verifies lane offsets (`F`/`B` coloring) across `STRAIGHT`, `CURVE`, `S_CURVE` (`1`/`2`/`3` keys).
- `src/engine/debug/snap_placement_sandbox.tscn` *(Primary Active Testbed)*: Verifies `OrbitCamera`, minimizable `Roads`/`Snaps` HUD trays, local snapping, snap-free mid-segment splitting, progressive multi-click placement, `LANE_DRAG`/`UPGRADE`/`FLIP`/`DEMOLISH`, `J` junction + lane-connection overlay, live preview cutbacks & splits, parity-aware lane-block brackets, and Undo/Redo.

## Visual Color Legend (`snap_placement_sandbox`)
- **Yellow line:** Road centerline (`0.0m`) and cutback mouth bars (in `J` overlay)
- **Cyan line / arrow:** Forward (`F`) lane centerline; incoming lane anchors in `J` overlay
- **Orange-Red line / arrow:** Backward (`B`) lane centerline; outgoing lane anchors in `J` overlay
- **Multi-color curves inside junctions (`J` overlay):** Active `default_lane_connections` cubic Beziers, colored per `(from_port -> to_port)` stream
- **Purple diamonds (`J` overlay):** `ConnectionPort` anchor positions (bright purple = offset port, muted purple = centered)
- **Blue / Orange / Mint fill:** Solved `JUNCTION` (blue), `TRANSITION` (orange), and live preview (mint) lane-envelope polygons
- **Mint Green curve / outline:** Live draft placement preview, hovered junction patch outline, and ghost junction boundary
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
- `[ATTACH]` Endpoint resolution mode (`NODE`, `PATCH`, `SNAP_SPLIT`, `BODY_SPLIT`, `NEW_NODE`)
- `[BUILD]` / `[BUILD CLICK]` / `[BUILD COMMIT]` / `[PREVIEW]` Draft progress, debounce guards, and committed segments
- `[LANE DRAG]` / `[UNDO]` / `[REDO]` / `[GRAPH]` Edit operations and graph summaries
- `[DEBUG]` Junction overlay toggle state
- `[WARN]` Rejected micro-segments or degenerate/convex-hull fallback junctions

## Regression Checks & Watchlist
- **Localized world-space degree-2 joins:**
  - Reversed + mirrored equivalent roads (e.g., `FBBBBBF` meeting reversed `BFFFFFB`, or `BBFFFFF` East meeting `FFBBBBB` West) must resolve as seamless `CONTINUATION` (no junction box).
  - Reversed identical-string asymmetric roads (e.g., `BBFFFFF` East meeting `BBFFFFF` West) must form a `TRANSITION` junction.
- **Parallel forks & inner-curb gore clearance:** Flush highway splits (e.g., `FFFFBBB` -> `F` flush-left + `FFFBBB` flush-right) must keep compact symmetric cutbacks without cutting back ~36m or leaving unused gore wedges ("Area X").
- **Non-overlapping stream Beziers:** Curves sharing a start or end lane inside any turning stream must fan cleanly without crossing or hooking back.
- **Mid-segment splits & patch clicks:** Turning off `Lane` and `Segment` snaps and clicking on road asphalt must trigger `BODY_SPLIT`; clicking inside or within `1.25m` of a solved junction patch must trigger `PATCH` attachment.
- **Degree 4+ responsiveness:** Wide multi-lane 4-way+ junctions must solve cleanly without noticeable frame hitching.
- **Short segments (`< 12m`) & UI anchors:** Watch `MIN_REMAINING_SEGMENT_BODY` clamping on short segments, and replace remaining hardcoded HUD panel positions with Godot `Control` right-edge anchors as UI evolves.
