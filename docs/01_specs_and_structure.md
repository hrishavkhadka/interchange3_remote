# Technical Specifications, Requirements & Project Structure — interchange3

## 1. Core Vision
- Offline 3D road, junction, and interchange puzzle game (Poly Bridge level structure + Cities: Skylines 2 network/Move-It feel + Highways and Co. lane-drag & offset ergonomics).
- Includes a level editor from early stages for building and testing puzzle challenges and reproducing edge cases.

## 2. Coordinate & Development Rules
- **Phase 1–2 (2D-first):** Ground plane is `Y = 0.0`, horizontal plane is `(X, Z)`. Keep vertical elevation (`Y` offsets/grades/bridges) deferred until core curves, snapping, offset ports, junction polygons, and lane routing work cleanly on flat ground.
- **Separation of Concerns:** `src/core/` holds pure data, math, graph, snapping, junction, routing, traffic, and level logic. `src/engine/` handles 3D meshes, cameras, input tools, Move-It gizmos, UI, and debug overlays.

## 3. Key Feature Requirements
1. **Road Types:** From 1-lane one-way (`F`, `B`) to wide multilane one-way or two-way, symmetric or asymmetric (e.g., `FFFFBBB`), plus irregular/custom sequences (`BF`, `FFBF`) and a custom road builder.
2. **Snapping:** Modes for Node, Segment, Lane, Guidelines, Angle, plus an `All` toggle, resolved via an explicit priority hierarchy.
3. **4-Point Bezier Curves:** Roads use cubic Bezier curves with 4 control points (`P0` start anchor, `P1` start handle, `P2` end handle, `P3` end anchor) and 3 build modes: Straight, Curve, and S-Curve.
4. **Move-It Tool:** Manipulate node/anchor positions, `Y` height (when enabled), Bezier handle positions/magnitudes, and connection ports.
5. **Offset Connections & Junctions:** Explicit `ConnectionPort` entities separate from `JunctionNode` center so roads can connect offset to junctions or merge along segments.
6. **Lane Connectors & Traffic:** Custom default lane-connector generator + manual Lane Connector tool + custom vehicle movement algorithm.
7. **Editing Tools:** Upgrade/downgrade road type, reverse/flip direction, demolish/bulldoze, and Undo/Redo.

## 4. Folder Layout
- `docs/`: Project specs, architecture, workflow, debug notes, algorithm notes.
- `src/core/`: Pure logic modules (`math`, `roads`, `snapping`, `junctions`, `routing`, `traffic`, `levels`).
- `src/engine/`: Godot scene scripts, tools, debug drawers, level editor.
- `src/tests/`: Verification scripts/scenes.
- `patches/`: Saved `.patch` diffs when needed.
