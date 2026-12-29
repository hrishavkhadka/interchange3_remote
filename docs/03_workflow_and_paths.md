# Workflow, Paths & Commands — interchange3

- **Local Repo Path:** `D:\interchange_versions\interchange3`
- **Git Remote:** `https://github.com/hrishavkhadka/interchange3_remote.git`
- **Primary Branch:** `main`
- **Shell:** Windows PowerShell
- **Engine:** Godot 4.8-stable (GDScript)

## Established Collaboration Rules
1. **PowerShell Only:** All shell commands must work natively in Windows PowerShell (`Set-Location`, `New-Item -ItemType Directory -Force`, etc.).
2. **Godot UI First:** Create `.tscn` scenes, node hierarchies, and project settings in the Godot Editor UI whenever cleaner than raw text.
3. **Copy-Paste Code Delivery (No `.patch` Files):**
   - Short files: output full file.
   - Longer files: output **complete functions** (never partial snippets) with exact file path and placement instructions.
4. **Strict Typing Always:** Never rely on untyped `:=` inference on Variant returns, dictionary lookups, or `round()`/`clamp()`.
5. **Step-by-Step Visible Debugging:** Every feature includes both terminal `[TAG]` logs and 3D visual overlays so nothing is black-boxed.
6. **Proactive Review:** Flag subpar architectural decisions, edge cases, or technical debt early—especially preferring independent per-vehicle local decision making over heavy global orchestration whenever practical.
7. **Verify File Paths & Read Current Code First:** Before modifying an existing script, confirm exact subfolder names under `src/core/` (`roads/`, `junctions/`, `routing/`, `traffic/`) and ask the user for the current file if not in context.

## Headless Verification Commands (PowerShell)
Run `godot --headless --import` whenever new `class_name` scripts are added, then run the test suites after core traffic, routing, or junction control changes:
```powershell
Set-Location -Path "D:\interchange_versions\interchange3"
godot --headless --import
godot --headless --script res://src/tests/test_phase5a_routing.gd
godot --headless --script res://src/tests/test_phase5b_simulation.gd
godot --headless --script res://src/tests/test_phase5c_reservations.gd
godot --headless --script res://src/tests/test_phase6_signals.gd
godot --headless --script res://src/tests/test_phase6c_controls.gd
