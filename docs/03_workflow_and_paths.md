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
6. **Proactive Review:** Flag subpar architectural decisions, edge cases, or technical debt early.
7. **Verify File Paths:** Before modifying an existing script, confirm exact subfolder names under `src/core/` (`roads/`, `junctions/`, `routing/`, `traffic/`).

## Standard Commit Routine (PowerShell)
```powershell
Set-Location -Path "D:\interchange_versions\interchange3"
git status
git add .
git commit -m "<type>(<scope>): <concise description>"
git push origin main
