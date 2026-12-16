# Workflow, Paths & Commands — interchange3

- **Local Repo Path:** `D:\interchange_versions\interchange3`
- **Git Remote:** `https://github.com/hrishavkhadka/interchange3_remote.git`
- **Primary Branch:** `main`
- **Shell:** Windows PowerShell

## Preferences & Rules
- Use **PowerShell-compatible commands** (`New-Item`, `git ...`, etc.).
- Build **scenes (`.tscn`), node hierarchies, and project settings in the Godot Editor UI** whenever possible; write code in `.gd` files.
- Keep `src/core/` free of heavy scene dependencies so geometry, road types, and placement logic stay easy to inspect, test, and share across chats.

## Standard Step Workflow
1. AI provides `.gd` files / doc updates / optional `.patch` + PowerShell & Godot UI steps.
2. User saves files in `D:\interchange_versions\interchange3` and sets up/runs in Godot.
3. User checks terminal output + 3D visual debug lines and reports what works or looks off.
