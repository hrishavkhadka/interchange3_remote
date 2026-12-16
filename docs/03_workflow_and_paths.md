# Workflow, Paths & Commands — interchange3

- **Local Repo Path:** `D:\interchange_versions\interchange3`
- **Git Remote:** `https://github.com/hrishavkhadka/interchange3_remote.git`
- **Primary Branch:** `main`

## Standard Step Workflow
1. AI provides file contents or `.patch` diff + copy-paste commands.
2. User applies files/patch in `D:\interchange_versions\interchange3`.
3. User runs Godot scene / headless checks and inspects terminal logs + visual 3D debug overlays.
4. User reports visual/log observations (or pastes algorithm docs/chats when requested) before moving to the next step.

## Cross-Chat Handoff Rule
- Keep `docs/` and `src/` updated in Git.
- When switching chats or offloading a standalone algorithm/math task to another model, pass only the relevant `docs/` section, exact file/class contracts, and the specific test/output expected.
