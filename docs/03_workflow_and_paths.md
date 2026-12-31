# Workflow, Paths & Commands — interchange3

- **Local Repo Path:** `D:\interchange_versions\interchange3`
- **Git Remote:** `https://github.com/hrishavkhadka/interchange3_remote.git`
- **Primary Branch:** `main`
- **Shell:** Windows PowerShell
- **Engine:** Godot 4.8-stable (GDScript)
- **PowerShell `godot` Alias (Required Once Per Session):**
  ```powershell
  Set-Alias godot 'D:\Godot_v4.8-stable_win64.exe\Godot_v4.8-stable_win64_console.exe'
  ```

## Established Collaboration Rules
1. **PowerShell Only:** All shell commands must work natively in Windows PowerShell (`Set-Location`, `New-Item -ItemType Directory -Force`, etc.).
2. **Targeted PowerShell Inspection (Keep Context Light):** Before modifying a large script, use short PowerShell one-liners (`Get-Content`, `Select-String`, or function-range dumps) to inspect only the exact functions or files needed instead of pasting multi-thousand-line scripts into chat.
3. **Godot UI First:** Create `.tscn` scenes, node hierarchies, and project settings in the Godot Editor UI whenever cleaner than raw text.
4. **Copy-Paste Code Delivery (No `.patch` Files):**
   - Short files: output full file.
   - Longer files: output **complete functions** (never partial snippets) with exact file path and placement instructions.
5. **Strict Typing Always:** Never rely on untyped `:=` inference on Variant returns, dictionary lookups, or `round()`/`clamp()`.
6. **Step-by-Step Visible Debugging:** Every feature includes both terminal `[TAG]` logs and 3D visual overlays so nothing is black-boxed.
7. **Proactive Review:** Flag subpar architectural decisions, edge cases, or technical debt early—especially preferring independent per-vehicle local decision making over heavy global orchestration whenever practical.
8. **Verify File Paths & Read Current Code First:** Before modifying an existing script, confirm exact subfolder names under `src/core/` (`roads/`, `junctions/`, `routing/`, `traffic/`, `persistence/`, future `levels/`) and inspect the current code via PowerShell if not in context.

## Quick PowerShell Inspection Patterns
Dump specific functions from a long script without pasting the whole file:
```powershell
Set-Location -Path "D:\interchange_versions\interchange3"
$lines = Get-Content "src\core\traffic\traffic_simulation.gd"
foreach ($fn in @("func _step_single(", "func _evaluate_junction_reservation(")) {
	$m = $lines | Select-String -SimpleMatch $fn | Select-Object -First 1
	if ($m) {
		$start = $m.LineNumber - 1
		$end = [Math]::Min($lines.Count - 1, $start + 85)
		Write-Host "`n--- $fn (line $($m.LineNumber)) ---" -ForegroundColor Yellow
		for ($i = $start; $i -le $end; $i++) {
			if ($i -gt $start -and $lines[$i] -match "^(static )?func ") { break }
			Write-Output $lines[$i]
		}
	}
}
```

Search for a symbol across `src/`:
```powershell
Set-Location -Path "D:\interchange_versions\interchange3"
Select-String -Path "src\**\*.gd" -Pattern "to_snapshot" | Select-Object Path, LineNumber, Line
```

## Headless Verification Commands (PowerShell)
Run `godot --headless --import` whenever new `class_name` scripts are added, then run the test suites after core geometry, persistence, routing, traffic, or junction control changes:
```powershell
Set-Location -Path "D:\interchange_versions\interchange3"
godot --headless --import
godot --headless --script res://src/tests/test_save_load_presets.gd
godot --headless --script res://src/tests/test_phase5a_routing.gd
godot --headless --script res://src/tests/test_phase5b_simulation.gd
godot --headless --script res://src/tests/test_phase5c_reservations.gd
godot --headless --script res://src/tests/test_phase6_signals.gd
godot --headless --script res://src/tests/test_phase6c_controls.gd
```
