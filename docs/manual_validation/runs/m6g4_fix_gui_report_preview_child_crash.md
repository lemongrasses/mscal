# M6g4 — fix native GUI report preview child window crash

| Field | Value |
|-------|-------|
| Date | 2026-06-18 |
| Branch | `wave/phase1-m6g4-fix-gui-report-preview-child-crash` |
| Base commit | `2dc0a40` (`wave/phase1-m6g2-native-gui-demo-polish`) |
| GUI binary | `build/desktop-dev/apps/mscal_gui/mscal-gui` |
| Status | **Fixed and validated** |

---

## 1. Crash reproduction

**User action**: launched `mscal-gui`, typed an artifact bundle path into the
Sessions/Artifacts panel, clicked **Load**.

**Crash output**:

```
[imgui-error] In window 'Welcome / Artifact Summary/calibration_report_preview_11C3ACE6': Must call EndChild() and not End()!
mscal-gui: imgui.cpp:8818: void ImGui::End(): Assertion `(g.WithinEndChildID == window->ID) && "Must call EndChild() and not End()!"' failed.
Aborted (core dumped)
```

**Root cause**: `draw_calibration_report_text_preview()` in
`gui/workbench/camera_panel.cpp` placed `ImGui::EndChild()` inside the `if
(ImGui::BeginChild(...))` block. Since ImGui 1.90+ requires `EndChild()` to be called
unconditionally (regardless of the `BeginChild` return value), when `BeginChild` returned
`false` the child window was left open. The parent window's `ImGui::End()` then fired the
assertion because there was still an active child window frame.

---

## 2. Root cause

**File**: `gui/workbench/camera_panel.cpp:1923–1941`

**Before (broken)**:

```cpp
if (ImGui::BeginChild("calibration_report_preview", ImVec2(0.0f, 220.0f),
                      true, ImGuiWindowFlags_HorizontalScrollbar)) {
  // ... render text lines ...
  ImGui::EndChild();  // only called when BeginChild returns true — wrong
}
```

**ImGui contract (1.90+)**: `EndChild()` must be called unconditionally after every
`BeginChild()` call. In older ImGui versions `BeginChild()` always returned `true`, hiding
this bug. In ImGui 1.92.8 (the version used by this project), `BeginChild()` can return
`false` (e.g., when the window is collapsed, clipped, or the region has zero size). When it
returns `false` and `EndChild()` is skipped, the parent's `End()` detects the open child
window and asserts.

---

## 3. Fix

**File**: `gui/workbench/camera_panel.cpp`

**After (fixed)**:

```cpp
if (ImGui::BeginChild("calibration_report_preview", ImVec2(0.0f, 220.0f),
                      true, ImGuiWindowFlags_HorizontalScrollbar)) {
  // ... render text lines ...
}
ImGui::EndChild();  // called unconditionally — correct
```

One line moved: `ImGui::EndChild()` taken out of the `if` block and placed immediately
after it. The content rendering is unchanged.

No other `BeginChild` usages exist in the codebase (confirmed by `rg BeginChild gui/ apps/`).

---

## 4. Smoke coverage improvement

The existing `--smoke-exit-after-load` path (added in M6g2) bypasses all GLFW and ImGui
rendering — it only validates the YAML bundle loader. This meant the `BeginChild`/`EndChild`
crash was NOT caught by CI smoke.

**M6g4 adds `--smoke-render-frames N`** to `apps/mscal_gui/main.cpp`:

```bash
# Requires Xvfb (or a real display)
xvfb-run -a ./build/desktop-dev/apps/mscal_gui/mscal-gui \
  --open-artifacts examples/artifacts/camera_checkerboard_synthetic \
  --smoke-render-frames 3
```

This path:
1. Initializes GLFW and ImGui (full display path, requires Xvfb)
2. Loads the artifact bundle via `workbench_load_artifact_directory()`
3. Runs 3 full `render_frame()` calls (exercises all BeginChild/EndChild paths)
4. Exits cleanly with `smoke-render-frames: ok`

The `tests/e2e/e2e_native_gui_xvfb_smoke.py` test was updated to run the render-frame
smoke when Xvfb is available, asserting exit 0 and no ImGui crash markers in output.

**Coverage summary after M6g4:**

| Test | Display | Catches YAML errors | Catches ImGui errors |
|------|---------|--------------------|-----------------------|
| `--smoke-exit` | no | no | no |
| `--smoke-exit-after-load` | no | yes | no |
| `xvfb-run --smoke-render-frames 3` | Xvfb | yes | **yes** |

---

## 5. Manual commands

The interactive crash cannot be reproduced on this headless dev server (no GLFW display).
Source-level fix was verified by:

1. Inspecting the exact `BeginChild`/`EndChild` site (`camera_panel.cpp:1923`)
2. Confirming no other `BeginChild` in the codebase
3. Building and verifying the fix compiles without new warnings

**CLI smoke (no display, passes)**:

```bash
./build/desktop-dev/apps/mscal_gui/mscal-gui --smoke-exit
./build/desktop-dev/apps/mscal_gui/mscal-gui \
  --open-artifacts examples/artifacts/camera_checkerboard_synthetic \
  --smoke-exit-after-load
./build/desktop-dev/apps/mscal_gui/mscal-gui \
  --open-artifacts examples/artifacts/camera_aprilgrid_synthetic \
  --smoke-exit-after-load
```

**Render-frame smoke (requires Xvfb — skipped on this host)**:

```bash
xvfb-run -a ./build/desktop-dev/apps/mscal_gui/mscal-gui \
  --open-artifacts examples/artifacts/camera_checkerboard_synthetic \
  --smoke-render-frames 3
```

---

## 6. Interactive Load test result

Cannot test interactively on this headless SSH dev server (GLFW display not available).
The fix is sourced and documented. Recommend testing on a machine with a local display:

1. `./build/desktop-dev/apps/mscal_gui/mscal-gui`
2. Type `examples/artifacts/camera_checkerboard_synthetic` in the artifact path field
3. Click **Load**
4. Confirm: no crash, artifact summary shown, calibration report preview scrollable

---

## 7. Validation

```bash
bash scripts/check_env.sh
cmake --build build/desktop-dev --target mscal-gui  # clean build, no new warnings
python3 tests/e2e/e2e_native_gui_xvfb_smoke.py
ctest --test-dir build/system-deps --output-on-failure -R gui
bash scripts/build_and_test.sh system-deps
```

Results:
- `cmake --build build/desktop-dev`: **OK** (no new warnings or errors)
- `e2e_native_gui_xvfb_smoke`: **5/5 passed**, 1 skipped (xvfb-run not installed)
- `ctest gui`: **6/6 passed**
- `system-deps`: **61/61 passed**

---

## 8. Remaining limitations

- **Interactive display**: cannot verify interactive Load button click on this host. The
  fix is verified at the source level; interactive test is documented for a desktop machine.
- **Xvfb not installed**: the render-frame smoke that would have caught this crash at CI
  time is skipped because `xvfb-run` is not installed. Installing Xvfb enables full
  render-path coverage: `sudo apt-get install xvfb`.
- **Report preview still uses scrollable child**: the fix preserves the scrollable text
  child window; no layout change. On a real display, the preview scroll behavior is
  unchanged.

---

## 9. Suggested next wave

- **M6g3** — operator guide: user-facing step-by-step demo guide for camera calibration
  review in the native GUI
- **M7a1** — stereo / multi-camera calibration design (Phase 2 start), now that GUI is
  stable
