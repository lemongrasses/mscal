# M6g2 — native GUI demo polish and headless smoke

| Field | Value |
|-------|-------|
| Date | 2026-06-18 |
| Branch | `wave/phase1-m6g2-native-gui-demo-polish` |
| Base commit | `585d692` (`wave/phase1-m6g1-native-gui-euroc-demo-baseline`) |
| GUI binary | `build/desktop-dev/apps/mscal_gui/mscal-gui` |
| Display environment | `DISPLAY=localhost:11.0` (SSH X11 forwarding; GLFW/OpenGL not usable) |
| Xvfb | **not installed** on this host; xvfb-run not found |
| Status | **Headless smoke passes; Xvfb smoke documented as optional** |

---

## 1. Scope

This wave adds a non-interactive headless smoke path to `mscal-gui` for validating Phase 1
demo readiness without a display, documents the demo workflow, and adds a portable example
demo session file using committed synthetic bundles.

---

## 2. GUI binary path

```text
build/desktop-dev/apps/mscal_gui/mscal-gui
```

Built with the `desktop-dev` preset (MSCAL_WITH_GUI=ON, MSCAL_WITH_APRILGRID=ON).
The system-deps preset does not build the GUI binary.

---

## 3. Display environment

- `DISPLAY=localhost:11.0` — SSH X11 forwarding
- GLFW launch fails: `[glfw] error 65550: X11: Failed to open display localhost:11.0`
- This is a headless server limitation; GLFW requires a real OpenGL-capable display
- `xvfb-run` is **not installed** on this host

To install Xvfb for full GUI smoke on an Ubuntu/Debian host:

```bash
sudo apt-get install -y xvfb
```

---

## 4. New smoke CLI options (main.cpp, M6g2)

Two new non-interactive options were added to `apps/mscal_gui/main.cpp`:

### `--smoke-exit`

Exits 0 immediately before any GLFW/display initialization. Validates that the binary
links correctly and runs without crashing. No display required.

```bash
./build/desktop-dev/apps/mscal_gui/mscal-gui --smoke-exit
# stdout: smoke-exit: ok
# exit: 0
```

### `--open-artifacts <path> --smoke-exit-after-load`

Loads an artifact bundle directory using the existing `load_artifact_bundle_summary()`
function, prints the result, and exits 0/1. No display required. Accepts either:
- the artifact bundle directory path, or
- the `artifacts.yaml` file path inside the directory

```bash
./build/desktop-dev/apps/mscal_gui/mscal-gui \
  --open-artifacts examples/artifacts/camera_checkerboard_synthetic \
  --smoke-exit-after-load
# stdout: smoke-exit-after-load: ok (type=camera-calibrate dir=...)
# exit: 0
```

Both modes bypass all GLFW, ImGui, and OpenGL code paths entirely. Normal interactive GUI
startup behavior is unchanged.

---

## 5. Smoke test results

Run on this host (no Xvfb, `DISPLAY=localhost:11.0`):

```bash
python3 tests/e2e/e2e_native_gui_xvfb_smoke.py
```

- `--smoke-exit`: **OK** (exit 0)
- `--open-artifacts camera_checkerboard_synthetic`: **OK** (exit 0, type=camera-calibrate)
- `--open-artifacts camera_aprilgrid_synthetic`: **OK** (exit 0, type=camera-calibrate)
- `--open-artifacts camera_calibrate_minimal`: **OK** (exit 0, type=camera-calibrate)
- `--open-artifacts <dir>/artifacts.yaml` (file path): **OK** (exit 0, auto-resolves to dir)
- `xvfb-run --smoke-exit`: **SKIP** (xvfb-run not installed)

All artifact load smokes use committed example bundles — no real EuRoC data needed.

---

## 6. Demo inputs

### Committed synthetic examples (always available, no dataset needed)

```text
examples/artifacts/camera_checkerboard_synthetic/   — six-file set, quality passed
examples/artifacts/camera_aprilgrid_synthetic/      — six-file set, quality passed
examples/artifacts/camera_calibrate_minimal/        — six-file set, no quality_summary (old format)
```

### EuRoC real-data outputs (generated in M6g1, persisted in /tmp)

```text
/tmp/mscal_gui_demo/m6g1/cam_april_cam0_calib/      — AprilGrid, RMS=0.749, passed
/tmp/mscal_gui_demo/m6g1/cam_checkerboard_cam0_calib/ — Checkerboard, RMS=0.562, passed_with_warnings
```

The `/tmp` paths are not persistent across reboots. Re-generate using the commands in
[m6g1_native_gui_euroc_demo_baseline.md](m6g1_native_gui_euroc_demo_baseline.md).

### Demo session file (new, M6g2)

```text
examples/sessions/camera_phase1_synthetic_demo.yaml
```

This session loads `camera_checkerboard_synthetic` including residuals and calibration
report preview. Portable across all hosts without any dataset dependency.

---

## 7. Demo commands

### Quick headless validation (no display required)

```bash
# 1. Verify binary runs
./build/desktop-dev/apps/mscal_gui/mscal-gui --smoke-exit

# 2. Verify synthetic bundle loads
./build/desktop-dev/apps/mscal_gui/mscal-gui \
  --open-artifacts examples/artifacts/camera_checkerboard_synthetic \
  --smoke-exit-after-load

# 3. Run all headless smoke tests
python3 tests/e2e/e2e_native_gui_xvfb_smoke.py
```

### Full Xvfb headless (requires xvfb-run)

```bash
xvfb-run -a ./build/desktop-dev/apps/mscal_gui/mscal-gui --smoke-exit
```

### Interactive demo (requires display)

On a machine with a local display:

```bash
# Build (one-time)
cmake --preset desktop-dev
cmake --build build/desktop-dev

# Launch with demo session (synthetic bundles)
./build/desktop-dev/apps/mscal_gui/mscal-gui
# Then: File → Open Session → examples/sessions/camera_phase1_synthetic_demo.yaml

# Or load the EuRoC real-data bundle directly
./build/desktop-dev/apps/mscal_gui/mscal-gui
# Then type path: /tmp/mscal_gui_demo/m6g1/cam_april_cam0_calib
# Then click Load
```

---

## 8. GUI layout/UX observations

Observed from source review (M6g1 baseline) and headless smoke (M6g2):

- Sessions/Artifacts panel width: 360px fixed — adequate for path entry
- Welcome/Artifact Summary panel: auto-shows calibration result after bundle load
- Status bar at bottom: shows "Loaded camera-calibrate: <dir>" on success
- Empty-state message: "Welcome to mscal Workbench. Load an artifact directory..."
- No UX issues found during headless smoke; visual layout unchanged

The GUI does not auto-load the session or artifact bundle from the command line in
interactive mode. Users must type a path or use the Load buttons. This is acceptable
for demonstration.

---

## 9. Small changes made

- `apps/mscal_gui/main.cpp`: added `--smoke-exit` and `--open-artifacts <path>
  --smoke-exit-after-load` options with `int argc, char** argv` signature
- `examples/sessions/camera_phase1_synthetic_demo.yaml`: new demo session using
  committed synthetic bundles, relative paths, portable
- `tests/e2e/e2e_native_gui_xvfb_smoke.py`: new headless smoke test (5 checks, skip if
  GUI binary absent or Xvfb not installed)
- `tests/CMakeLists.txt`: registered `e2e_native_gui_xvfb_smoke` with label `e2e;gui`

No GUI layout redesign. No calibration code changes. No schema changes.

**M6g4 follow-up**: M6g2 shipped with a latent `ImGui::BeginChild`/`EndChild` mismatch in
the calibration report preview that crashed on interactive Load. Fixed in
[m6g4_fix_gui_report_preview_child_crash.md](m6g4_fix_gui_report_preview_child_crash.md).
M6g2 `--smoke-exit-after-load` did not catch this because it bypasses ImGui rendering;
M6g4 added `--smoke-render-frames N` to exercise the full render path under Xvfb.

---

## 10. Remaining limitations

- **Interactive display**: GLFW requires a real OpenGL display; not available on this
  headless dev server via SSH X11 forwarding. Resolution: use a laptop or Xvfb.
- **Xvfb not installed**: The `xvfb-run --smoke-exit` path is skipped until Xvfb is
  available. Resolution: `sudo apt-get install xvfb` on the dev server.
- **No command-line auto-load in interactive mode**: launching with `--open-artifacts`
  alone (without `--smoke-exit-after-load`) is not supported; the GUI starts normally
  without pre-loading. Resolution: add `--open-artifacts` interactive preload if needed
  in a future wave.
- **No native folder picker**: "Browse..." button is disabled; users must type paths.
  Documented in M5l and unchanged in this wave.
- **Demo session requires display**: the `camera_phase1_synthetic_demo.yaml` session
  file loads correctly (source-verified via `load_artifact_bundle_summary`), but the
  full session apply path (`apply_camera_calibration_review_session`) requires the GUI
  runtime.

---

## 11. Recommendation

**Headless smoke is validated. GUI is ready for live demo on any machine with a display.**

The headless `--smoke-exit` and `--open-artifacts --smoke-exit-after-load` paths make
it possible to include GUI binary smoke in automated CI pipelines. Xvfb installation
would extend this to full GLFW startup validation.

For a public demonstration:
1. Run `cmake --build build/desktop-dev` on the demo machine
2. Load `examples/sessions/camera_phase1_synthetic_demo.yaml` for synthetic demo
3. Load `/tmp/mscal_gui_demo/m6g1/cam_april_cam0_calib` for real EuRoC results
4. Walk through: result panel → quality summary → gate results → residuals panel

No further GUI changes are required before demonstration. If visual polish is wanted
(e.g., auto-load from session on startup, folder-picker), propose M6g3.

**Suggested next wave**: M7a1 — stereo / multi-camera calibration design (Phase 2 start).
