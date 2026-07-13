# M6j9 — Phase 1 GUI final validation and demo sign-off

Wave: `wave/phase1-m6j9-phase1-gui-final-validation`
Base: `wave/phase1-m6j8-fix-stale-camera-bundle-tests` @ `3aace32`
Date: 2026-07-14
Scope: validation, documentation, and release-readiness review only — no
calibration-math, CLI, schema, path-normalization, or native-dialog backend
changes.

Related:
[operator guide](../../demo/phase1_camera_imu_gui_operator_guide.md),
[demo checklist](../../demo/phase1_camera_imu_gui_demo_checklist.md),
[M6j6 path picker](m6j6_native_path_picker_ux.md),
[M6j7 visual polish](m6j7_global_visual_polish.md).

---

## 1. Outcome

**Phase 1 GUI is signed off for demo.** Every workflow in the operator guide was
executed, all five pages render at normal and narrow sizes, and — for the first
time in this wave series — **native file dialogs were interactively validated on
a real display-enabled portal session**. No release-blocking defect was found.

Two accuracy corrections were made to documentation (Section 9); no product code
was changed.

---

## 2. Environment

| Item | Value |
|------|-------|
| Host | `point-3050`, Ubuntu 22.04 |
| Display | **real X11 session on `:0`** (`XDG_SESSION_TYPE=x11`), 1920x1080 |
| Portal | `xdg-desktop-portal` 1.14.4 + `xdg-desktop-portal-gnome`, FileChooser **v3** |
| GUI build | `build/desktop-dev` (vcpkg, `MSCAL_WITH_GUI=ON`) |
| Baseline build | `build/system-deps` (GUI OFF — no `mscal-gui` binary in that tree) |

Unlike M6j6 and M6j7 — which were executed headlessly and had to record native
dialog interaction as *pending* — this run had a genuine display and a running
desktop portal, so the interactive dialog matrix in Section 6 was actually
performed.

---

## 3. Automated baselines

| Command | Result |
|---------|--------|
| `bash scripts/check_env.sh` | 14 OK, 0 WARN, **0 FAIL** |
| `cmake --build build/desktop-dev` | clean |
| `ctest --test-dir build/desktop-dev --output-on-failure` | **100/100 passed** |
| `bash scripts/build_and_test.sh system-deps` | **84/84 passed** |

Both baselines hold exactly at the M6j8 numbers (100/100, 84/84); no test was
added, removed, skipped, or weakened.

Focused suites (registered CTest names, filter
`native_gui|gui|path_utils|path_picker|visual_polish|demo|unified|artifact|layout|imu|camera`):

- `build/desktop-dev`: **68/68 passed**
- `build/system-deps`: **56/56 passed**

This covers M6j4 navigation (`e2e_native_gui_fixed_layout_tab_switch`), M6j6
path pickers (`unit_path_utils`, `e2e_native_gui_path_picker_ux`), M6j7 visual
regression (`e2e_native_gui_visual_polish`), the demo guide
(`e2e_phase1_camera_imu_demo_guide`), and unified export
(`e2e_native_gui_unified_camera_imu_demo`) — all passing.

---

## 4. Camera workflow (real EuRoC dataset)

Dataset (local, **not committed**):
`/home/point-3050/lemongrass/datasets/mscal/calibration_datasets/cam_checkerboard`

All outputs written **outside the repository**, under
`/tmp/mscal_phase1_demo_m6j9/`.

| Step | Command / action | Result |
|------|------------------|--------|
| Dataset inspection | `mscal-cli inspect-dataset --images .../mav0/cam0 --image-format euroc_camera --sensor-id cam0 --out .../inspect` | 2376 frames, 19.9999 Hz, 0 gaps, 0 warnings |
| Target-config validation | `mscal-cli inspect-dataset --target-config checkerboard_7x6.yaml` | checkerboard 7x6, square 0.06 m |
| Target detection | `mscal-cli detect-targets-debug --target-config … --out .../detect` | 1740 / 2376 frames detected, 636 failed, `target_observations.yaml` written |
| GUI dataset load | `mscal-gui --camera-data-source … --smoke-exit-after-camera-load` | `ok (frames=2376 format=euroc_camera)` |
| GUI config inference | `--smoke-exit-after-config-load` | `ok (sensor_yaml=found target_configs=1)` |
| GUI observation load | `--smoke-exit-after-target-load` | `ok (frames=2376 obs=1740 target=checkerboard)` |
| Selection + calibration | `--smoke-exit-after-calibration-run` | `ok (sel_exit=0 cal_exit=0 artifacts=found)` |

Generated camera bundle (`camera_checkerboard/calibration/`) — all six Phase 1
files present: `artifacts.yaml`, `result.yaml`, `quality.yaml`,
`reprojection_report.yaml`, `reprojection_residuals.yaml`,
`calibration_report.md`.

Loaded interactively into **Artifact Review** (real display), which showed:

- status badge `passed_with_warnings` (readable text pill — M6j7 behavior),
- `sensor_id camera:cam0`, `opencv_pinhole`, `image_size 752x480`,
- `view_count 100`, `observation_count 4200`, `rms_reprojection_error 0.6111`,
- intrinsics `fx 461.1661  fy 459.6963  cx 361.3581  cy 247.8915`,
- 5 distortion coefficients,
- quality gate warnings (max error 8.87 px > 5 px limit; 6/100 views over the
  per-view threshold) — surfaced, not hidden.

The intrinsics are consistent with EuRoC `cam0` reference values for a 100-view
subset. Coverage guidance reported `image_size_unavailable` in the headless
coverage smoke, which is expected: the coverage smoke path does not load image
dimensions.

---

## 5. IMU workflow (committed fixture)

Fixture: `tests/fixtures/imu_allan/matlab_reference_input.csv`

Run **interactively in the GUI on the real display** (not only headless):

1. `Browse…` → selected the fixture CSV → status `File found`.
2. **Load IMU Data** → `Loaded 8192 rows, 81.91 s @ 100 Hz`; stepper advanced to
   `[x] 1 Data > [x] 2 Raw Preview`; Dataset Summary populated (8192 rows,
   100.00 Hz, median dt 0.01 s, 0 gaps, 0 duplicates, 0 non-finite).
3. Raw six-axis preview rendered (see Section 8 for the accelerometer scaling
   note).
4. Output Dir set via the **folder** dialog; the GUI displayed the exact
   `mscal-cli imu-calibrate …` command it would run.
5. **Run IMU Calibration** (blocking) → completed; Allan artifacts auto-loaded;
   stepper reached `[x] 4 Allan Review`; the Gyroscope Allan Deviation plot
   rendered on log-log axes with a gyro x/y/z legend.

Generated IMU bundle (`/tmp/mscal_phase1_demo_m6j9/imu_manual_gui/`) — all eight
files present: `result.yaml`, `quality.yaml`, `diagnostics.yaml`,
`allan_curve.csv`, `allan_noise_summary.csv`, `allan_noise_summary.yaml`,
`calibration_report.md`, `artifacts.yaml` (with `calibration_type: imu_allan`,
`sensor_id: imu0`).

Headless smoke modes re-run and confirmed (all exit 0, none can open a dialog):

```text
--smoke-exit                        -> smoke-exit: ok
--smoke-exit-after-imu-load         -> ok (rows=8192 duration=81.910s rate=100.0Hz gaps=0 dup=0 nonfinite=0)
--smoke-exit-after-imu-calibrate    -> ok (exit=0 allan_curve=found)
--smoke-exit-after-imu-allan-load   -> ok (rows=82 tau=[0.0100,40.9600]s noise_summary=18)
```

---

## 6. Native file dialogs — interactively validated (real display + portal)

Driven on `:0` against `xdg-desktop-portal-gnome` (FileChooser v3). Every case
below was **actually performed and observed**; none is inferred.

| # | Case | Observed | Verdict |
|---|------|----------|---------|
| 1 | Open-file, successful selection | GNOME **Open File** dialog with the `CSV (csv)` filter chip; selection populated the field; status went amber `Missing` → green **`File found`**; `Load IMU Data` became enabled | **PASS** |
| 2 | Cancel preserves previous value | Cancel closed the dialog; the field kept its prior value; no error was shown | **PASS** |
| 3 | **Use Default** | Filled `/tmp/mscal/<session>/…`, status green `Will be created`, and the directory was **not** created on disk | **PASS** |
| 4 | Folder dialog | **Select Folder** dialog (correct type for a folder row); selection gave green `Folder found` | **PASS** |
| 5 | Save-file dialog | **Save File** dialog with the pre-filled default name `session.mscal-session.yaml`; accepting returned the path with green `Will be created` | **PASS** |
| 6 | Invalid-path feedback | Typing `/no/such/dir/missing_imu.csv` gave amber **`Missing - file not found`**; a folder in a file row gave **`Wrong file type - path is a folder`** | **PASS** |
| 7 | Native-dialog-unavailable fallback | Launched with an unreachable `DBUS_SESSION_BUS_ADDRESS`: `Browse…` rendered **disabled** with the tooltip *"Native file dialogs are not available in this … Type or paste the path manually."* — no dialog, **no crash**, manual entry still worked | **PASS** |
| 8 | Tilde expansion / `./~` guard | Typing `~/m6j9tilde.yaml` expanded to `/home/point-3050/…`; **no literal repo-local `./~` was created** | **PASS** |

Unified export was also generated interactively from **Reports / Export**: the
IMU card showed the green badge `calibrated - artifacts available` with the full
metadata table, the Camera card correctly showed `not started` (camera had been
run in a *different* process, so it is legitimately absent from this GUI
session's run state), **Use Default** filled
`/tmp/mscal/mscal_gui_session/unified-report`, and **Generate Summary Package**
reported `export complete` and wrote both
`unified_calibration_manifest.yaml` (schema
`mscal.unified_calibration_summary.v1`, IMU section populated, camera marked
unavailable with a `notes:` entry) and `unified_calibration_summary.md`.

### Operator note: GTK location bar requires Enter before Select

In the GNOME/GTK file chooser, a path typed into the **Ctrl+L location bar** is
*uncommitted*: the **Select** button acts on the file-list selection (empty), so
clicking it appears to do nothing. Pressing **Enter** commits the location
entry, after which Select works. This is **GTK/portal behavior, not an mscal
defect** — mscal only receives the path NFD returns. Recorded here because it
will otherwise look like a bug during a live demo.

---

## 7. Page rendering — normal and narrow

Captured with the existing Xvfb + `--screenshot` / `--window-size` /
`--start-page` tooling. Screenshots were written to a scratch directory outside
the repository and are **not committed**.

| Page | 1280x800 (normal) | 640x900 (narrow) |
|------|-------------------|------------------|
| Home / Session | renders — 2x2 workflow cards + session summary | renders — cards stack to **1 column** |
| Camera Calibration | renders — 3 zones, ASCII stepper `[ ] 1 Data > …` | renders — zones **stack**, stepper **wraps** to a second line |
| IMU Calibration | renders — 2 zones, plots | renders — zones **stack** |
| Artifact Review | renders — bundle loader + details | renders — panels **stack** |
| Reports / Export | renders — overview cards, summaries, export | renders — cards stack to **1 column** |

All ten captures rendered successfully. No `?` glyph boxes (M6j7 font-safe glyph
policy holds), no layout overflow, sidebar stays fixed with the active row
highlighted, and long paths clip with the informative tail retained.

---

## 8. Findings (non-blocking)

**Accelerometer raw-preview scaling with gravity offset.** In the Raw Six-Axis
Preview the accelerometer plot *looks* empty for real IMU data. It is not: both
plots use `ImPlotAxisFlags_AutoFit` on a shared y-axis
(`gui/workbench/imu_raw_preview.cpp`), and for this fixture
`az ≈ 9.78…9.83 m/s²` while `ax, ay ≈ ±0.04 m/s²`. Auto-fitting one axis across
all three series spans `0 → 9.83`, so `az` is drawn as a flat line on the top
edge of the 130 px plot and `ax`/`ay` collapse onto the bottom edge, leaving the
middle blank. Pixel inspection confirms all three traces **are** rendered (trace
pixels at the top and bottom plot edges).

This is mathematically correct auto-fit, **not a defect**, and it is **not
release-blocking** — the gyroscope preview, the Allan curves, and every numeric
artifact are unaffected. Fixing it (per-axis scaling, a gravity-removal toggle,
or a separate z sub-plot) would be a **product-feature change**, which this
wave's non-goals explicitly exclude. Recorded here as the recommended next
bounded wave.

---

## 9. Documentation corrections made in this wave

Both were verified against the code before editing:

1. **Session save is implemented.** `docs/native_gui_session_file_design.md`
   still said *"**Save** not implemented yet"*, and the operator guide listed
   *"No persistent session file"* as a limitation. `session_file_writer.{hpp,cpp}`
   exists, is covered by `unit_session_file_writer`, and the GUI exposes a Save
   session path row with a native save dialog (validated in Section 6, case 5).
   Corrected in both documents, with the real remaining limitation stated
   accurately: session files persist **review references and UI preferences**
   (`mscal.gui_session.v1`), not workflow run state.

2. **Native-dialog validation is no longer pending.** The M6j6 and M6j7 run docs
   recorded manual dialog validation as pending because those waves ran
   headlessly. Both now carry a short pointer to Section 6 of this document.

No test counts, commands, or fixture paths in the operator guide or demo
checklist were found to be stale — every command in the guide was executed
verbatim in this run and behaved as documented.

---

## 10. Repository hygiene

- Generated demo outputs live under `/tmp/mscal_phase1_demo_m6j9/` and
  `/tmp/mscal/…` — **outside the repository**.
- Screenshots were written to a scratch directory — **not committed**.
- **No repo-local literal `./~`** was created at any point (verified after the
  tilde test).
- `./imgui.ini` exists in the repo root but is a **pre-existing, gitignored
  leftover** (mtime 2026-06-18, `.gitignore:52`). `apps/mscal_gui/main.cpp:428`
  sets `io.IniFilename = nullptr`, so the current GUI does not write it. It was
  not created, modified, or committed by this wave.

---

## 11. Known limitations (unchanged from Phase 1 scope)

- Detector / camera-calibration / `imu-calibrate` execution is **blocking**; no
  progress bar or cancel.
- No one-click "Run All" pipeline.
- Session files persist review references and UI preferences, not workflow run
  state.
- No live camera or IMU streaming.
- No stereo calibration, no camera-IMU extrinsics (Phase 2).
- Reports / Export reads only the most recent run state **per sensor type within
  the current GUI process**; it cannot aggregate runs from other processes.
- Real datasets remain local and uncommitted.
- Accelerometer raw-preview scaling — see Section 8.
