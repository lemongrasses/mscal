Wave: M6j10
Title: Improve IMU accelerometer raw-preview scaling
Type: GUI visualization refinement

Base branch: wave/phase1-m6j9-phase1-gui-final-validation
Base commit: 4028462
Create branch: wave/phase1-m6j10-imu-raw-preview-scaling

Objective:

Fix the M6j9 finding (Section 8 of
`docs/manual_validation/runs/m6j9_phase1_gui_final_validation.md`): in the Raw
Six-Axis Preview the accelerometer plot auto-fits one shared y-axis across all
three series, so with real IMU data (`az ≈ 9.8 m/s²`, `ax/ay ≈ ±0.04 m/s²`)
every trace collapses onto the plot edges and the plot looks empty. Make the
per-axis signal content visible without changing what the data means.

Required changes:

- Add a Shared / Per-axis scale mode toggle for the accelerometer preview in
  `gui/workbench/imu_raw_preview.cpp`, defaulting to the current shared-axis
  behavior.
- Per-axis mode renders one sub-plot per accelerometer axis with an
  independent auto-fit y-axis and a linked time axis, plotting the raw values
  unmodified.
- Clearly label the mode as visualization-only next to the toggle.
- Persist the mode in `ImuRawPreviewState` for the session.
- Add a focused e2e regression test and register it in
  `tests/CMakeLists.txt`.

Non-goals:

- Do NOT remove gravity from the data, by default or otherwise: a
  gravity-removal toggle changes the presented semantics of the data and is
  out of scope for this wave. (If ever added later it must be explicitly
  labeled visualization-only.)
- No changes to loading, diagnostics, Allan curves, calibration math, CLI,
  artifact schemas, or smoke-mode contracts.
- No changes to the gyroscope preview.

Acceptance criteria:

- Default rendering is unchanged (shared axis, same plot titles and series
  names — existing e2e needles keep passing).
- Per-axis mode shows visibly distinct structure for each accelerometer axis
  on the committed fixture.
- Raw sample values are never modified for display; no gravity subtraction
  exists anywhere in the preview path.
- Focused GUI e2e tests and full `system-deps` baseline pass.

Special repository state:

- Verify the clean base is `4028462` on
  `wave/phase1-m6j9-phase1-gui-final-validation`.

Additional validation:

```bash
cmake --build build/desktop-dev
ctest --test-dir build/desktop-dev --output-on-failure -R "native_gui|gui"
```

Visual inspection of shared vs per-axis mode on a real display with the
committed IMU fixture loaded.

Documentation:

Create `docs/manual_validation/runs/m6j10_imu_raw_preview_scaling.md`
recording the design decision (why per-axis scaling instead of gravity
removal), the implementation, and validation actually performed.

Commit title: gui: add per-axis accel raw preview scaling
