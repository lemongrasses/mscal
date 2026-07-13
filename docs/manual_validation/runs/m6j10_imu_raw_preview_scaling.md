# M6j10 — IMU accelerometer raw-preview scaling

- Wave: M6j10
- Branch: `wave/phase1-m6j10-imu-raw-preview-scaling`
- Base: `wave/phase1-m6j9-phase1-gui-final-validation` @ `4028462`
- Date: 2026-07-14

## Problem

M6j9 final validation (Section 8) recorded that in the Raw Six-Axis Preview
the accelerometer plot *looks* empty for real IMU data. Both raw plots used
`ImPlotAxisFlags_AutoFit` on a single shared y-axis; with gravity on one axis
(`az ≈ 9.78…9.83 m/s²`) and small variations on the others
(`ax, ay ≈ ±0.04 m/s²`) the shared fit spans `0 → 9.83`, pinning `az` to the
top edge and `ax`/`ay` to the bottom edge with a blank middle.

## Design decision

Per-axis scaling, not gravity removal. A gravity-removal toggle changes the
presented semantics of the data (the plot would no longer show the measured
specific force), so it is explicitly a non-goal for this wave. Instead the
accelerometer preview gets a **scale mode** that never modifies the plotted
values:

- **Shared** (default, unchanged legacy behavior) — one plot, one auto-fit
  y-axis across x/y/z.
- **Per-axis** — three stacked sub-plots (`ImPlot::BeginSubplots`, 3×1) with
  independent auto-fit y-axes and a linked time axis
  (`ImPlotSubplotFlags_LinkAllX`). Line colors match the shared plot
  (x=colormap 0, y=1, z=2).

The mode is labeled visualization-only in the UI, both in the `(?)` tooltip
and in the caption above the sub-plots ("Per-axis y-ranges (visualization
only; gravity is not removed)."). Raw sample values are plotted unmodified in
both modes; no gravity constant exists anywhere in the preview path.

## Implementation

- `gui/workbench/imu_raw_preview.hpp` — `ImuRawPreviewState` gains
  `bool accel_scale_per_axis = false` (session-persistent, safe default);
  new `preload_imu_data_source()` and `set_imu_accel_scale_per_axis()` for
  screenshot inspection.
- `gui/workbench/imu_raw_preview.cpp` — "Accel scale:" Shared / Per-axis
  radio toggle with visualization-only tooltip; per-axis sub-plot rendering
  via `ImPlotSpec` line colors (ImPlot v1.0 API; `SetNextLineStyle` is
  obsolete).
- `apps/mscal_gui/main.cpp` — `--imu-data-source` without a smoke-exit mode
  now preloads the CSV into the raw-preview panel (mirrors
  `--open-artifacts`); new `--imu-accel-scale <shared|per-axis>` inspection
  override. Headless smoke contracts unchanged.
- `tests/e2e/e2e_native_gui_imu_accel_preview_scaling.py` — needle checks for
  the toggle, sub-plots, visualization-only labeling, preserved M6i2 needles,
  absence of any gravity constant / removal switch, plus the IMU load smoke
  as a regression guard. Registered in `tests/CMakeLists.txt`.

## Validation actually performed

- `bash scripts/check_env.sh` — 14 OK, 0 WARN, 0 FAIL.
- `cmake --build build/desktop-dev` — clean build.
- Xvfb screenshot inspection at 1280×800 with the committed fixture
  (`tests/fixtures/imu_allan/matlab_reference_input.csv`) preloaded:
  - Shared mode reproduces the M6j9 finding (accel traces pinned to plot
    edges, middle blank) — default behavior unchanged.
  - Per-axis mode shows clear sinusoidal structure on all three axes:
    `accel x` / `accel y` fit to ±0.02 m/s², `accel z` fits to
    9.79…9.83 m/s²; x/y/z line colors match the shared plot and the
    gyroscope plot.
- Xvfb screenshot at 640×900 — M6j7 narrow-viewport single-column fallback
  intact with the per-axis mode active, no horizontal overflow.
- `ctest --test-dir build/desktop-dev -R "native_gui|gui"` — all pass,
  including the new `e2e_native_gui_imu_accel_preview_scaling` and the
  M6i2 `e2e_native_gui_imu_raw_preview` regression needles.
- `bash scripts/build_and_test.sh system-deps` — full baseline (see final
  wave report for the observed count).

## Notes / limitations

- The `accel_scale_per_axis` flag persists for the GUI session only; it is
  intentionally not written to any session or artifact file.
- The gyroscope preview is untouched: its three axes share comparable ranges
  so a shared auto-fit axis remains readable.
