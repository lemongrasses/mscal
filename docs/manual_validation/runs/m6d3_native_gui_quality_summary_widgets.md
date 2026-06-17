# M6d3 — native GUI quality summary widgets

| Field | Value |
|-------|-------|
| Branch | `wave/phase1-m6d3-native-gui-quality-summary-widgets` |
| Base | `wave/phase1-m6d2-native-gui-aprilgrid-overlay-polish` (5baac80) |
| Scope | Structured display of `quality_summary` and `gate_results` in camera artifact panel |

## 1. Scope

Before M6d3, the Quality summary section in the native GUI showed only:
- status badge, profile
- warnings, rejection reasons
- checks table (boolean per check)
- calibration_report.md plain-text preview

The `quality_summary` and `gate_results` blocks added in M6a2 were loaded but
not displayed in structured form.

After M6d3, the camera artifact panel additionally shows:

- **Quality Summary table**: structured numeric metrics from `quality_summary:`
- **Quality Gate Decisions table**: one row per gate from `gate_results:`, with
  color-coded pass/warning/fail decision column

The markdown report preview is preserved and unchanged.

## 2. quality_summary fields displayed

| GUI label | YAML key | Notes |
|-----------|----------|-------|
| decision | `decision_summary` | text summary of overall gate outcome |
| view_count | `view_count` | integer |
| correspondence_count | `correspondence_count` | integer |
| rms_reprojection_error_px | `rms_reprojection_error_px` | double |
| max_reprojection_error_px | `max_reprojection_error_px` | optional double |
| mean_reprojection_error_px | `mean_reprojection_error_px` | optional double |
| median_reprojection_error_px | `median_reprojection_error_px` | optional double |
| severe_residual_count | `severe_residual_count` | integer |
| severe_residual_fraction | `severe_residual_fraction` | optional double |

## 3. gate_results table behavior

Columns: `gate`, `decision`, `value`, `warn threshold`, `fail threshold`, `reason`

Decision colors:
- `pass` → green
- `warning` → yellow
- `fail` → red
- other/empty → neutral text

Missing optional columns (`value`, `warning_threshold`, `failure_threshold`)
show `n/a`.

## 4. Fallback behavior for old bundles

Old bundles without `quality_summary` or `gate_results` (e.g.,
`examples/artifacts/camera_calibrate_minimal/quality.yaml`) continue to load
without error. The parser null-guards missing YAML nodes:

```cpp
void parse_quality_summary(const YAML::Node& node, ...) {
  if (!node || !node.IsMap()) return;  // silently skipped if absent
  ...
}
```

The `quality_summary_data` optional remains empty; the `gate_results` vector
remains empty. Existing status badge / checks table display is unchanged.

## 5. Implementation

| File | Change |
|------|--------|
| `gui/workbench/artifact_bundle_model.hpp` | Added `CameraQualitySummary`, `CameraQualityGateResult` structs; added `quality_summary_data` and `gate_results` fields to `CameraArtifactSummary` |
| `gui/workbench/artifact_bundle_loader.cpp` | Added `parse_quality_summary()` and `parse_gate_results()` functions; called from quality.yaml load block |
| `gui/workbench/camera_panel.cpp` | Extended `draw_quality_section()` to render Quality Summary table and Quality Gate Decisions table; added `gate_decision_color()` helper |

## 6. Tests

| Test | Type | Result |
|------|------|--------|
| `e2e_native_gui_quality_summary_widgets` | Python source + doc check | pass |
| `e2e_native_gui_skeleton` | Docs/sources presence | pass |
| `e2e_native_gui_target_observation_review` | M6d1 doc check | pass |
| `e2e_native_gui_aprilgrid_overlay_label` | M6d2 label check | pass |

Source checks verified:
- `CameraQualitySummary`, `CameraQualityGateResult` in model header
- `parse_quality_summary`, `parse_gate_results` in loader
- `Quality Summary`, `Quality Gate Decisions`, `gate_decision_color` in panel
- null-guard for old bundle tolerance

## 7. Runtime validation status

No desktop runtime available. Compiled GUI tests require `MSCAL_WITH_GUI=ON`
(desktop-dev preset). Visual layout of the new tables was not confirmed on-screen.

## 8. Validation commands and results

```bash
bash scripts/check_env.sh
# Environment: PARTIALLY ready (system-deps only)

ctest --test-dir build/system-deps -R gui --output-on-failure
# All gui tests pass

ctest --test-dir build/system-deps -R camera --output-on-failure
# All camera tests pass

bash scripts/build_and_test.sh system-deps
# 54/54 tests passed
```

## 9. Known limitations

- No desktop runtime validation.
- Old example bundles (`camera_calibrate_minimal`) do not contain `quality_summary`
  or `gate_results` — the new sections simply do not appear for those bundles.
- No structured display of `quality.yaml` → `residual_metrics` (remains available
  via markdown preview).
- No structured quality_summary / gate_results display for IMU bundles.

## 10. Recommended next waves

1. **M6e1** — camera-calibrate image-size defaults from EuRoC `sensor.yaml`
2. **M6d4** — refresh `examples/artifacts/camera_*_minimal` to current six-file
   bundles including `quality_summary` and `gate_results`
3. **M6f1** — Phase 1 calibration pipeline consolidation
