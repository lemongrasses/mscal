# M6d2 — native GUI AprilGrid overlay polish

| Field | Value |
|-------|-------|
| Branch | `wave/phase1-m6d2-native-gui-aprilgrid-overlay-polish` |
| Base | `wave/phase1-m6d1-native-gui-target-observation-review` (d39d6dc) |
| Scope | AprilGrid-aware corner labels in detected-corner overlay |

## 1. Scope

Before M6d2, **Show corner IDs** in the Image overlay displayed raw numeric global
IDs for AprilGrid observations. `id: 35` gave no information about which tag or
corner position it represented.

After M6d2, AprilGrid overlays show **tag-aware labels** in the format
`t<tag_id> r<tag_row>c<tag_col> <TL|TR|BR|BL>`. Checkerboard overlay is
unchanged (numeric IDs only). Residual overlay renders visual circles/vectors
with no text labels — tag-aware labeling does not apply there.

## 2. AprilGrid label convention (checkerboard: unchanged)

```
global_corner_id = tag_id * 4 + corner_k

tag_id   = corner_id / 4
corner_k = corner_id % 4   (0=TL, 1=TR, 2=BR, 3=BL)
tag_row  = tag_id / tag_cols
tag_col  = tag_id % tag_cols

label = "t<tag_id> r<tag_row>c<tag_col> <corner_name>"
```

Examples:

| global id | tag_rows | tag_cols | label |
|-----------|----------|----------|-------|
| 0 | 4 | 4 | `t0 r0c0 TL` |
| 1 | 4 | 4 | `t0 r0c0 TR` |
| 2 | 4 | 4 | `t0 r0c0 BR` |
| 3 | 4 | 4 | `t0 r0c0 BL` |
| 35 | 3 | 3 | `t8 r2c2 BL` |
| 63 | 4 | 4 | `t15 r3c3 BL` |

Out-of-range or invalid ids fall back to numeric label; no crash.

## 3. Implementation

| File | Change |
|------|--------|
| `gui/workbench/camera_overlay_model.hpp` | Added `AprilGridLabelConfig { int tag_rows; int tag_cols; }` and `std::optional<AprilGridLabelConfig> aprilgrid_label_config` on `CameraTargetObservations` |
| `gui/workbench/camera_target_observations_loader.cpp` | Parses `target_config.aprilgrid_tag_rows` / `aprilgrid_tag_cols` when `target_type == "aprilgrid"` |
| `gui/workbench/camera_overlay_draw.hpp` | Added `aprilgrid_corner_label()` declaration; added `std::optional<AprilGridLabelConfig> aprilgrid_config` to `CameraOverlayRenderOptions` |
| `gui/workbench/camera_overlay_draw.cpp` | Implemented `aprilgrid_corner_label()`; used tag-aware label in `draw_camera_corner_overlay` when config available |
| `gui/workbench/camera_panel.cpp` | Passes `ui.loaded.aprilgrid_label_config` to `corner_opts.aprilgrid_config` |

## 4. Tests

| Test | Type | Result |
|------|------|--------|
| `e2e_native_gui_aprilgrid_overlay_label` | Python model + source check | pass |
| `e2e_native_gui_skeleton` | Docs/sources presence | pass |
| `e2e_native_gui_target_observation_review` | M6d1 doc check | pass |

Label formula test cases (Python reimplementation of C++ formula):
- id 0 → `t0 r0c0 TL` ✓
- id 1 → `t0 r0c0 TR` ✓
- id 2 → `t0 r0c0 BR` ✓
- id 3 → `t0 r0c0 BL` ✓
- id 35 (3×3) → `t8 r2c2 BL` ✓
- id 36 (3×3, out-of-range) → `None` (fallback) ✓
- negative id → `None` (fallback) ✓

Compiled GUI unit tests require `MSCAL_WITH_GUI=ON` (desktop-dev preset); not
run in headless CI. No desktop runtime was available in this environment.

## 5. Runtime validation status

No desktop runtime was available. Functional overlay behavior (tag-aware labels
appearing correctly on-screen) was not validated visually in this wave.

The label formula is mathematically verified by the Python test, and production
source files are checked for all required symbols. GUI compiled build would require
`cmake --preset desktop-dev` with vcpkg.

## 6. Validation commands and results

```bash
bash scripts/check_env.sh
# Environment: PARTIALLY ready (system-deps only)

ctest --test-dir build/system-deps -R gui --output-on-failure
# e2e_native_gui_skeleton: pass
# e2e_native_gui_target_observation_review: pass
# e2e_native_gui_aprilgrid_overlay_label: pass

ctest --test-dir build/system-deps -R camera --output-on-failure
# camera tests: pass

bash scripts/build_and_test.sh system-deps
# 52/52 tests passed
```

## 7. Known limitations

- No desktop runtime validation (no GUI window, no visual overlay confirmed).
- Residual overlay has no text labels — tag-aware formatting does not apply there.
- If `target_config:` block is absent from the YAML (older files), fallback to
  numeric IDs; no error emitted.
- No structured quality_summary / gate_results UI (tracked as M6d3).

## 8. Recommended next waves

1. **M6d3** — native GUI quality summary widgets: structured display of
   `quality_summary` / `gate_results` instead of only markdown preview.
2. **M6e1** — camera-calibrate image-size defaults from EuRoC `sensor.yaml`:
   reduce manual `--image-width` / `--image-height` friction.
3. **M6f1** — calibration pipeline Phase 1 consolidation.
