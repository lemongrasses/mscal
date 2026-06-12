# EuRoC selector CLI smoke — M5aq

| Field | Value |
|-------|-------|
| Date | 2026-06-12 |
| Branch | `wave/phase1-m5aq-target-observation-selector-cli` |
| Input | `/tmp/mscal_euroc_review/m5am/cam_checkerboard_cam0_detection/target_observations.yaml` |
| Work root (`/tmp` only) | `/tmp/mscal_euroc_review/m5aq` |

Related: [View selection design](../../target_observation_view_selection_design.md),
[M5ao calibration review](euroc_m5ao_checkerboard_calibration_review.md).

No `/tmp` outputs committed.

---

## Selector

```bash
mscal-cli select-target-observations \
  --observations /tmp/.../target_observations.yaml \
  --out /tmp/mscal_euroc_review/m5aq/selected_uniform100 \
  --strategy uniform_by_observation_order \
  --max-views 100
```

| Metric | Value |
|--------|------:|
| Exit | **0** |
| Input views | 1735 |
| Selected views | **100** |
| Runtime | **~3.0 s** |

Outputs: `target_observations.yaml`, `selection_report.yaml`, `artifacts.yaml`.

---

## Calibration on selected output

```bash
mscal-cli camera-calibrate \
  --observations /tmp/.../selected_uniform100/target_observations.yaml \
  --image-width 752 --image-height 480 --sensor-id cam0 --profile default \
  --out /tmp/mscal_euroc_review/m5aq/calibration_uniform100
```

| Metric | M5aq | M5ao manual uniform100 |
|--------|-----:|---------------------:|
| Exit | 0 | 0 |
| Quality | passed_with_warnings | passed_with_warnings |
| fx / fy | **461.20 / 459.73** | 461.20 / 459.73 |
| cx / cy | 361.33 / 247.86 | 361.33 / 247.86 |
| RMS | **0.562 px** | 0.562 px |
| Calibrate runtime | **~113 s** | ~110 s |

**Conclusion:** `select-target-observations` reproduces M5ao `uniform100` intrinsics and
quality metrics. Selector replaces ad-hoc Python subset scripts for EuRoC workflows.

---

## Caveats

- Coverage / residual-based selection not implemented.
- Full 1735-view calibration still impractical without selection.
- Local EuRoC `sensor.yaml` has no factory intrinsics for numeric comparison.
