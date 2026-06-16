# EuRoC AprilGrid target-config smoke — M5ax

| Field | Value |
|-------|-------|
| Date | 2026-06-15 |
| Branch | `wave/phase1-m5ax-aprilgrid-target-config-parser` |
| Base commit | `89760aa` (`wave/phase1-m5aw-euroc-aprilgrid-calibration-review`) |
| Dataset root | `/home/point001/lemongrass/datasets/mscal/calibration_datasets` |
| Work root (`/tmp` only) | `/tmp/mscal_euroc_review/m5ax` |
| CLI | `build/headless-ci/apps/mscal_cli/mscal-cli` |

No EuRoC images, CSV files, or generated artifacts from `/tmp` are committed.
This note records the optional real-data smoke confirming that the new
`--target-config` path reproduces the M5aw manual-flag calibration.

Related: [M5aw calibration review](euroc_m5aw_aprilgrid_calibration_review.md),
[AprilGrid detector design](../../aprilgrid_detector_design.md).
Phase 1 signoff (M6b3): [target-config signoff](../target_config_phase1_signoff.md).

---

## 1. Target config

The parser reads the Kalibr-style YAML shipped with the EuRoC sequences
(`cam_april/april_6x6.yaml`, indented keys, single-quoted `target_type`, inline
`#` comments):

```yaml
target_type: 'aprilgrid'
tagCols: 6
tagRows: 6
tagSize: 0.088
tagSpacing: 0.3
```

Field mapping → `AprilGridConfig`: `tagRows→tag_rows`, `tagCols→tag_cols`,
`tagSize→tag_size_m`, `tagSpacing→tag_spacing`, family default `tag36h11`.

## 2. Command (no manual geometry flags)

```bash
DATASET_ROOT=/home/point001/lemongrass/datasets/mscal/calibration_datasets
OUT_ROOT=/tmp/mscal_euroc_review/m5ax
mscal-cli detect-targets-debug \
  --images "$DATASET_ROOT/cam_april/mav0/cam0" --image-format euroc_camera \
  --sensor-id cam0 \
  --target-config "$DATASET_ROOT/cam_april/april_6x6.yaml" \
  --out "$OUT_ROOT/cam_april_cam0_detection_target_config"
# then select-target-observations (uniform 100) + camera-calibrate (default)
```

## 3. Result vs M5aw (manual flags)

| Metric | M5aw (manual flags) | M5ax (`--target-config`) |
|--------|--------------------:|-------------------------:|
| Detection exit | 0 | 0 |
| Successful frames | 378 / 1450 | **378 / 1450** |
| Parsed geometry | 6×6, 0.088, 0.3, tag36h11 | **6×6, 0.088, 0.3, tag36h11** |
| Calibration exit / quality | 0 / passed | **0 / passed** |
| fx / fy / cx / cy | 456.12 / 454.34 / 364.17 / 255.55 | **456.12 / 454.34 / 364.17 / 255.55** |
| RMS (px) | 0.7492513833 | **0.7492513833** |

The detection count and the calibration result are **byte-identical** to M5aw:
the target-config path only changes how the geometry reaches the detector, not
the geometry itself.

## 4. CLI behavior verified

| Case | Result |
|------|--------|
| `--target-config` only (type inferred) | exit 0, target aprilgrid |
| `--target aprilgrid` + matching config | exit 0 |
| `--target checkerboard` + aprilgrid config | exit 1 (mismatch) |
| `--target-config` + `--aprilgrid-tag-rows` | exit 1 (mixing disallowed) |
| missing config file | exit 2 |
| invalid/incomplete config | exit 1 |
| no-AprilGrid build + `--target-config` | parses, then exit 4 (backend unavailable) |

## 5. Conclusion

`--target-config` removes the main AprilGrid workflow friction (manual geometry
flags) without changing detection or calibration behavior. Real EuRoC results
are identical to M5aw. Checkerboard target-config is validated in
[M6b2](euroc_m6b2_checkerboard_target_config_smoke.md); see
[Phase 1 signoff](../target_config_phase1_signoff.md).
