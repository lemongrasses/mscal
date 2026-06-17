# EuRoC camera-config real smoke — M6e2

| Field | Value |
|-------|-------|
| Date | 2026-06-17 |
| Branch | `wave/phase1-m6e2-euroc-camera-config-real-smoke` |
| Base commit | `169a382` (`wave/phase1-m6e1-camera-calibrate-sensor-yaml-image-size`) |
| Status | **Passed** — `--camera-config` produces byte-identical results to explicit `--image-width`/`--image-height` |

---

## 1. Purpose

Validate that `camera-calibrate --camera-config <sensor.yaml>` correctly reads
`resolution: [width, height]` from real EuRoC/Kalibr `sensor.yaml` files and
produces calibration results equivalent to explicit `--image-width`/`--image-height`.

---

## 2. Dataset root

```
/home/point-3050/lemongrass/datasets/mscal/calibration_datasets
```

---

## 3. sensor.yaml files tested

| File | Parsed resolution |
|------|-----------------|
| `cam_april/mav0/cam0/sensor.yaml` | `[752, 480]` ✓ |
| `cam_checkerboard/mav0/cam0/sensor.yaml` | `[752, 480]` ✓ |

Both files contain the `resolution:` field at the top level within a YAML map
alongside `T_BS`, `rate_hz`, and other fields. The parser correctly extracts
only `resolution` and ignores all other content.

---

## 4. AprilGrid — cam_april/cam0

### Detection

```bash
detect-targets-debug \
  --images cam_april/mav0/cam0 --image-format euroc_camera \
  --sensor-id cam0 \
  --target-config cam_april/april_6x6.yaml
```

| Metric | Value |
|--------|-------|
| Total frames | 1450 |
| Successful | 378 |
| Observations written | 378 |

### View selection

```bash
select-target-observations --max-views 100 --strategy uniform_by_observation_order
```

378 → 100 views selected.

### Calibration results

```bash
camera-calibrate \
  --observations selected100/target_observations.yaml \
  --camera-config cam_april/mav0/cam0/sensor.yaml \
  --sensor-id cam0 --profile default
```

| Metric | --camera-config | --image-width 752 --image-height 480 | Match |
|--------|----------------|--------------------------------------|-------|
| image_size | 752×480 | 752×480 | ✓ |
| quality_status | passed | passed | ✓ |
| fx | 456.12327295095116 | 456.12327295095116 | ✓ |
| fy | 454.33948831300245 | 454.33948831300245 | ✓ |
| cx | 364.17187572474484 | 364.17187572474484 | ✓ |
| cy | 255.5491128219046 | 255.5491128219046 | ✓ |
| RMS (px) | 0.749251 | 0.749251 | ✓ |
| result.yaml diff | **(files identical)** | — | ✓ |

Reference (M5aw): fx/fy ≈ 456.12 / 454.34, RMS ≈ 0.749 px. **Match.**

---

## 5. Checkerboard — cam_checkerboard/cam0

### Detection

```bash
detect-targets-debug \
  --images cam_checkerboard/mav0/cam0 --image-format euroc_camera \
  --sensor-id cam0 \
  --target-config cam_checkerboard/checkerboard_7x6.yaml \
  --checkerboard-profile robust
```

| Metric | Value |
|--------|-------|
| Total frames | 2376 |
| Successful | 1735 |
| Observations written | 1735 |

### View selection

1735 → 100 views selected.

### Calibration results

```bash
camera-calibrate \
  --observations selected100/target_observations.yaml \
  --camera-config cam_checkerboard/mav0/cam0/sensor.yaml \
  --sensor-id cam0 --profile default
```

| Metric | --camera-config | --image-width 752 --image-height 480 | Match |
|--------|----------------|--------------------------------------|-------|
| image_size | 752×480 | 752×480 | ✓ |
| quality_status | passed_with_warnings | passed_with_warnings | ✓ |
| fx | 461.20348995003127 | 461.20348995003127 | ✓ |
| fy | 459.7329824235316 | 459.7329824235316 | ✓ |
| cx | 361.3272449137667 | 361.3272449137667 | ✓ |
| cy | 247.8579733072985 | 247.8579733072985 | ✓ |
| RMS (px) | 0.5617 | 0.5617 | ✓ |
| result.yaml diff | **(files identical)** | — | ✓ |

Reference (M5ao / M6b2): fx/fy ≈ 461.20 / 459.73, RMS ≈ 0.562 px. **Match.**

---

## 6. Negative diagnostics

### N1 — Dimension mismatch: explicit 640×480 vs sensor.yaml 752×480

```bash
camera-calibrate \
  --observations cam_april_selected100/target_observations.yaml \
  --camera-config cam_april/mav0/cam0/sensor.yaml \
  --image-width 640 --image-height 480 \
  ...
```

| Expected | Actual |
|----------|--------|
| exit 1 | exit 1 ✓ |
| `(arguments)` in stderr | ✓ |
| mismatch wording | `explicit image dimensions do not match --camera-config resolution (752x480 vs 640x480).` ✓ |

### N2 — Missing camera-config file

```bash
camera-calibrate \
  --observations cam_april_selected100/target_observations.yaml \
  --camera-config /tmp/.../no_such_sensor.yaml \
  ...
```

| Expected | Actual |
|----------|--------|
| exit 2 | exit 2 ✓ |
| `(dataset)` in stderr | ✓ |
| file-not-found wording | `failed to read camera config: .../no_such_sensor.yaml: file not found` ✓ |

---

## 7. Conclusion

- `--camera-config` reads `resolution: [752, 480]` from real EuRoC `sensor.yaml` (both `cam_april` and `cam_checkerboard`).
- Calibration results with `--camera-config` are **byte-identical** to explicit `--image-width 752 --image-height 480` for both target types.
- `T_BS`, `rate_hz`, `comment`, and all other `sensor.yaml` fields are ignored as intended.
- Dimension mismatch and missing-file diagnostics work correctly on real data.
- All M6e1 E2E cases still pass (70/70).

---

## 8. Known limitations

- `sensor.yaml` intrinsics and distortion are not used as solver priors (Phase 1 scope).
- `sensor.yaml` extrinsics (`T_BS`) are not imported; no camchain phase.
- Image-size inference from image files is not implemented.
- Full-sequence calibration remains impractical without `select-target-observations` (1735+ views).
- `imu_april/cam1` dataset has 0 images — not evaluated here.
- `cam_checkerboard/cam1` not evaluated (documented M5ai dataset gap).
