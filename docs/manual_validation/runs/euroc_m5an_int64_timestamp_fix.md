# EuRoC target_observations int64 timestamp fix — M5an

| Field | Value |
|-------|-------|
| Date | 2026-06-05 |
| Branch | `wave/phase1-m5an-target-observations-int64-timestamp` |
| Base | `8ad1c03` (`wave/phase1-m5am-euroc-real-dataset-smoke`) |
| Blocker from M5am | `camera-calibrate` exit 2 — `timestamp_ns: yaml-cpp: bad conversion` on ~1.4×10¹⁸ ns |

Related: [M5am real-data smoke](euroc_m5am_real_dataset_smoke.md),
[EuRoC adapter design](../../euroc_dataset_adapter_design.md).

---

## Root cause

`target_observations_reader.cpp` parsed each observation `timestamp_ns` with
`require_int()` (`yaml-cpp` → `int`, 32-bit). EuRoC `euroc_camera` preserves true
nanosecond epoch timestamps in `target_observations.yaml` (e.g.
`1403709004187836928`). Values above ~2×10⁹ overflow 32-bit parsing and fail before
calibration.

The YAML **writer** (`target_observation_yaml.cpp`) already emits
`frame.t.nanoseconds()` as int64-safe scalars; only the **reader** was narrow.

---

## Fix

- Added `require_int64()` in `target_observations_reader.cpp`.
- `timestamp_ns` → `std::int64_t` → `Timestamp::from_nanoseconds()`.
- Policy: `timestamp_ns >= 0`; non-scalar / non-integer / out-of-range int64 rejected.
- Other integer fields (`frame_index`, corner `id`, `row`, `col`, counts) unchanged as `int`.

---

## Automated validation

| Layer | Result |
|-------|--------|
| Unit `unit_target_observations_reader` | PASS — EuRoC ns, int64 max−1, overflow, negative, non-numeric; existing fixtures unchanged |
| Fixture | `tests/fixtures/target_observations/checkerboard_large_timestamp_ns.yaml` |
| E2E `e2e_camera_calibrate` (K2) | PASS — synthetic fixture with all `timestamp_ns` → `1403708994187836928`, exit 0, quality **passed** |
| CTest headless-ci | **43/43** |
| Boundary scanner | **0** violations |

---

## EuRoC calibration rerun (M5am detection output)

Input: `/tmp/mscal_euroc_review/m5am/cam_checkerboard_cam0_detection/target_observations.yaml`
(1735 successful views from M5am `detect-targets-debug`).

| Run | Exit | Notes |
|-----|-----:|-------|
| Full 1735 views, default profile | — | Started; CPU-bound OpenCV solve (writes outputs at end). Not waited in M5an doc window. |
| **Subset 20 views** (same file, first 20 observations) | **0** | Parse + calibrate **unblocked** |

### Subset 20-view results (`/tmp`, not committed)

| Metric | Value |
|--------|------:|
| Quality | **passed_with_warnings** |
| Views | 20 |
| Points | 840 |
| fx / fy | 706.67 / 698.20 |
| cx / cy | 370.17 / 258.97 |
| RMS reproj | 0.664 px |
| Reproj RMSE / max | 0.664 / 7.58 px |
| Residual max | 7.58 px |
| Outputs | Six production files + `artifacts.yaml` (indexed paths valid) |

**Conclusion:** M5am `camera-calibrate` blocker is **resolved**. Full-sequence calibration is a runtime/quality exercise (1735 views), not a timestamp-parse issue.

**Caveats:** 20-view subset is not a sign-off; motion log + partial board visibility still apply. AprilGrid sequences remain detector-blocked. IMU Allan caveats unchanged.

**Follow-up (M5ao):** [Checkerboard calibration review](euroc_m5ao_checkerboard_calibration_review.md) — `uniform100` (~110 s) is the practical subset; local `sensor.yaml` has no intrinsics for numeric comparison; full 1735-view run exceeds 45 min timeout.

---

## Recommended next branch

`wave/phase1-m5ap-euroc-checkerboard-frame-selection-design` — view sampling / quality filter before calibrate.
