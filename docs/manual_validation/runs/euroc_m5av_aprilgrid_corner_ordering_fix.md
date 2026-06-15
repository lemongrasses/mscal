# EuRoC AprilGrid corner-ordering fix — M5av

| Field | Value |
|-------|-------|
| Date | 2026-06-15 |
| Branch | `wave/phase1-m5av-aprilgrid-corner-ordering-fix` |
| Base commit | `b92b638` (`wave/phase1-m5au-euroc-aprilgrid-real-smoke`) |
| Dataset root | `/home/point001/lemongrass/datasets/mscal/calibration_datasets` |
| Work root (`/tmp` only) | `/tmp/mscal_euroc_review/m5av_id` |
| CLI | `build/headless-ci/apps/mscal_cli/mscal-cli` |

No EuRoC images, CSV files, or generated artifacts from `/tmp` are committed.
This note records the root-cause analysis and **actual** before/after results of
the AprilGrid corner-ordering fix.

Related: [AprilGrid detector design](../../aprilgrid_detector_design.md),
[M5au real smoke](euroc_m5au_aprilgrid_real_smoke.md),
[camera intrinsics layer](../../camera_intrinsics_layer.md).

---

## 1. Root-cause hypothesis (entering M5av)

M5au showed AprilGrid detection working on real EuRoC images but
`camera-calibrate` failing badly (RMS ≈ 35–45 px, ~90% severe residuals). The
suspected cause was the M5at corner-ordering heuristic, which reclassified
apriltag's four corners into M5as `0=TL,1=TR,2=BR,3=BL` **by image position**
(`TL=min(x+y)`, `BR=max(x+y)`, `TR=max(x−y)`, `BL=min(x−y)`). This is only valid
for tags rotated < 45° in the image.

## 2. apriltag native corner convention (verified, not guessed)

A standalone probe rendered `tag36h11` id 0 upright and at 0/90/180/270° and
printed `det->p[0..3]`:

- For an upright tag (image y-down) the corners wrap **counter-clockwise**:
  `p[0]=bottom-left, p[1]=bottom-right, p[2]=top-right, p[3]=top-left`.
- `p[]` is **tag-local / orientation-aware**: e.g. `p[3]` tracks the tag's
  physical top-left corner through every rotation (image-TL→TR→BR→BL as the image
  rotates 0/90/180/270° CW). apriltag decodes the payload, so the indices are
  locked to the tag's own frame, independent of image rotation.

Therefore any fixed index map from `p[]` to `corner_k` is automatically
rotation-invariant. The remaining question is *which* fixed map matches the
EuRoC/Kalibr board convention encoded by the M5as object-point builder.

## 3. Which fixed map? (determined empirically on real data)

For a planar target, a homography absorbs any global affine/projective transform
of the object coordinates, so a global flip/rotation/scale of the convention
would still give ~0 residual. A large per-point homography residual therefore
isolates a genuine correspondence error. Fitting a planar homography from M5as
object points to detected image points over the densest real views:

- **Tag-center homography** (layout only): median residual **0.46 px** → the
  tag-id → grid-cell layout and pitch/spacing are correct.
- **Full-corner homography** (M5at output, `out[k]=p[3−k]`): median **30–47 px**
  → the within-tag corner labelling is wrong.

Testing all eight dihedral assignments of `apriltag p[j] → object corner_k`:

| Assignment | imu_april resid | cam_april resid |
|------------|----------------:|----------------:|
| **identity `corner_k = p[k]`** | **1.07 px** | **2.94 px** |
| reverse `p[3−k]` (M5at fix) | 37.95 | 38.74 |
| other 6 dihedral perms | 32–71 | 41–99 |

Only the **identity** map is geometrically consistent (≈ 1–3 px = EuRoC lens
distortion on a pinhole homography). All others leave ≈ 30–100 px.

## 4. Old heuristic failure mode

Real EuRoC views are near-upright (rotation < 45°), so the M5at image-position
heuristic mostly *agreed* with a tag-local map — which is why the M5av synthetic
rotation tests were necessary but the heuristic's small RMS improvement
(44.9 → 38.7 px) on real data was misleading. The dominant error was that the
heuristic (and the original top-row-first synthetic fixture) encoded the
**vertically-mirrored** board convention relative to the real Kalibr board. The
fix is the corner-index map *and* a fixture layout that matches the real board.

## 5. Fix summary

- `backends/apriltag_detector/src/apriltag_aprilgrid_detector.cpp`:
  `order_corners_tl_tr_br_bl` now passes apriltag's tag-local corners through by
  identity, `out[k] = p[k]`, replacing the `min/max(x±y)` heuristic.
- Synthetic fixtures (`generate_aprilgrid_images.cpp`) lay tags out
  **bottom-row-first** (tag id 0 at image bottom-left) to match the EuRoC/Kalibr
  board convention; added lossless `k*90°` rotation support for rotated fixtures.
- No change to the M5as object-point convention, the `target_observations`
  schema, the solver, or checkerboard behaviour.

## 6. Synthetic rotated-fixture validation

`aprilgrid_3x3{,_rot90,_rot180,_rot270}.png` are the same grid rotated by
`k*90°`. With the identity map, every global corner id transforms **rigidly**
with the image (max residual ≤ 1.5 px, just integer rounding of the 90° rotation)
and the tag-id set is identical across rotations. Under the old heuristic the
same assertion was off by ~one tag side (~96 px). Covered by
`tests/unit/test_apriltag_detector_backend.cpp` and
`tests/e2e/e2e_detect_targets_debug.py`.

## 7. EuRoC rerun result (`--profile default`, 100-view uniform subset)

```bash
DATASET_ROOT=/home/point001/lemongrass/datasets/mscal/calibration_datasets
OUT=/tmp/mscal_euroc_review/m5av_id
mscal-cli detect-targets-debug --images $DATASET_ROOT/<ds>/mav0/cam0 \
  --image-format euroc_camera --sensor-id cam0 --target aprilgrid \
  --aprilgrid-tag-rows 6 --aprilgrid-tag-cols 6 --aprilgrid-tag-size 0.088 \
  --aprilgrid-tag-spacing 0.3 --aprilgrid-family tag36h11 \
  --detector apriltag_aprilgrid --out $OUT/<ds>_detect
mscal-cli select-target-observations --observations $OUT/<ds>_detect/target_observations.yaml \
  --out $OUT/<ds>_sel100 --strategy uniform_by_observation_order --max-views 100
mscal-cli camera-calibrate --observations $OUT/<ds>_sel100/target_observations.yaml \
  --image-width 752 --image-height 480 --sensor-id cam0 --solver opencv_pinhole \
  --camera-model pinhole --profile default --out $OUT/<ds>_calib
```

| Stream | Detect yield | exit | quality | fx | fy | cx | cy | RMS px | reproj max px | severe corners |
|--------|-------------:|-----:|---------|---:|---:|---:|---:|-------:|--------------:|---------------:|
| imu_april cam0 | 1376/1439 (96%) | 0 | **passed** | 450.90 | 450.48 | 357.72 | 240.26 | **0.749** | 1.51 | 0 / 3704 |
| cam_april cam0 | 378/1450 (26%) | 0 | **passed** | 456.12 | 454.34 | 364.17 | 255.55 | **0.749** | 1.70 | 0 / 2208 |

Detection yields are unchanged from M5au (the fix relabels corners, it does not
change which tags are detected). Recovered intrinsics are close to the known
EuRoC cam0 values (~458/457/367/248).

## 8. Comparison with M5au

| Stream | M5au RMS | M5au quality | M5av RMS | M5av quality |
|--------|---------:|--------------|---------:|--------------|
| cam_april cam0 | 44.9 | failed | **0.749** | **passed** |
| imu_april cam0 | 34.4 | failed | **0.749** | **passed** |

A ~45×–47× reduction in RMS; all three evaluated streams now pass the `default`
quality gate. Formal multi-stream signoff:
[euroc_m5aw_aprilgrid_calibration_review.md](euroc_m5aw_aprilgrid_calibration_review.md).

## 9. Remaining limitations

- No Kalibr `april_6x6.yaml` auto-import (manual flags only).
- No frame filtering / coverage scoring; `cam_april` yield stays low (26–29%)
  because the board is often out of view on stereo trajectories.
- No GUI overlay, stereo, or IMU-camera calibration.
- Synthetic fixtures carry a ~15 px planar-homography floor from the
  `apriltag_to_image` quiet-zone border (detected black-square corners are inset
  from the rendered tile); this is a fixture-accuracy detail and does not affect
  the id/ordering/rotation tests. Real data has no such floor (≈ 0.75 px RMS).

## 10. Regression

- `headless-ci`: 50/50 ctest passed; `check_core_includes --strict`: 0 violations.
- `no-aprilgrid`: 49/49 ctest passed.
