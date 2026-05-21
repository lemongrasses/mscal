# Run notes: camera_checkerboard_smoke_001 detection robustness (M4n)

| Field | Value |
|-------|-------|
| Branch | `wave/phase1-m4n-checkerboard-detection-robustness` |
| Dataset | `/home/point001/lemongrass/datasets/mscal/camera_checkerboard_smoke_001` |
| Board (inner corners) | rows=8, cols=9, square_size=0.06 m |
| Work dir | `/tmp/mscal_camera_smoke/camera_checkerboard_smoke_001_m4n` |
| Prior review | [M4m calibration review](camera_checkerboard_smoke_001_review.md) |

## Task 1: Baseline detection (reproduced)

Command: `detect-targets-debug` with default profile (implicit), same as M4m.

| Metric | Result |
|--------|--------|
| Frames | 31 |
| Successful | **23** |
| Failed | **8** |
| Match M4m | **Yes** |

**Failed frames (all `checkerboard not found`):**

- left10.png, left11.png, left12.png, left13.png, left14.png, left15.png, left16.png, left17.png

Output: `/tmp/mscal_camera_smoke/camera_checkerboard_smoke_001_m4n/detection_baseline`

## Important context: pre-M4n default flags

The `opencv_checkerboard` backend **already** used OpenCV
`CALIB_CB_ADAPTIVE_THRESH | CALIB_CB_NORMALIZE_IMAGE` before this wave (no
`FAST_CHECK`). M4n did **not** change default behavior; it only made flags
explicit and added an optional **robust** profile.

## Task 2: Image metadata (automated)

Helper: `tools/inspect_checkerboard_images.py` (requires OpenCV for PNG decode).

All 31 frames decode as **1280×720** grayscale PNGs. No unreadable files.

**Grayscale stats (selected):**

| Group | Mean (approx) | Stddev (approx) | Notes |
|-------|---------------|-----------------|-------|
| Strong detect (e.g. left1) | ~113 | ~62 | Higher contrast spread |
| Weak reproj, detected (left7–9, left18–19) | ~100–109 | ~52–57 | Lower mean/std; left8 max=253, left9 max=246 |
| Failed block (left10–17) | ~102–108 | ~50–57 | Contiguous segment; left10 lowest mean (~102) |

**Interpretation (metadata only, not visual):**

1. Failed frames are **not** corrupt or wrong resolution — they load normally.
2. The failure block aligns with **lower global contrast** (lower mean and stddev)
   than early “left” views, consistent with one **degraded capture segment**
   (motion blur, defocus, glare, or partial board visibility are plausible; needs
   human visual inspection to confirm).
3. Worst **reprojection** views (left7–9) sit **immediately before** the
   undetected block — same segment degradation, not independent random outliers.

## Task 3–5: Detector profiles and tests

**Added:**

- `request.options["checkerboard_profile"]`: `default` | `robust`
- Per-flag overrides: `adaptive_threshold`, `normalize_image`, `fast_check` (string booleans)
- CLI: `--checkerboard-profile default|robust` on `detect-targets-debug`

| Profile | OpenCV `findChessboardCorners` flags |
|---------|--------------------------------------|
| `default` | `ADAPTIVE_THRESH` + `NORMALIZE_IMAGE` (unchanged from pre-M4n) |
| `robust` | default + `FILTER_QUADS` + `CLUSTERING` (no `FAST_CHECK`) |

Unit tests extended in `test_opencv_checkerboard_detector.cpp` (default/robust
synthetic detect, invalid profile, blank still fails). E2E test **J** for robust CLI.

## Task 6: Robust profile on real data

Command: `--checkerboard-profile robust`

| Metric | Baseline | Robust |
|--------|----------|--------|
| Successful | 23 | **23** |
| Failed | 8 | **8** |
| Newly recovered | — | **0** |
| Regressions | — | **0** |

Failed set unchanged: left10–left17.

Output: `/tmp/mscal_camera_smoke/camera_checkerboard_smoke_001_m4n/detection_robust`

## Task 7: Calibration with robust observations

**Skipped** — robust profile did not increase `successful_frame_count`.

## Answers to M4n questions

1. **Why do left10–17 fail?**  
   Images are valid PNGs; automated stats suggest **lower contrast / flatter
   histogram** in a contiguous segment, not file corruption. Likely hard for
   `findChessboardCorners` due to **capture quality** (blur, exposure, partial
   board, motion) — confirm with visual inspection.

2. **Can OpenCV flags help?**  
   **Not on this dataset** beyond the existing adaptive+normalize path.
   Adding `FILTER_QUADS` + `CLUSTERING` (**robust** profile) recovered **no**
   additional frames.

3. **Next wave focus?**  
   - **Not** default detector flag changes (no evidence).  
   - **Optional robust profile** remains available for diagnostics.  
   - **Primary:** review **manual view quality / filtering** for calibration
     (weak reproj on left7–9, left18–19 with 23 detected views).  
   - **Secondary:** **data recapture guidance** for left7–left17 segment if
     more views are required.

## Regression (Task 10)

- Build: `cmake --preset headless-ci` + `cmake --build --preset headless-ci` — OK
- CTest: **33/33** passed (includes new unit + E2E robust test)
- Boundary scanner: **0 violations** (25 core headers)

## Recommendation

| Priority | Action |
|----------|--------|
| 1 | Keep **default** profile as production default; expose **robust** as optional diagnostic only |
| 2 | Do **not** force robust as default without new evidence |
| 3 | Next branch: **`wave/phase1-m4o-camera-view-filtering-review`** — address weak reproj on detected frames; undetected left10–17 need recapture or different detector family (out of Phase 1 scope) |
| Alt | **`wave/phase1-m4o-camera-data-recapture-guidance`** if team prioritizes filling the 8-frame gap over reproj polish |

**Not recommended next:** `wave/phase1-m4o-camera-real-data-rerun-with-robust-profile` (no detection gain on this dataset).
