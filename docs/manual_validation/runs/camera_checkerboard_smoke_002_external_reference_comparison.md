# External reference comparison: camera_checkerboard_smoke_002 (M4r)

| Field | Value |
|-------|-------|
| Date | 2026-05-21 |
| Branch | `wave/phase1-m4r-camera-external-reference-comparison` |
| Dataset | `/home/point001/lemongrass/datasets/mscal/camera_checkerboard_smoke_002` |
| mscal outputs | `/tmp/mscal_camera_smoke/camera_checkerboard_smoke_002/calibration/` (not committed) |
| Prior run | [smoke_002 M4q](camera_checkerboard_smoke_002.md) |

No generated YAML or external reference files are committed to the repository.

## Non-equivalent workflow (M4s clarification)

**User clarification:** The external software calibration was **not** run on the
same full image set as mscal smoke_002. It used **only a subset** of images.

Therefore:

- The observed **~8–9% focal-length difference** (mscal ~578 px vs external ~532 px)
  must **not** be treated as a direct mscal solver discrepancy or bug.
- This note is a **sanity check** (board geometry, ballpark intrinsics), not
  workflow-equivalent validation.
- **Do not** tune mscal solver flags or calibration code based on this comparison.

A **workflow-equivalent** comparison would require all of the following to match:

| Requirement |
|-------------|
| Same image set (same files on disk) |
| Same accepted views after detection/filtering |
| Same board geometry (inner rows/cols, square size) |
| Same image resolution |
| Same distortion model (e.g. pinhole radtan) |
| Same calibration / OpenCV flags |
| Documented outlier filtering policy |

smoke_002 remains the **frozen Phase 1 reference** regardless; see
[`camera_checkerboard_smoke_002_reference_freeze.md`](camera_checkerboard_smoke_002_reference_freeze.md).

## Task 1: External reference files

| Path | Present locally |
|------|-----------------|
| `.../reference/cam_left_0607.yml` | **No** |
| `.../reference/cam_left_0607_new.yml` | **No** |
| `.../reference/` directory | **Does not exist** |

**Action for reproducibility:** Place both YAML files under:

```text
/home/point001/lemongrass/datasets/mscal/camera_checkerboard_smoke_002/reference/
```

This comparison uses the **user-provided expected values** below. File identity
(`cam_left_0607` vs `cam_left_0607_new`) was **not verified** locally; user states
both should be identical OpenCV-style calibrations.

### External calibration (expected)

| Parameter | Value |
|-----------|-------|
| fx | 531.8912315810556 px |
| fy | 534.7817189289246 px |
| cx | 629.1397668812574 px |
| cy | 380.7845574245499 px |
| k1 | −0.048937662574743 |
| k2 | 0.029270104054843 |
| p1 | −0.001133303991392 |
| p2 | −0.000253316490851 |
| k3 | −0.013507050686249 |
| board_width (inner cols) | 9 |
| board_height (inner rows) | 8 |
| square_size | 0.06 m |

## Task 2: mscal smoke_002 calibration

Source: M4q pipeline, default detector profile, 104 views.

| Parameter | Value |
|-----------|-------|
| fx | 578.152350 px |
| fy | 580.006445 px |
| cx | 635.353540 px |
| cy | 374.190091 px |
| k1 | −0.076838 |
| k2 | 0.069531 |
| p1 | −0.000634 |
| p2 | −0.000797 |
| k3 | −0.034954 |
| Quality | **passed** |
| Solver RMS | 0.535 px |
| Reproj RMSE | 0.535 px |
| Max reprojection | 3.648 px |
| view_count | 104 |
| observation_count | 7488 |
| Board (mscal) | inner rows=8, cols=9, square=0.06 m |

## Task 3: Difference table

Image size for FOV / principal-point offset: **1280 × 720**.

### Intrinsics (Δ = mscal − external)

| Quantity | External | mscal | Δ (absolute) | Δ (relative) |
|----------|----------|-------|--------------|--------------|
| fx | 531.891 | 578.152 | **+46.261** | **+8.70%** |
| fy | 534.782 | 580.006 | **+45.225** | **+8.46%** |
| cx | 629.140 | 635.354 | **+6.214** | — |
| cy | 380.785 | 374.190 | **−6.594** | — |

### Distortion (same sign pattern: k1,k3 negative; k2 positive)

| Coef | External | mscal | Δ (mscal − ext) | \|mscal/ext\| |
|------|----------|-------|-----------------|---------------|
| k1 | −0.04894 | −0.07684 | −0.02790 | 1.57× |
| k2 | +0.02927 | +0.06953 | +0.04026 | 2.38× |
| p1 | −0.00113 | −0.00063 | +0.00050 | 0.56× |
| p2 | −0.00025 | −0.00080 | −0.00054 | 3.15× |
| k3 | −0.01351 | −0.03495 | −0.02145 | 2.59× |

### FOV (degrees, from fx/fy)

| | Horizontal | Vertical |
|--|------------|----------|
| External | 100.54° | 67.89° |
| mscal | 95.81° | 63.65° |
| Δ (mscal − ext) | −4.73° | −4.24° |

Higher mscal focal length → **narrower** implied FOV vs external (consistent with +8–9% fx/fy).

### Principal point offset from image center (dx, dy) in px

Center = (640, 360).

| | dx | dy |
|--|-----|-----|
| External | −10.86 | +20.78 |
| mscal | −4.65 | +14.19 |
| Δ offset (mscal − ext) | **+6.21** | **−6.59** |

Principal point agreement is **relatively close** (~6–7 px) compared to focal-length gap (~46 px).

## Task 4: Interpretation

### Board geometry

| Check | Result |
|-------|--------|
| External `board_width=9`, `board_height=8` | Matches mscal **inner cols=9, rows=8** |
| `square_size=0.06` m | Matches smoke_002 manifest and CLI |

### Closeness to external

- **Focal length:** mscal fx/fy are **~8.5–8.7% higher** than external — not a match, but same order of magnitude and much closer than smoke_001 (~1546 px, different capture).
- **Principal point:** **~6 px** shift in x and y — relatively small vs image size.
- **Distortion:** Same **sign pattern**; mscal magnitudes **larger** (roughly 1.6–3.1× on |k1|, |k2|, |k3|) — may reflect solver formulation, view set, or outlier handling.
- **Reprojection (mscal-only):** RMSE 0.535 px, max 3.65 px on 104 views — strong internal consistency; external tool did not supply reproj metrics here.

### vs smoke_001

smoke_002 is **far closer** to this external reference than smoke_001 (fx ~1546, failed segment, RMSE ~1.18 px, max ~7.48 px).

### Likely sources of remaining gap

The **primary** explanation is the **non-equivalent image subset** (confirmed).
Additional factors may still apply if a future workflow-equivalent run is done:

- View filtering / outlier rejection in external software
- Solver flags (`calibrateCamera` options, termination)
- Detection / corner refinement differences

### Phase 1 validation vs production signoff

| Question | Answer |
|----------|--------|
| Good enough as **Phase 1 real-data validation**? | **Yes** — smoke_002 metrics and full detection (frozen M4s) |
| Does ~9% focal delta prove mscal error? | **No** — subset workflow; not solver-level evidence |
| Ready for **production signoff**? | **No** — independent hardware validation still required |
| External workflow alignment in Phase 1? | **Deferred** — not required to close MVP review |

## Signoff decision (M4r + M4s)

| Level | Decision |
|-------|----------|
| Phase 1 pipeline + dataset | **Accept** — smoke_002 frozen as reference ([freeze note](camera_checkerboard_smoke_002_reference_freeze.md)) |
| External numeric gap | **Informational only** — non-equivalent subset comparison |
| Production intrinsics sign-off | **Hold** |
| Next engineering (not external tuning) | Reprojection gates, GUI viewer, one-shot design |

## Recommended next branch (post-freeze)

1. **`wave/phase1-m5a-gui-artifact-viewer-skeleton`** or **`wave/phase1-m4t-camera-quality-reprojection-gates`**
2. Workflow-equivalent external compare — **optional**, only if full metadata and same image/view set become available

## Regression (M4r)

- Build: `headless-ci` OK  
- CTest: **33/33** passed  
- Boundary scanner: **0 violations**

## Known limitations

- External YAML not on disk during this run; numeric comparison uses user-supplied expected values only.
- No external reprojection report for cross-check.
- FOV formulas assume pinhole model and square pixels (fx/fy separate).
- Single external reference; no covariance or confidence intervals.
