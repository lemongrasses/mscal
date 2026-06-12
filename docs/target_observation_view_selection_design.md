# Target observation view selection — design (M5ap)

| Field | Value |
|-------|-------|
| Date | 2026-06-12 |
| Branch | `wave/phase1-m5ap-euroc-checkerboard-frame-selection-design` (design) |
| Implementation | `wave/phase1-m5aq-target-observation-selector-cli` |
| Status | **Implemented** — `select-target-observations` CLI (M5aq) |

Related:

- [EuRoC checkerboard calibration review](manual_validation/runs/euroc_m5ao_checkerboard_calibration_review.md) (M5ao)
- [Camera intrinsics layer](camera_intrinsics_layer.md)
- [EuRoC adapter design](euroc_dataset_adapter_design.md)

---

## 1. Problem statement

M5ao validated that EuRoC `cam_checkerboard` checkerboard calibration is **unblocked**
after the M5an int64 `timestamp_ns` fix, but exposed a **view-count / runtime** problem:

| Subset | Views | Runtime | fx/fy (approx.) | RMS |
|--------|------:|--------:|------------------|----:|
| first20 | 20 | ~1 s | **706 / 698** (biased) | 0.664 px |
| uniform100 | 100 | ~110 s | **461 / 460** (stable) | **0.562 px** |
| uniform200 | 200 | ~924 s | 461 / 460 | 0.635 px |
| full1735 | 1735 | **≥45 min** (timeout, no outputs) | — | — |

Findings:

1. **Full calibration is impractical** — OpenCV solve time scales super-linearly; CLI
   writes outputs only at the end, so timeouts lose all artifacts.
2. **Early views are not representative** — `first20` (frames 200–219) yields wrong
   focal length vs uniformly sampled views.
3. **Uniform ~100 views work** — reproducible, ~110 s, `passed_with_warnings`.
4. **Weak views dominate outliers** — partial-board segments (e.g. frames ~235, ~1269,
   ~2043) drive max residual; quality pre-filtering is a future need.
5. **Manual `/tmp` subset scripts are not a product path** — M5ao used ad-hoc Python;
   mscal needs a **deterministic, documented, testable** selector before
   `camera-calibrate`.

---

## 2. Scope

### In scope (v1 design)

| Item | Detail |
|------|--------|
| Input | `mscal.target_observations.v1` (checkerboard only) |
| Camera | Single-camera observations file |
| Phase | **Pre-calibration** view selection (no solver loop) |
| Output | Selected `target_observations.yaml` + `selection_report.yaml` + `artifacts.yaml` |
| Strategies | Deterministic uniform sampling (no randomness) |

### Out of scope

- AprilGrid / AprilTag observations
- Stereo / multi-camera joint selection
- GUI view picking
- Integrated solver iteration (two-pass residual refine)
- Online / streaming selection
- Changing `detect-targets-debug` or checkerboard detector
- Changing `mscal.target_observations.v1` schema
- Changing `camera-calibrate` output schemas or quality thresholds
- Committing real EuRoC data or `/tmp` artifacts

---

## 3. Current code baseline

### `target_observations.yaml` (writer: `target_observation_yaml.cpp`)

Per successful view:

| Field | Available | Notes |
|-------|-----------|-------|
| `frame_index` | yes | Index in source image sequence |
| `frame_path` | yes | Absolute or dataset path |
| `timestamp_ns` | yes | int64-safe (M5an reader) |
| `corner_count` | yes | Expected full grid for checkerboard |
| `corners[]` | yes | `id`, `row`, `col`, `image_x/y`, `object_x/y/z` |
| `target_config` | yes (header) | `checkerboard_rows/cols`, `square_size` |
| Detection confidence | **no** | `DetectionQuality` exists in memory but **not** written to YAML |
| Image width/height | **no** | Passed to `camera-calibrate` as CLI args |

### In-memory `TargetObservation` (`target_observation.hpp`)

`DetectionQuality` has `mean_corner_response`, `spatial_spread`, `is_full_grid`, etc.
These are **not round-tripped** through YAML today. Pre-calibration heuristics must
use **corner image coordinates** (and header `target_config`) unless detection output
is extended later (out of M5ap scope).

### `camera-calibrate` consumption

1. `read_target_observations_yaml()` → `TargetObservationsYamlDocument`
2. Skips `success: false` entries
3. `make_camera_intrinsics_request()` → in-memory observations
4. OpenCV `calibrateCamera` via `opencv_pinhole`

No view filtering exists today; all successful observations in the file are calibrated.

---

## 4. Candidate CLI shapes

### Option A — standalone CLI (recommended v1)

```bash
mscal-cli select-target-observations \
  --observations <input.yaml> \
  --out <out_dir> \
  --strategy uniform_by_observation_order \
  --max-views 100
```

**Pros:** Transparent pipeline (`detect` → `select` → `calibrate`); easy to test;
composable with existing `camera-calibrate`; selected YAML is inspectable.

**Cons:** Extra command for operators.

### Option B — integrated into `camera-calibrate`

```bash
mscal-cli camera-calibrate \
  --observations <input.yaml> \
  --select-views uniform_by_observation_order \
  --max-views 100 \
  ...
```

**Pros:** One command.

**Cons:** Hides selection; harder to diff selected views; couples selection report
to calibration output dir; more complex CLI surface before selector is proven.

### Recommendation

**Implement Option A first** (`select-target-observations`). Optionally add Option B
later as a thin wrapper calling the same library function.

---

## 5. Proposed first CLI

### Command

```bash
mscal-cli select-target-observations \
  --observations <input.yaml> \
  --out <out_dir> \
  --strategy <strategy> \
  --max-views <N> \
  [--sensor-id cam0]   # optional consistency check vs input header
```

### Output directory (`--out <dir>`)

| File | Role |
|------|------|
| `target_observations.yaml` | Selected subset, same schema `mscal.target_observations.v1` |
| `selection_report.yaml` | Provenance, strategy, indices, counts |
| `artifacts.yaml` | Indexes `target_observations`, `selection_report` |

Follow existing artifact naming (`mscal.artifacts.v1`, `named:` block).

### Exit codes (proposed, align with CLI conventions)

| Code | Meaning |
|-----:|---------|
| 0 | Success |
| 1 | Usage / argument error |
| 2 | I/O or parse error |
| 3 | Validation error (empty input, `max_views` invalid, no eligible views) |

---

## 6. Selection strategies

### v1 — implement in first code wave

#### A. `uniform_by_observation_order`

Select `N` views by uniform index sampling over the **successful observation list
order** in the input YAML (after reader skips `success: false`).

Algorithm (deterministic, matches M5ao `uniform100` when list is capture-ordered):

```
n = eligible observation count
if N >= n: select all
else:
  for i in 0 .. N-1:
    idx = round(i * (n - 1) / (N - 1))   # N == 1: idx = 0
    pick observation[idx]
  deduplicate indices while preserving order
```

Properties:

- Does not require sorting by `frame_index` or `timestamp_ns`
- Reproduces M5ao manual `uniform100` on EuRoC M5am file (observations already in
  `frame_index` order)

#### B. `uniform_by_frame_index`

1. Sort eligible observations by `frame_index` ascending
2. Apply the same uniform index sampling on the sorted list

Differs from A when YAML observation order ≠ `frame_index` order (reordered exports).

#### C. `uniform_by_timestamp`

1. Sort eligible observations by `timestamp_ns` (`int64`)
2. Apply uniform index sampling on the sorted list

Useful for real-time logs; requires valid non-negative `timestamp_ns` on every view.

**v1 recommendation:** implement **A + B + C** if each is ~50 lines shared sampling
core; otherwise ship **A + B** first and add C immediately after (timestamp sort is
simple once int64 parsing exists).

### Later strategies (design only)

#### D. `coverage_score_topk` (future)

Pre-calibration heuristic from 2D corner layout per view:

- Axis-aligned bbox area / image area (needs `--image-width/height` or future YAML field)
- Board centroid distance from image centre
- Corner spatial spread (`DetectionQuality::spatial_spread` equivalent from YAML corners)
- Penalty for corners near image edges

Select `N` views with greedy diversity (max-min spread in feature space). More complex;
defer to `wave/phase1-m5as-target-observation-coverage-selection-design`.

#### E. `residual_refine_after_initial_calibration` (future)

Two-pass loop:

1. Uniform subset → calibrate
2. Drop views above residual threshold from `reprojection_residuals.yaml`
3. Re-calibrate

Requires solver integration and stability analysis — **not** v1.

---

## 7. View eligibility (pre-selection validation)

Before applying a strategy, each observation must pass:

| Check | Required | On failure |
|-------|----------|------------|
| `success: true` (or absent → treat as success) | yes | skip view |
| `frame_index` present | yes (v1) | **reject run** with parse error |
| `frame_path` present (non-empty) | yes | **reject run** |
| `timestamp_ns` parseable as int64 ≥ 0 | yes for `uniform_by_timestamp` | **reject run** |
| `corner_count` > 0 | yes | skip view |
| All `image_x/y` finite | yes | skip view |
| `corner_count` == `rows*cols` | optional strict | v1: **warn** in report; do not drop unless `--require-full-grid` added later |

Invalid views in input: **default reject entire command** if any mandatory field missing
on a `success: true` entry. Future `--drop-invalid` may skip bad views and warn.

---

## 8. Metadata preservation

Selected `target_observations.yaml` must preserve:

- `schema`, `sensor_id`, `detector_name`, `target_type`, `target_config`
- Full selected observation entries (all corners, ids, timestamps, paths)
- Top-level counters **updated** to reflect selection:

| Field | Update rule |
|-------|-------------|
| `successful_frame_count` | selected view count |
| `frame_count` | keep original **or** set to selected count (document: **keep original** `frame_count` from detection run; selection is a subset of successful views) |
| `failed_frame_count` | unchanged from input (selection does not re-detect) |

If ambiguous, **`selection_report.yaml` is authoritative** for selected/dropped counts;
avoid inventing schema fields not in `mscal.target_observations.v1`.

`TargetObservation.quality.notes` in memory continues to carry `frame_index` / `frame_path`
for calibration diagnostics (existing reader behaviour).

---

## 9. `selection_report.yaml`

Proposed schema: **`mscal.target_observation_selection_report.v1`**

```yaml
schema: mscal.target_observation_selection_report.v1
input_path: /path/to/input/target_observations.yaml
output_path: /path/to/out/target_observations.yaml
strategy: uniform_by_observation_order
requested_max_views: 100
input_view_count: 1735
selected_view_count: 100
dropped_view_count: 1635
selected_observation_indices: [0, 17, 35, ...]   # indices into input eligible list
selected_frame_indices: [200, 400, ...]
selected_timestamp_range_ns:
  min: 1403709004187836928
  max: 1403709108337837056
reason: "uniform index sampling over eligible observations"
warnings: []
reproducibility:
  deterministic: true
  seed: null
```

No randomized strategies in v1; `seed` remains null.

---

## 10. Artifacts indexing

`artifacts.yaml` in output dir:

```yaml
schema: mscal.artifacts.v1
named:
  target_observations: target_observations.yaml
  selection_report: selection_report.yaml
```

Matches `detect-targets-debug` and `camera-calibrate` artifact style.

---

## 11. Pre- vs post-calibration quality criteria

| Criterion | Before calibration | After calibration |
|-----------|-------------------|-------------------|
| Uniform temporal / index coverage | yes (`uniform_by_*`) | — |
| Full corner grid present | yes (warn/count) | — |
| 2D corner bbox / spread heuristic | future (`coverage_score_topk`) | — |
| Per-view reprojection RMSE | no | yes (`reprojection_report.yaml`) |
| Per-corner residual norm | no | yes (`reprojection_residuals.yaml`) |
| Intrinsic stability across subsets | no | compare multiple runs (M5ao manual) |
| Worst-view clustering | no | yes (M5ao residual review) |

**v1 selector uses only pre-calibration criteria** (uniform sampling + eligibility).

---

## 12. Testing plan

### Unit tests (`wave/phase1-m5aq-target-observation-selector-cli`)

| Case | Expectation |
|------|-------------|
| `uniform_by_observation_order`, N < count | deterministic indices; M5ao-equivalent on fixture |
| N ≥ count | all views, dropped = 0 |
| N = 0 or N < 0 | validation error |
| Repeated run | identical output bytes |
| `uniform_by_frame_index` | spread across min/max `frame_index` |
| `uniform_by_timestamp` | int64 ns sort; EuRoC-scale timestamps |
| Missing `frame_index` on success view | error |
| Preserves corners and header metadata | byte-level spot checks |
| Counter / report counts | `selected_view_count` == len(observations) |

Use/extend `tests/fixtures/target_observations/` — **no real EuRoC data**.

### E2E tests

1. `select-target-observations` on small fixture → exit 0, three output files
2. `camera-calibrate` on selected output → exit 0 (existing e2e path)
3. Large `timestamp_ns` fixture still works through select → calibrate
4. `artifacts.yaml` paths resolve

### Docs test

`tests/e2e/e2e_target_observation_view_selection_design.py` — presence and keyword
checks on this document.

---

## 13. Real EuRoC validation plan (implementation wave)

**Not run in M5ap.** Future `wave/phase1-m5ar-euroc-selector-real-smoke`:

```bash
# Input (M5am, /tmp — not committed)
OBS=/tmp/mscal_euroc_review/m5am/cam_checkerboard_cam0_detection/target_observations.yaml

mscal-cli select-target-observations \
  --observations "$OBS" \
  --out /tmp/mscal_euroc_review/m5ar/select_uniform100 \
  --strategy uniform_by_observation_order \
  --max-views 100

mscal-cli camera-calibrate \
  --observations /tmp/.../select_uniform100/target_observations.yaml \
  --image-width 752 --image-height 480 --sensor-id cam0 \
  --out /tmp/.../calibration_uniform100
```

**Expected (match M5ao):**

| Metric | Target |
|--------|--------|
| Exit | 0 |
| fx / fy | ~461 / 460 |
| RMS | ~0.562 px |
| Runtime | ~110 s |

Document in `docs/manual_validation/runs/`; do not commit `/tmp` outputs.

---

## 14. Risks and open questions

| Risk | Mitigation |
|------|------------|
| 100 views still ~110 s | Document; default `max_views=100`; avoid 200+ for interactive use |
| Runtime super-linear in view count | Selection is mandatory for EuRoC-scale logs |
| `first20`-style bias | Never use head-of-list defaults; require explicit strategy |
| No intrinsics in EuRoC `sensor.yaml` | Compare subset stability only; no factory delta |
| Coverage heuristics need image size | Pass optional `--image-width/height` to selector in coverage wave |
| CLI writes calibrate output only at end | Timeouts lose work; intermediate writes out of scope |
| Observation order == frame order today | Keep both `uniform_by_observation_order` and `uniform_by_frame_index` for robustness |
| Weak views in uniform sample | Future coverage / residual-refine strategies |

---

## 15. Recommended implementation waves

| Order | Branch | Deliverable |
|------:|--------|-------------|
| 1 | **`wave/phase1-m5aq-target-observation-selector-cli`** | **Done** — CLI + three uniform strategies + tests |
| 2 | **`wave/phase1-m5ar-euroc-selector-real-smoke`** | **Done in M5aq** — see [smoke note](manual_validation/runs/euroc_m5aq_selector_cli_smoke.md) |
| 3 | `wave/phase1-m5as-target-observation-coverage-selection-design` | Coverage / quality heuristic design |
| alt | `wave/phase1-m5aq-aprilgrid-detector-design` | Parallel track for `cam_april` sequences |

**Next branch:** `wave/phase1-m5as-target-observation-coverage-selection-design` or AprilGrid detector design.

### Implemented CLI (M5aq)

```bash
mscal-cli select-target-observations \
  --observations <input.yaml> \
  --out <dir> \
  --strategy uniform_by_observation_order \
  --max-views 100
```

Strategies: `uniform_by_observation_order`, `uniform_by_frame_index`, `uniform_by_timestamp`.

---

## Appendix A — M5ao manual subset reference

M5ao Python (observation-order uniform, N=100, n=1735):

```python
step = (n - 1) / (count - 1)
idxs = sorted({int(round(i * step)) for i in range(count)})
```

This is the normative reference for `uniform_by_observation_order` regression.

## Appendix B — Related documents

- [`euroc_m5ao_checkerboard_calibration_review.md`](manual_validation/runs/euroc_m5ao_checkerboard_calibration_review.md)
- [`camera_intrinsics_layer.md`](camera_intrinsics_layer.md)
- [`euroc_dataset_adapter_design.md`](euroc_dataset_adapter_design.md)
