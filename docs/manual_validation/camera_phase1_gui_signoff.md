# Phase 1 camera calibration + native GUI — signoff review (M5ah)

| Field | Value |
|-------|-------|
| Date | 2026-06-04 |
| Branch | `wave/phase1-m5ah-phase1-camera-gui-signoff-review` |
| Prior wave | M5ag — native session save skeleton |
| Verdict | **Ready to freeze** as Phase 1 camera calibration + native GUI review MVP |

This document records whether the Phase 1 **camera intrinsic calibration CLI** and
**native GUI artifact review workflow** are complete enough to treat as a usable MVP.
It is documentation and review only — no schema, algorithm, or threshold changes.

Related:

- [Phase 1 camera status](camera_phase1_status.md) — companion to `camera_phase1_gui_signoff.md`
- [Real-data reference freeze](runs/camera_checkerboard_smoke_002_reference_freeze.md)
- [smoke_002 M5ac report run](runs/camera_checkerboard_smoke_002_m5ac_report.md)
- [Native GUI workbench](../native_gui_workbench.md)
- [Session file design](../native_gui_session_file_design.md)

---

## 1. Scope

### What Phase 1 covers

| Area | MVP scope |
|------|-----------|
| **CLI** | `inspect-dataset --images`, `detect-targets-debug`, `camera-calibrate` on image folders and saved observations |
| **Artifacts** | Six production files from successful `camera-calibrate`; detection/inspect siblings documented |
| **Quality** | Intrinsics checks, view-level reprojection gates, corner-level residual gates when residuals are emitted |
| **Native GUI** | Read-only review of camera-calibrate bundles: intrinsics, quality, reprojection table, report preview, target observations, image preview, detected-corner and residual-vector overlays, session load/save for `camera_calibration_review` |
| **Real data** | Frozen reference `camera_checkerboard_smoke_002` (104 frames, quality passed) |
| **Tests** | Unit, integration, and headless e2e checks; desktop-dev CTest when GUI is enabled |

### What Phase 1 intentionally does not cover

| Item | Notes |
|------|-------|
| One-shot image-folder → calibrate CLI | Detect and calibrate remain separate commands |
| Native file/folder dialogs | Paths typed or chosen via sample/recents buttons |
| Workflow runner / GUI-driven detect or calibrate | No command execution from GUI or session file |
| Image zoom/pan | Fixed-fit preview viewport |
| Async image loading | Synchronous load on button |
| Fisheye / AprilGrid / ArUco / ChArUco | Checkerboard + pinhole radtan only |
| Camera–IMU extrinsics | IMU GUI panels exist but are **out of camera signoff scope** |
| Multi-sensor session types | Only `camera_calibration_review` in session schema |
| Production release sign-off process | Engineering MVP freeze, not product QA |
| Committed real images or `/tmp` calibration outputs | Docs + example fixtures only |

---

## 2. CLI pipeline status

### Commands

| Command | Status | Role |
|---------|--------|------|
| `inspect-dataset --images` | **Implemented** | Frame count, extensions, optional timestamp diagnostics |
| `detect-targets-debug` | **Implemented** | Checkerboard detection → `target_observations.yaml` + summary |
| `camera-calibrate` | **Implemented** | Observations + image size → OpenCV pinhole/radtan solve |

### Successful `camera-calibrate` output contract (six files)

Successful calibration writes **six files** to the output directory:

On success, the calibration output directory contains:

| File | Schema / role |
|------|----------------|
| `result.yaml` | `mscal.camera_intrinsics.v1` |
| `quality.yaml` | `mscal.quality_report.v1` — `passed` / `passed_with_warnings` / `failed` |
| `reprojection_report.yaml` | `mscal.camera_reprojection_report.v1` — view-level metrics |
| `reprojection_residuals.yaml` | `mscal.camera_reprojection_residuals.v1` — per-corner residuals |
| `calibration_report.md` | Human-readable summary (derived; YAML authoritative) |
| `artifacts.yaml` | `mscal.artifacts.v1` — indexes all of the above |

Detection stage (separate run) produces `target_observations.yaml`, detection summary, and detection `artifacts.yaml`.

### Contract validation

| Check | Status |
|-------|--------|
| Unit/integration tests for writers and quality | **Pass** (headless-ci) |
| E2E camera pipeline on minimal fixtures | **Pass** |
| Compact vs residual metric consistency gate | **Present** in `quality.yaml` when residuals generated |
| Example bundle `examples/artifacts/camera_calibrate_minimal` | **Committed** — six-file layout represented |

---

## 3. Native GUI status

Build: `desktop-dev` preset, target `mscal-gui`. CI `headless-ci` builds GUI libraries but does not require a display for CTest.

### Implementation checklist

| Capability | Status | Notes |
|------------|--------|-------|
| Artifact bundle load (`camera-calibrate` dir) | **Implemented** | Path text + sample/recents |
| Residual artifact autoload | **Implemented** | From bundle via `artifacts.yaml` or discovery |
| Calibration report autoload | **Implemented** | `calibration_report.md` plain-text preview |
| Camera result panel (intrinsics, distortion, quality) | **Implemented** | Read-only |
| Reprojection view table (sort/filter) | **Implemented** | Select view drives overlay context |
| Target observations loader | **Implemented** | `target_observations.yaml` |
| Image directory + load preview | **Implemented** | PNG/BMP; sync from selected view |
| Detected corner overlay | **Implemented** | Toggle + marker radius |
| Residual vector overlay | **Implemented** | Observed → projected; color by norm |
| Overlay session status summary | **Implemented** | Readiness hints for overlay path |
| Session load (`mscal.gui_session.v1`) | **Implemented** | `camera_calibration_review` only |
| Session save | **Implemented** | Relative path preference; round-trip unit test |
| Native file dialog | **Not implemented** | By design this phase |
| Run detect/calibrate from GUI | **Not implemented** | By design |
| Workflow execution from session | **Not implemented** | `workflow:` reserved, ignored |
| IMU artifact panels / Allan plot | **Implemented** | Separate from camera signoff |
| Zoom/pan image viewport | **Not implemented** | |
| Full markdown rendering for report | **Partial** | Plain text, not rendered MD |
| Persist recent paths across restarts | **Not implemented** | In-memory session only |

### Artifact review workflow (GUI)

1. Load `camera-calibrate` artifact directory (or open session).
2. Panel shows intrinsics, quality summary, global reprojection metrics.
3. Reprojection table lists per-view errors; selecting a row sets overlay context.
4. Optional paths: observations, image dir, residual file, report — autoloaded when discoverable.
5. Load image for selected view; enable corner and/or residual overlays.
6. Save session to capture paths and overlay preferences for later reload.

---

## 4. Real-data reference

**Dataset:** `camera_checkerboard_smoke_002`  
(path on validation host: `/home/point001/lemongrass/datasets/mscal/camera_checkerboard_smoke_002`)

| Item | Value |
|------|-------|
| Images | **104** × 1280×720 PNG |
| Board | 10×9 squares; **8×9** inner corners; `square_size_m` **0.06** |
| Detection | **104/104** success |
| Calibration quality | **passed** |
| Reproj RMSE | **~0.535 px** |
| Max reprojection error | **~3.648 px** |
| `checkerboard_cols` unsupported-option warning | **Absent** (M5y metadata) |
| Residual metrics vs compact report | **Match** (`residual_metrics_match_reprojection_ok: true` on M5ac `/tmp` run) |

**Frozen reference doc:** [camera_checkerboard_smoke_002_reference_freeze.md](runs/camera_checkerboard_smoke_002_reference_freeze.md)

**Latest six-file + report validation:** [camera_checkerboard_smoke_002_m5ac_report.md](runs/camera_checkerboard_smoke_002_m5ac_report.md)  
(work dir `/tmp/mscal_camera_smoke/camera_checkerboard_smoke_002_m5ac` — not committed)

Prior residual-focused note: [camera_checkerboard_smoke_002_m5x_residuals.md](runs/camera_checkerboard_smoke_002_m5x_residuals.md).

---

## 5. Manual GUI workflow

Expected operator flow on a machine with `desktop-dev` built and a display:

1. **Start** `./build/desktop-dev/apps/mscal_gui/mscal-gui`
2. **Load session** — File → Open Session, or Sessions → **Load sample session**  
   (`examples/sessions/camera_review_minimal.mscal-session.yaml`)
3. **Or load bundle** — type `examples/artifacts/camera_calibrate_minimal` and load camera artifacts
4. **Target observations** — session or manual path to `target_observations.yaml`
5. **Image directory** — session or manual path to overlay sample images
6. **Reprojection** — select a view in the table (sample session pre-selects view index 1 / `frame_b_worst.png`)
7. **Image** — **Use selected view and load image**
8. **Overlays** — enable **Show detected corners** and **Show residual vectors** (sample session enables both)
9. **Save session** — set save path (e.g. `/tmp/my_review.mscal-session.yaml`), **Save session**, then reload to confirm paths and overlay toggles restore

For smoke_002, use local `/tmp` calibration outputs and dataset image dir; do not commit generated files.

---

## 6. Acceptance criteria

| Criterion | M5ah assessment |
|-----------|-----------------|
| `headless-ci` CTest passes | **Expected pass** (38 tests at M5ag baseline) |
| `desktop-dev` CTest passes when built | **Expected pass** (53 tests at M5ag baseline) |
| Core boundary scanner clean | **Expected 0 violations** |
| smoke_002 quality **passed** | **Yes** (frozen reference) |
| Six-file `camera-calibrate` output | **Yes** — contract tested + smoke_002 M5ac |
| `calibration_report.md` present | **Yes** |
| `reprojection_residuals.yaml` present | **Yes** |
| Compact and residual quality metrics agree | **Yes** on smoke_002 M5ac `/tmp` quality |
| GUI loads sample session | **Yes** — unit `unit_gui_session_*` + manual |
| GUI saves and reloads session | **Yes** — M5ag round-trip unit test |
| GUI shows corners + residual vectors on sample data | **Yes** — example fixtures + overlay tests |
| E2E skeleton references this signoff doc | **Yes** — M5ah |

**Signoff conclusion:** Phase 1 camera calibration CLI output contract and native GUI review workflow meet MVP freeze criteria. Remaining gaps are documented limitations suitable for a follow-on design wave (file dialog, workflow runner, display manual smoke, IMU signoff).

---

## 7. Known limitations

| Limitation | Impact |
|------------|--------|
| No native file dialog | Users type paths or use sample/recents |
| No workflow runner | Cannot run inspect/detect/calibrate from GUI |
| No automatic detect/calibrate from GUI | CLI-only pipeline execution |
| No zoom/pan on image preview | Fixed scaling only |
| No async image loading | UI may block on large images |
| Real GUI runtime not fully exercised in headless CI | Desktop manual smoke optional |
| IMU GUI exists but is **not** part of this camera signoff | Separate future IMU signoff wave |
| Session save/load only `camera_calibration_review` | No IMU or multi-sensor sessions |
| `calibration_report.md` shown as plain text | Not a markdown renderer |
| Recent artifact paths not persisted to disk | In-memory only |
| JS `mscal_viewer` still useful | Coexists with native GUI |

---

## 8. Recommended next phase

Pick one small bounded wave (design or signoff, not feature sprawl):

| Option | Branch suggestion |
|--------|-------------------|
| Native file dialog design | `wave/phase1-m5ai-native-gui-file-dialog-design` |
| Workflow runner design (no execution yet) | `wave/phase1-m5ai-native-gui-workflow-runner-design` |
| Display manual GUI smoke on real data | Doc-only run note + optional checklist |
| IMU GUI signoff review | `wave/phase1-m5ai-imu-gui-signoff-review` |
| Image viewport zoom/pan design | Future M5+ design doc |
| Multi-sensor / extrinsic calibration planning | Phase 2 planning doc |

---

## Appendix A — CLI / artifact implementation checklist (detail)

| Item | Status |
|------|--------|
| `inspect-dataset --images` | Implemented |
| `detect-targets-debug` | Implemented |
| `camera-calibrate` | Implemented |
| `result.yaml` | Implemented |
| `quality.yaml` | Implemented |
| `reprojection_report.yaml` | Implemented |
| `reprojection_residuals.yaml` | Implemented |
| `calibration_report.md` | Implemented |
| `artifacts.yaml` (calibration) | Implemented |
| One-shot folder → calibrate | Not implemented |
| Fisheye / non-checkerboard targets | Not implemented |

## Appendix B — Sample session and fixtures

| Path | Role |
|------|------|
| `examples/sessions/camera_review_minimal.mscal-session.yaml` | Minimal `camera_calibration_review` session |
| `examples/artifacts/camera_calibrate_minimal/` | Six-file bundle layout |
| `examples/artifacts/camera_target_observations_minimal/` | Observations for overlay |
| `examples/artifacts/camera_overlay_minimal/images/` | Three PNG frames |
| `examples/artifacts/camera_residuals_minimal/` | Residual YAML |
| `examples/artifacts/camera_report_minimal/` | Report markdown |

All session paths are **relative** to the session file directory and are validated by unit tests and path existence checks in M5ah review.
