# Native GUI target observation review — M6d1

| Field | Value |
|-------|-------|
| Date | 2026-06-17 |
| Branch | `wave/phase1-m6d1-native-gui-target-observation-review` |
| Base commit | `e5afd92` (`wave/phase1-m6c1-camera-calibrate-warning-fixture`) |
| Review method | Code inspection + automated artifact generation + YAML structural validation |
| GUI runtime | **Not executed** — `desktop-dev` configure failed (imgui/vcpkg missing on host) |

Related: [Phase 1 GUI signoff](camera_phase1_gui_signoff.md),
[native GUI workbench](../native_gui_workbench.md),
[target-config Phase 1 signoff](../target_config_phase1_signoff.md),
[M6c1 warning fixture E2E](../../tests/e2e/e2e_camera_calibrate.py).

No EuRoC data, screenshots, or `/tmp` artifacts are committed.

---

## 1. Scope

Review whether the **existing** native GUI (`mscal-gui`, `gui/workbench/`) can
inspect current checkerboard and AprilGrid `target_observations.yaml`, calibration
artifacts (including M6a2 `quality_summary` / `gate_results`), and residual
overlays — **without** implementing new GUI features in this wave.

Out of scope: new overlay behavior, AprilGrid-specific UX polish, real-data smoke.

---

## 2. Inputs used

### Committed fixtures (no external datasets)

| Input | Path |
|-------|------|
| Checkerboard synthetic observations | `tests/fixtures/target_observations/checkerboard_calibration_synthetic.yaml` |
| AprilGrid synthetic observations | `tests/fixtures/target_observations/aprilgrid_synthetic.yaml` |
| Warning observations (M6c1 inline) | synthetic + view 0 / corner 0 shifted +8 px in `image_x` |
| GUI minimal sample observations | `examples/artifacts/camera_target_observations_minimal/target_observations.yaml` |
| Legacy GUI sample bundle | `examples/artifacts/camera_calibrate_minimal/` |

### Generated `/tmp` calibration outputs (not committed)

```text
/tmp/mscal_gui_review/m6d1/checkerboard_synthetic/
/tmp/mscal_gui_review/m6d1/aprilgrid_synthetic/
/tmp/mscal_gui_review/m6d1/checkerboard_warning/
```

Produced with `build/system-deps/apps/mscal_cli/mscal-cli camera-calibrate`
(640×480, `opencv_pinhole`, `default` profile).

---

## 3. Native GUI code areas inspected

| Component | Role |
|-----------|------|
| `camera_target_observations_loader.cpp` | Parse `mscal.target_observations.v1` |
| `camera_residual_artifact_loader.cpp` | Parse `mscal.camera_reprojection_residuals.v1` |
| `artifact_bundle_loader.cpp` | Load camera bundle (`result`, `quality`, reprojection, residuals) |
| `camera_calibration_report_loader.cpp` | Plain-text `calibration_report.md` preview |
| `camera_overlay_association.cpp` | Match reprojection view ↔ observation frame |
| `camera_residual_association.cpp` | Match reprojection view ↔ residual view |
| `camera_overlay_draw.cpp` | Corner + residual vector drawing (target-type agnostic) |
| `camera_panel.cpp` | Load UI, autoload residuals/report from bundle |
| `ui_util.cpp` | `passed_with_warnings` status badge color |

Automated GUI unit tests (`unit_camera_target_observations_loader`, etc.) require
`MSCAL_WITH_GUI=ON` (`desktop-dev` preset) and were **not run** on this host.

---

## 4. Load / review matrix

| Input | Load target observations | Load residuals | Load quality / report | Overlay usable (code) | Notes |
|-------|--------------------------|----------------|---------------------|----------------------|-------|
| Checkerboard synthetic | **Yes** | **Yes** | **Yes** | **Yes** | Full 6-file bundle; `status: passed` |
| AprilGrid synthetic | **Yes** | **Yes** | **Yes** | **Yes** | Corners without `row`/`col`/`object_*` parse OK |
| Warning fixture output | **Yes** | **Yes** | **Yes** | **Yes** | `status: passed_with_warnings`; warnings in `quality.yaml` |
| `examples/…_minimal` bundle | **Yes** (separate obs sample) | **No** (file missing) | **Partial** | **Partial** | Legacy 4-file sample; pre-M5z/M5ac layout |

**Structural validation:** generated bundles have all six production files,
`artifacts.yaml` indexes each file, `quality.yaml` includes `quality_summary` and
`gate_results`, `calibration_report.md` includes Quality Gate Decisions table,
`reprojection_residuals.yaml` schema v1 with per-corner `id` and `residual_norm_px`.

---

## 5. Checkerboard observation support

**Status: usable (loader + overlay model).**

- Loader requires `schema`, `observations[]`, per-corner `image_x`/`image_y`; optional `row`/`col`/`object_*`.
- No hard-coded checkerboard grid size; variable corner count per view allowed.
- Duplicate corner `id` per view → load error (matches calibration reader).
- Overlay draws cyan circles at `image_x`/`image_y`; optional numeric `id` labels.
- `target_type` stored and shown in summary panel; **not** used to branch logic.

---

## 6. AprilGrid observation support

**Status: usable (loader); overlay generic.**

- `aprilgrid_synthetic.yaml` corners have global `id` + `image_x`/`image_y` only — loader accepts them.
- Partial views (variable corner count) supported; no full-grid assumption.
- Global AprilGrid IDs (e.g. 0..63 for 4×4 tags) display as numeric labels when enabled — **no tag-row/tag-col semantics in overlay**.
- `target_config` in YAML is **not** parsed by GUI observation loader (display only via bundle metadata if present elsewhere).

---

## 7. Residual overlay support

**Status: usable after M5z/M6 artifact schema.**

- Residual loader: per-view `corners[]` with `observed_*`, `projected_*`, `residual_*`, `residual_norm_px`; `id` optional.
- View association: `frame_path` (basename) → `view_index` → `timestamp_ns` fallback — same for checkerboard and AprilGrid.
- Overlay: color by `residual_norm_px` thresholds (default warn 3 px, severe 10 px display); not tied to checkerboard row/col.
- Requires `reprojection_residuals.yaml` in bundle; autoload via `artifacts.yaml` index or directory fallback.

---

## 8. Quality / report compatibility (M6a2 additions)

| Field | GUI loader behavior |
|-------|---------------------|
| `quality_summary` | **Ignored** (yaml-cpp reads only known keys) — no parse failure |
| `gate_results` | **Ignored** at bundle summary level |
| `status: passed_with_warnings` | **Loaded** into `CameraArtifactSummary.status`; yellow badge in `ui_util.cpp` |
| `warnings[]` | **Loaded** and shown in camera panel |
| `calibration_report.md` | **Plain-text preview** — includes M6a2 gate table when present in file |

**Conclusion:** M6a2 quality/report additions are **compatible**; GUI does not crash.
Gate details are visible via markdown preview, not yet as structured UI widgets.

---

## 9. Known limitations

These known limitations are environment and display gaps, not parser failures.

Known limitations for native GUI artifact review on this host include:

| Item | Result |
|------|--------|
| `desktop-dev` configure | **Failed** — `find_package(imgui)` missing (`VCPKG_ROOT` unset) |
| `mscal-gui` launch | **Not attempted** — build unavailable on review host |
| GUI unit tests | **Not run** — gated on `MSCAL_WITH_GUI` |
| `system-deps` CI | Passes without GUI (51/51) |

**Launch command (when `desktop-dev` is built):**

```bash
cmake --preset desktop-dev && cmake --build --preset desktop-dev
./build/desktop-dev/apps/mscal_gui/mscal-gui
```

Load paths: **File → Open Artifact Directory…** or camera panel path fields for
`target_observations.yaml`, `reprojection_residuals.yaml`, and bundle autoload.

---

## 10. Bugs and gaps found

| Severity | Item |
|----------|------|
| **Doc/sample gap** | `examples/artifacts/camera_calibrate_minimal/` lacks `reprojection_residuals.yaml` and `calibration_report.md` (pre-M5z/M5ac). GUI autoload shows optional-missing residuals; not a parser bug. |
| **Display gap** | `quality_summary` / `gate_results` not rendered as structured UI (markdown preview only). |
| **Environment** | GUI runtime validation blocked without `desktop-dev` / vcpkg / imgui on review host. |
| **UX gap** | AprilGrid corners show numeric global IDs only — no tag ID / corner-k labeling (acceptable for Phase 1). |
| **Product bug** | **None found** in loader compatibility for current artifact schemas. |

**Production code changes in M6d1:** none.

---

## 11. Recommendation and recommended next wave

**No core GUI implementation required** for Phase 1 artifact compatibility.
Current loaders and overlay model are **target-type agnostic** and tolerate M6a2
quality/report fields.

**Suggested next waves:**

1. **M6d2 — native GUI AprilGrid overlay polish** (optional): tag-aware ID labels,
   refresh `examples/artifacts/*` to full six-file bundles for GUI demos.
2. **M6e1 — camera-calibrate image-size defaults from EuRoC `sensor.yaml`**.
3. **M6f1 — calibration pipeline Phase 1 consolidation** doc.

---

## 12. Answers to review questions

| # | Question | Answer |
|---|----------|--------|
| 1 | Load checkerboard `target_observations.yaml`? | **Yes** |
| 2 | Load AprilGrid `target_observations.yaml`? | **Yes** |
| 3 | Load full calibration artifact set? | **Yes** (current CLI outputs) |
| 4 | Tolerate `passed_with_warnings` + M6a2 fields? | **Yes** (no crash; warnings + markdown) |
| 5 | Residual overlays usable? | **Yes** with current `reprojection_residuals.yaml` |
| 6 | Smallest next GUI wave? | **M6d2** polish + refresh committed example bundles (optional) |
