# M6j11 — Phase 1 release preparation and integration review

Wave: `wave/phase1-m6j11-phase1-release-preparation`
Base: `wave/phase1-m6j10-imu-raw-preview-scaling` @ `239a1a5`
Date: 2026-07-14
Scope: release documentation, validation audit, and integration preparation
only — **no product code changed**, no merge/push/rebase/squash/tag performed.

Related: [Phase 1 release note](../phase1_gui_release_note.md),
[M6j9 final validation](m6j9_phase1_gui_final_validation.md),
[operator guide](../../demo/phase1_camera_imu_gui_operator_guide.md).

---

## 1. Outcome

Phase 1 is **ready for integration review**. Both full baselines pass at the
contract numbers, the M6j10 Shared / Per-axis control was verified by a real
interactive mouse click, and the complete 142-commit diff against the
integration base contains no datasets, binaries, or generated output that should
not be committed.

No release-blocking defect was found, so no production feature was added.

---

## 2. Phase 1 history

`main` @ `9d08028` ("build: integrate vcpkg baseline and opencv feature fixes")
is the pre-Phase-1 integration base. From there to `239a1a5`:

- **142 commits**, all linear — `main` is 0 commits ahead of the merge-base.
- **496 files changed, 104 758 insertions(+), 163 deletions(-)**.

The GUI era is the last **28 commits** (`585d692` → `239a1a5`), grouped by wave:

| Waves | Theme |
|-------|-------|
| M6g1–M6g4 | Native GUI demo baseline, smoke launch path, report-preview crash fix |
| M6h0–M6h6 | Camera workflow: session shell, data-source preview, observation overlay, coverage guidance, detector hook, config picker, calibration run, end-to-end demo pass |
| M6i1–M6i5 | IMU workflow: artifact contract audit, raw six-axis preview, Allan curve GUI, calibration hook, artifact bundle normalization |
| M6j1–M6j2 | Unified Camera+IMU summary, presentation demo guide |
| M6j3–M6j5 | Fixed tabbed layout shell, tab-switch flicker fix, mockup layout redesign |
| M6j6–M6j7 | Native path picker + path safety, global visual polish |
| M6j8–M6j9 | Stale camera bundle test fix, final real-display validation |
| M6j10 | Per-axis accelerometer raw-preview scaling |

The earlier commits (pre-`9407739`) cover the camera CLI pipeline, adapters,
detectors, solver, quality gates, and IMU Allan core.

---

## 3. Diff review (`main..239a1a5`)

Reviewed for anything that should not be integrated:

| Check | Finding |
|-------|---------|
| Binary blobs | 10 PNGs, **28.3 KB total** — all tiny synthetic fixtures (AprilGrid ~7 KB each; overlay frames ~145 B each). Acceptable. |
| Real datasets | **None committed.** The EuRoC fixtures under `tests/fixtures/euroc/` are minimal stubs; the real dataset stays local and uncommitted. |
| Large text files | Dominated by legitimate committed test fixtures and example artifacts — `matlab_reference_input.csv` (8193 lines), synthetic `reprojection_residuals.yaml` (~5.9 k / 5.7 k lines), synthetic `target_observations` fixtures. |
| Generated output | None. No `imgui.ini`, no screenshots, no build outputs, no literal `./~`. |
| Secrets / local config | None found. |

The 104 758 insertions are explained by fixtures + example artifacts + docs, not
by accidentally committed data. Largest source files are
`gui/workbench/camera_panel.cpp` (2173) and `apps/mscal_viewer/app.js` (1707).

---

## 4. Validation matrix

Every row below was **actually executed in this wave** unless the Source column
points to an earlier wave, in which case it was executed there and is cited, not
re-claimed.

| # | Item | Command / action | Result | Source |
|---|------|------------------|--------|--------|
| 1 | Environment | `bash scripts/check_env.sh` | **14 OK, 0 WARN, 0 FAIL** | M6j11 |
| 2 | GUI build | `cmake --build build/desktop-dev` | clean (`ninja: no work to do`) | M6j11 |
| 3 | desktop-dev suite | `ctest --test-dir build/desktop-dev --output-on-failure` | **101/101 passed** | M6j11 |
| 4 | system-deps suite | `bash scripts/build_and_test.sh system-deps` | **85/85 passed** | M6j11 |
| 5 | Real X11 GUI validation | `mscal-gui` launched on display `:0` (1920x1080, `XDG_SESSION_TYPE=x11`) | GUI ran interactively; window mapped and driven | M6j11 |
| 6 | **M6j10 Shared / Per-axis toggle** | real mouse click on the **Per-axis** radio, then back to **Shared** | **PASS** — see §5 | M6j11 |
| 7 | Native open / save / folder dialogs | open-file, save-file, folder; cancel-preserves-value; Use Default; invalid-path feedback; dialog-unavailable fallback; `~` expansion / no `./~` | **8/8 PASS** | M6j9 §6 |
| 8 | Normal + narrow viewports | all five pages at 1280x800 and 640x900 (Xvfb capture) | all render; narrow layouts stack to one column | M6j9 §7 |
| 9 | Camera EuRoC calibration | inspect → detect → select → calibrate on the real checkerboard dataset | 2376 frames, 1740/2376 detected, exit 0; six-file bundle; **RMS 0.6111 px**, 100 views / 4200 obs, `passed_with_warnings` with gate warnings surfaced | M6j9 §4 |
| 10 | IMU calibration + Allan artifacts | GUI-driven `imu-calibrate` on the committed fixture | 8192 rows @ 100 Hz, 0 gaps; **eight-file** Allan bundle (`calibration_type: imu_allan`, `sensor_id: imu0`); Allan curves auto-loaded | M6j9 §5, M6j11 §5 |
| 11 | Unified export | Reports / Export → Generate Summary Package | `unified_calibration_manifest.yaml` (schema `mscal.unified_calibration_summary.v1`) + `unified_calibration_summary.md`; schema-consistent | M6j9 §6 |

Baselines moved from the M6j9 numbers (100/100, 84/84) to **101/101** and
**85/85** because M6j10 added one regression test for the new toggle. No test was
skipped, weakened, or removed.

---

## 5. M6j10 Shared / Per-axis toggle — interactive result

**Performed for real.** A display-enabled X11 session was available on `:0`, so
this was validated with actual synthetic mouse clicks (XTest), not inferred.

Setup: `mscal-gui --start-page imu --imu-data-source
tests/fixtures/imu_allan/matlab_reference_input.csv` (the M6j10 preload path);
CSV loaded as `Loaded 8192 rows, 81.91 s @ 100 Hz`.

| Step | Observed | Verdict |
|------|----------|---------|
| Initial state | `Accel scale:` radio defaults to **Shared**; the single accelerometer plot spans `0 → ~9.8` and looks empty — the M6j9 §8 finding reproduced exactly | baseline confirmed |
| Click **Per-axis** | Radio switched; caption *"Per-axis y-ranges (visualization only; gravity is not removed)."* appeared; **three stacked sub-plots** rendered: `accel x` (±0.02, blue), `accel y` (±0.02, orange), `accel z` (**9.79 → 9.83**, green). Oscillation structure clearly visible on all three | **PASS** |
| Click **Shared** | Returned to the single shared-axis plot (legacy behavior) | **PASS — round-trips** |

Two things worth stating explicitly, because they are the whole point of the fix:

1. The `accel z` sub-plot still reads **9.79–9.83 m/s²**. Gravity is **not**
   removed and raw values are **not** modified — only the y-range is per-axis, as
   the caption and tooltip claim.
2. The default is still `Shared`, so existing behavior and screenshots are
   unchanged unless the operator opts in.

The M6j9 §8 finding is therefore **closed**.

---

## 6. Integration target and recommended strategy

### Target

**`main` @ `9d08028`** (`origin/main` is at the same commit).

Evidence:

```text
git merge-base main HEAD        -> 9d0802861f2105b09aedc3fc1f4ab1a217b77a1d
git rev-list --count <mb>..main -> 0        # main is NOT ahead
git rev-list --count <mb>..239a1a5 -> 142   # Phase 1 is linear on top of main
```

`main` is a direct ancestor of `239a1a5`, so no other branch is a better target:
every other `wave/phase1-*` branch is an intermediate point on this same linear
chain, and `chore/agent-workflow-contract-v2` (`712feec`) is likewise contained
in it.

### Recommended strategy

**Fast-forward `main` to `239a1a5` via a reviewed pull request.** Concretely:

1. Push `wave/phase1-m6j10-imu-raw-preview-scaling` (or a
   `release/phase1` branch pointing at `239a1a5`) to `origin`.
2. Open a PR into `main`. Because history is linear and `main` has not moved, the
   PR merges cleanly with **no rebase, no squash, and no conflict resolution**.
3. **Keep the 142 commits** — do **not** squash. Each wave commit carries its own
   validation record in its message and a matching
   `docs/manual_validation/runs/` document; squashing would destroy the
   traceability that the wave protocol exists to produce.
4. A merge commit is optional. Since `main` is strictly behind, a genuine
   fast-forward is available and is the cleanest option; use `--no-ff` only if
   repository policy requires an explicit merge commit for auditability.

### Review entry points for a reviewer

- Scope and limitations: [Phase 1 release note](../phase1_gui_release_note.md).
- Validation evidence: this document §4, plus
  [M6j9](m6j9_phase1_gui_final_validation.md).
- Demo path: [operator guide](../../demo/phase1_camera_imu_gui_operator_guide.md)
  and [demo checklist](../../demo/phase1_camera_imu_gui_demo_checklist.md).

**Nothing was pushed, merged, rebased, squashed, or tagged by this wave.**

---

## 7. Known limitations (carried into integration)

These are **open limitations**, not validation gaps — each is a deliberate Phase 1
scope boundary, not something that failed:

- Detector / camera-calibrate / imu-calibrate execution is **blocking**; no
  progress bar, no cancel, no one-click "Run All".
- Session files persist review references and UI preferences only, **not workflow
  run state**.
- Reports / Export reads the most recent run state **per sensor type within the
  current GUI process**; it cannot aggregate runs across processes.
- No live camera or IMU streaming.
- No stereo, multi-camera, or camera–IMU extrinsic calibration (Phase 2).
- Image resolution must be supplied explicitly or via `--camera-config`.
- Real datasets remain local and uncommitted; the operator guide's example paths
  are machine-specific.
- The GNOME/GTK file chooser requires **Enter** to commit a path typed into the
  Ctrl+L location bar before **Select** becomes active. This is portal/GTK
  behavior, not an mscal defect (recorded in M6j9 §6), but it will look like one
  during a live demo.

---

## 8. Repository hygiene

- No product code changed in this wave; the commit is documentation only.
- No generated outputs, screenshots, build files, `imgui.ini`, literal `./~`, or
  local settings committed.
- Screenshots taken for §5 were written to a scratch directory outside the
  repository and are not committed.
- `./imgui.ini` remains a pre-existing, **gitignored** leftover
  (`.gitignore:52`); `apps/mscal_gui/main.cpp` sets `io.IniFilename = nullptr`, so
  the current GUI does not write it.
- Working tree clean after commit.
