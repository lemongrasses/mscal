# Known issues (open)

An issue stays here until its cause is found and fixed. "Could not reproduce" does not close one.

## KI-1 `Targets.CheckerboardDetectionOnRenderedImage` aborted once under ASan with leak detection

- Seen: 2026-10-22, `asan` preset, `ASAN_OPTIONS=detect_leaks=1:abort_on_error=1`,
  `ctest -E Gui -j 8`. Result "Subprocess aborted" after 0.50 s; the run log was not kept with
  `--output-on-failure`, so the sanitizer message is unknown.
- Not reproduced since: the test alone with `--repeat until-fail:10`; non-GUI unit tests at `-j 16`
  x3; the original set (`-E Gui -j 8`, with the end-to-end tests) x3 — all passed.
- Not seen without leak detection (dev, headless, asan presets, CI).
- Suspects (unverified): a leak report from OpenCV's thread pool at exit under parallel load, or
  a resource limit under parallel load. The committed `asan` preset runs with `detect_leaks=0`.
- Next: when it happens again, keep the full output (`--output-on-failure`, `ASAN_OPTIONS` with
  `log_path=`). Re-check periodically with
  `ASAN_OPTIONS=detect_leaks=1:abort_on_error=1:log_path=/tmp/asan ctest --test-dir build/asan -E Gui -j 8 --repeat until-fail:5`.

## KI-2 LiDAR–camera validation passes runs with large translation error on KITTI

- Seen: 2026-10-22, algorithm/validator 1.2.0, five KITTI raw calibration drives (reference-tool
  comparison, `docs/evidence/lidar_camera.md`). point_to_plane runs 15–24 cm from KITTI's
  reference pass acceptance (two of five drives per prior setting); 0058 passes or fails with the
  prior at the same error. Outcomes do not track the error for either method.
- The checks constrain residuals, scale and held-out normals, none of which sees a translation
  along the weakly constrained (vertical) direction.
- Candidate: a board-outline check (in-plane offset of each free-standing board's LiDAR extent from
  its corner grid; independent of plane distances). Adding a Required check changes the
  Validation definitions — to be proposed to the owner, not added silently.

## KI-3 Systematic vertical offset of point_to_plane on KITTI

- Mean dt y −15.7 cm over five drives against KITTI's reference; board_normals −1.1 cm. Not seen on
  synthetic data. Which one is right is undecided (the reference is a toolbox output). Pending:
  the board-outline check (its first run was stopped by the host for low memory).
