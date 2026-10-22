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
