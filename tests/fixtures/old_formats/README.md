# Files of older versions of mscal

Written by the old programs themselves, not by hand and not edited. Everything in them is simulated: no camera, no rig, no dataset.

| File | Format | Written by a build of | Which is |
|---|---|---|---|
| `calibration_export_v1.json` | `mscal.calibration_export.v1` | 88bfd37 (2026-10-29) | the last commit that wrote it; 7f37645 writes v2 |
| `capture_v1/` | `mscal.capture/1` | 10849ae (2026-12-11) | the last commit that wrote it; 83b33c3 writes version 2 |

Made on 2026-12-24 with the command line of those builds:

- the export: 30 checkerboard pictures drawn by `render()` of that commit's `tests/e2e/test_cli_synthetic.py` (640 x 480, fx = fy = 500, cx = 320, cy = 240, no distortion), then
  `init`, `sensor add`, `dataset import`, `task create`, `run`, `validate`, `adopt`, `export --slot`, in a folder under `/tmp`;
- the recording: `mscal record --mock --out <folder> --duration 0.2`.

Read by `tests/unit/test_old_formats.cpp`.
