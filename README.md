# mscal — multi-sensor calibration workbench (vNext)

mscal calibrates cameras, IMUs and LiDARs, standalone or as a system, with an
auditable history: every calibration **Run** is sealed with the exact inputs it used,
every **Validation** is kept, and results become **Active** only when a user adopts them.

This branch is the vNext rewrite. The previous implementation is at tag `legacy/m8h-final`
(see `docs/legacy.md`).

## Build

```
scripts/dev.sh build          # configure + build (preset "dev"; GUI on)
scripts/dev.sh test           # run unit tests
scripts/dev.sh build headless # no Qt, warnings as errors
```

Requirements: CMake ≥ 3.22, GCC ≥ 11, OpenCV 4, Eigen 3, yaml-cpp, Qt 5.15 Widgets
(or Qt 6) for the GUI. Other dependencies are fetched automatically if missing.
Machine-local settings (Qt prefix, dataset root) go in `scripts/dev.local.sh`.

## Documentation

- `docs/architecture.md` — layers, data model, status
- `docs/adr/` — architecture decisions
- `docs/legacy.md` — where the old code and its test baseline are
