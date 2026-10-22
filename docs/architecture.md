# mscal vNext architecture (living document)

Short, current description of how vNext is built. Decisions with alternatives are in
`docs/adr/`. Requirements: *mscal v1 requirements baseline* (2026-10-16) as amended in the
2026-10-21/22 design discussion.

## Layers

| Layer | Library | Responsibility |
|---|---|---|
| core | `mscal_core` | `Result`/`Error`, IDs (ULID), hashes, time, crash-safe file IO, workspace lock |
| model | `mscal_model` | Versioned JSON records: Workspace, Sensor, Dataset, Task, Run, Validation, AdoptionEvent; outcome rules; slot keys |
| store | `mscal_store` | The only code touching workspace files: lock, immutable records, Run `.partial` → seal, recovery of unsealed runs as Aborted, adoption log (seq + CRC, torn last line quarantined) |

Rule: lower layers never depend on higher ones; no GUI framework below `apps/gui`.

## Build

- CMake ≥ 3.22, C++20 (GCC 11). Presets: `dev` (GUI on), `headless` (no Qt, -Werror),
  `release`. Use `scripts/dev.sh build|test|run`.
- Dependencies: system OpenCV 4, Eigen 3, yaml-cpp; nlohmann_json, CLI11, apriltag and
  GoogleTest from the system if found, else fetched at pinned releases.
- GUI: Qt Widgets 5.15 (the Jetson's version; Qt 6 also accepted).

## Status

| Stage | State |
|---|---|
| 0 Skeleton + core utilities | done |
| 1 Data model + workspace store | done |
