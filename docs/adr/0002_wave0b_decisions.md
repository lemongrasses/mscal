# ADR-0002 — Wave 0b: canonical types, schemas, and tiny in-tree test runner

Status: Accepted (2026-05-20).

## Context

Wave 0b adds the public `mscal_core` data model and YAML schemas for Phase
1. Three decisions deserve to be written down beyond the ADR-0001 baseline.

## Decisions

1. **`mscal_core` is the only library that owns canonical Phase 1
   types.** Adapters, target detectors, and backends translate into and
   out of these types. The boundary check (now run in `--strict` mode)
   ensures no third-party header leaks into `core/include/mscal/`.

2. **YAML I/O hides yaml-cpp from the public surface.** The interface in
   `core/include/mscal/io/yaml_io.hpp` accepts and returns canonical
   structs only. yaml-cpp lives entirely inside `core/src/io/yaml_io.cpp`.
   Wave 0b ships the minimum round-trip set: `ArtifactIndex`,
   `ImuNoiseRequest`, `CameraIntrinsicsRequest`. Result, quality, and
   diagnostics serializers will land alongside the milestones that
   actually produce them.

3. **Unit tests use a tiny in-tree check macro for now (not GoogleTest).**
   The Ubuntu 18.04 sanity host ships `libgtest-dev` as source-only, and
   bootstrapping a uniform GoogleTest binary across both the local sanity
   path (no vcpkg) and the CI path (vcpkg-managed) added more setup
   complexity than the simple value checks in Wave 0b deserve.
   `tests/unit/check_macros.hpp` provides `MSCAL_CHECK`, `MSCAL_CHECK_EQ`,
   `MSCAL_CHECK_NEAR`, and `MSCAL_TEST_REPORT`. Each test is a self-
   contained executable; CTest runs them via plain `add_test`. We will
   migrate to GoogleTest in M3+ when fixtures / parameterized tests
   become useful.

4. **`MSCAL_BUILD_APPS` is a new CMake option (default `ON`).** It lets
   the local sanity build compile and test `mscal_core` without
   requiring CLI11 / GLFW / ImGui to be installed system-wide. CI keeps
   it `ON` and pulls those dependencies via vcpkg.

5. **`SO3` / `SE3` are tiny in-tree structs over Eigen, not Sophus.**
   This keeps `mscal_core` permissive-license-friendly. The structs
   provide the minimum surface used in Phase 1 (identity, inverse,
   composition, vector application, matrix conversion).

## Consequences

- New schema files in `schema/` become the source of truth for both
  yaml_io.cpp and external readers. Bumping the version suffix is the
  only allowed way to break a schema; an ADR is required.
- `mscal_core` is now real (non-placeholder) code; subsequent milestones
  may extend it but must keep the boundary clean.
- `MSCAL_BUILD_APPS=OFF` is a documented partial-build mode for sanity
  testing in environments that lack CLI11 / ImGui / GLFW.
