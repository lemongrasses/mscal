# mscal canonical YAML schemas

This directory holds the canonical example documents for every YAML format
that `mscal_core` reads or writes. Each file is a complete, valid example
with comments documenting every field. They are the source of truth for:

- the `mscal/io/yaml_io.hpp` round-trip layer
- the `schema:` field in every YAML output
- third-party readers (e.g. downstream Python tooling)

If you change one of these schemas, bump the version suffix and add the
new file alongside the old one. Removing a `v1` schema is a breaking
change and requires an ADR.

## Files

- `mscal.calibration_request.v1.yaml` — request envelope for IMU noise
  and camera intrinsics calibration runs.
- `mscal.camera_intrinsics.v1.yaml` — `CameraIntrinsicsResult` output
  produced by `mscal-cli camera-calibrate`.
- `mscal.imu_noise.v1.yaml` — `ImuNoiseResult` output produced by
  `mscal-cli imu-calibrate`.
- `mscal.quality_report.v1.yaml` — per-run quality summary written by
  every pipeline as `quality.yaml`.
- `mscal.diagnostics.v1.yaml` — per-run diagnostics written by every
  pipeline as `diagnostics.yaml`.
- `mscal.artifacts.v1.yaml` — manifest of all files a single run wrote
  to its output directory.
