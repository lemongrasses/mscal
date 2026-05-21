# ADR-0003 — Phase 1 M1b: IMU dataset adapter layer

Status: Accepted (2026-05-21).

## Context

Phase 1 M1 (`wave/phase1-m1-imu-csv-adapter`) shipped the first
end-to-end IMU CSV path: `mscal-cli inspect-dataset --imu <csv>
--sensor-id <id> --out <dir>` produced `diagnostics.yaml` and
`artifacts.yaml` for any IMU CSV that satisfied the M1 column /
timestamp contract.

The shape of that wave left CSV as the *implicit dataset model*: the
CLI called `mscal::adapters::imu_csv::load_imu_csv` directly, the
diagnostics math lived inside the CSV reader, and the CSV reader was
the only thing that knew the rules for translating a file on disk into
canonical mscal samples. Adding rosbag1, rosbag2, binary packet logs,
vendor-specific IMU logs, or Kalibr-style exported datasets would
either fork the CSV path or smear format-specific logic into the CLI.

Both options are unacceptable. The desired architecture is:

```text
raw file / external data source
      ↓
format-specific adapter
      ↓
canonical mscal IMU data model
      ↓
diagnostics / calibration / GUI / reports
```

M1b is a behavior-preserving refactor that introduces a minimal,
extensible IMU dataset adapter layer ahead of M2 Allan variance.

## Decisions

1. **`adapters/common` is the new format-neutral adapter library.**
   It owns four public types and one builder:
   - `mscal::adapters::common::ImuDataSourceConfig` — request shape
     (input path, sensor id, requested format, optional timestamp-unit
     override, max rows, gap factor).
   - `mscal::adapters::common::ImuAdapterMetadata` — format-neutral
     provenance attached to every loaded dataset (adapter_name,
     detected_format, input_path, timestamp_unit_inferred, warnings,
     rejection_reasons).
   - `mscal::adapters::common::ImuDatasetLoad` — canonical
     `mscal::ImuDataset` + `ImuAdapterMetadata`.
   - `mscal::adapters::common::IImuDatasetReader` — minimal pure-virtual
     interface every concrete adapter implements.
   - `mscal::adapters::common::ImuAdapterRegistry` — runtime registry
     mapping a format name (lowercase) to a factory + sniffer; also
     handles the special `"auto"` resolution rule.
   - `mscal::adapters::common::build_imu_diagnostics()` — format-neutral
     dataset-level diagnostics derived from samples + metadata. Every
     adapter funnels through this function so adding rosbag does not
     mean re-implementing dt statistics, gap detection, or norm stats.

2. **CSV is the first concrete adapter, not the dataset model.**
   `adapters/imu_csv` now exposes `ImuCsvReader : IImuDatasetReader`
   and `register_imu_csv_adapter(registry)`. The legacy
   `load_imu_csv` / `load_imu_csv_from_string` entry points are kept
   so the existing unit tests continue to exercise the CSV parser
   directly. They are now thin wrappers that call
   `build_imu_diagnostics()` internally — the math sources of truth
   are unified.

3. **Adapter registration is explicit, not auto-magical.** The CLI
   creates a registry, calls `register_imu_csv_adapter()`, and only
   then resolves a request. This avoids the static-library
   auto-registration hazard (entries getting stripped by the linker)
   and makes the supported-format list auditable by reading
   `apps/mscal_cli/main.cpp`.

4. **`--imu-format auto|csv` is the M1b CLI surface.** When the flag
   is omitted, the CLI defaults to `auto`, which iterates the
   registered adapters in registration order and accepts the first
   whose `sniff(path)` returns true. The CSV sniffer accepts paths
   with `.csv` / `.tsv` / `.txt` extensions, plus any file whose first
   non-comment line looks like an IMU CSV header. There is no silent
   fallback — `--imu-format rosbag1` against a CSV fails with exit
   code 1 and an error message listing the supported formats.

5. **CLI exit codes are unchanged.** Adapter resolution failures
   (`InvalidArgument` from the registry) map to exit 1 (user error).
   Missing inputs map to exit 2 (dataset error). Parser errors continue
   to map to exit 2 as in M1. The CLI continues to return exit 5 from
   the not-yet-implemented branches.

6. **Dependency direction stays acyclic and core stays clean.**
   ```
   mscal_core
       ↑
   adapters_common
       ↑
   adapters_imu_csv
       ↑
   mscal_cli
   ```
   `mscal_core` did not gain any adapter-facing types. The public
   header boundary scanner still passes with 25 headers and zero
   violations.

7. **Diagnostics consumers stop depending on the CSV adapter.** The
   CLI now imports `mscal/adapters/common/*.hpp` and computes the
   `ImuDiagnostics` itself via `build_imu_diagnostics()` rather than
   reading it out of the CSV load result. Future adapters do not need
   to know how `diagnostics.yaml` is shaped.

## Adapters expected after M1b

These are out of scope for this wave but motivated the layering and
should be addable without changing `mscal_core` public headers or the
calibration solver APIs:

- `rosbag1` — ROS1 `.bag` files with a configurable IMU topic.
- `rosbag2` — ROS2 sqlite-backed bags with a configurable IMU topic.
- `custom_delimited_text` — non-comma delimiters with a sidecar config.
- `custom_binary_packet_log` — fixed-record binary streams.
- `vendor_specific_imu_log` — e.g. XSens, Vectornav, ADIS proprietary
  exports.
- `kalibr_style_export` — datasets exported from a Kalibr-style tool
  with a known column convention.

Adding any of the above means:
1. A new `adapters/<format>/` library that depends on
   `mscal::adapters::common`.
2. A `register_<format>_adapter()` call in `apps/mscal_cli/main.cpp`.
3. Optional: a GUI dropdown entry that maps to the same format string.

`mscal_core`, the diagnostics builder, the calibration solver APIs,
and the report writers should not need to change.

## Consequences

- The CLI defaults to `--imu-format auto`, so all existing M1 scripts
  continue to work unchanged.
- The new `unit_adapter_common` and `e2e_inspect_dataset_imu_formats`
  tests pin the contract: explicit `csv`, auto-detection, unsupported
  formats, missing-file handling, and the equality between legacy CSV
  diagnostics math and the new builder.
- M2 (Allan variance) can build on `ImuDataset` + `ImuAdapterMetadata`
  without touching CSV parsing details.
