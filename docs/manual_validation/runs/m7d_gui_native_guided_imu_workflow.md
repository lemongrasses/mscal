# M7d GUI-native guided IMU workflow

## Guided operator workflow

The IMU Calibration page now opens in Guided mode:

1. Enter a session name and select the raw CSV.
2. Inspect the header and confirm the suggested timestamp, gyroscope, and
   accelerometer columns.
3. Confirm the timestamp unit and inferred sample rate, or enable an explicit
   manual sample-rate override.
4. Load the six-axis preview and inspect dataset diagnostics.
5. Calibrate with the existing `imu-calibrate` execution path.
6. Review the automatically loaded Allan curves, noise summary, calibration
   bundle, report, and Reports / Export summary.

The normal workflow exposes no output or Allan artifact paths. Gyroscope input
is explicitly interpreted as `rad/s` and accelerometer input as `m/s2`, matching
the existing CLI contract. The GUI does not silently convert unsupported
measurement units.

## CSV mapping and inference

The header inspector suggests common canonical, ROS-style, and abbreviated
column names. Every required mapping remains visible and editable. Mappings
must name seven existing, distinct columns. Mapped values must be numeric and
finite, timestamps must be strictly monotonic, and at least 32 samples are
required.

Comma is the only supported delimiter because that is the current CSV adapter
contract. Timestamp units may be selected as seconds, milliseconds,
microseconds, or nanoseconds. `auto` uses the same header/magnitude rules as
the established adapter. The displayed sample-rate suggestion is derived from
the median timestamp interval and must be between 0.1 and 100000 Hz.

For a canonical CSV with automatic units, the original source is passed
directly to `imu-calibrate`, preserving deterministic inputs. A non-canonical
mapping or explicit unit/rate override produces a normalized canonical CSV
before invoking the same CLI. A manual rate reconstructs `time_s` explicitly;
it is never applied invisibly.

## Managed workspace

The shared M7c session sanitizer and root are reused:

```text
/tmp/mscal/<sanitized-session-name>/
  imu/
    guided_input.csv
    calibration/
  reports/
```

`guided_input.csv` is created only when normalization is needed. Changing the
session name changes future paths and never deletes prior data. No literal
repo-local `./~` path is used.

## Advanced / Import Existing

Collapsed advanced sections retain the existing format/profile/run-id
inspection, calibration output override, generated command inspection, and
Allan artifact import controls with M6j6 path pickers. Guided source, mapping,
sensor, and units always take precedence. The calibration output override is
used only when its checkbox is enabled; imported Allan results are review-only
and never mixed into a guided calibration.

## Sessions and compatibility

Guided IMU fields are stored in an optional `imu.guided` block in
`mscal.gui_session.v1`. Camera session fields and the schema identifier are
unchanged. Legacy files without `imu` or either guided block continue to load.
Process state is not serialized.

## Validation record

Observed on 2026-07-13:

- `bash scripts/check_env.sh`: 14 OK, 0 WARN, 0 FAIL.
- `cmake --build build/desktop-dev`: passed.
- focused guided IMU, CSV, calibration, Camera guided regression, and session
  tests: 6/6 passed.
- focused raw-preview, M6j10 scaling, execution, Allan, and M6j6 path-picker
  E2E scripts: passed.
- `ctest --test-dir build/desktop-dev --output-on-failure`: 108/108 passed.
- `bash scripts/build_and_test.sh system-deps`: 90/90 passed.

Xvfb frames outside the repository covered fresh guided state, automatic
suggestions and visible manual mapping controls, validation errors, raw
preview, Shared and Per-axis accelerometer views, preloaded completed Allan
results and noise summary, Advanced, and a 640 px stacked layout. All frame
captures completed after 12 rendered frames. The sandbox emitted a benign
shader-cache permission notice; rendering and PNG capture succeeded.

A pre-M7d system-deps CLI binary and the current desktop CLI were run against
the same canonical fixture, run ID, sensor, and profile. Parsed result,
quality, diagnostics, and artifact-index YAML matched semantically after
excluding the intentionally different output-directory field. Allan curve and
noise-summary CSV plus the Markdown report matched byte-for-byte. Text-only
YAML differences were limited to yaml-cpp floating-point formatting.

## Limitations

- CSV/file input only; no live stream.
- Comma-delimited, unquoted fields only.
- Canonical `rad/s` and `m/s2` measurement units only.
- One IMU sensor per guided run.
- Calibration remains synchronous.
- No Camera-IMU extrinsics or Allan algorithm changes.
