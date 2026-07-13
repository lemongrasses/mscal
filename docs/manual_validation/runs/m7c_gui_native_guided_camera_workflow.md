# M7c GUI-native guided camera calibration workflow

## Guided operator workflow

Camera Calibration opens in Guided mode. The operator names the session,
chooses an image folder or EuRoC camera folder, configures a checkerboard or
AprilGrid, confirms the single pinhole/radtan camera and sensor identifier, and
then uses Detect, Dataset Quality, Calibrate, and Results / Export. The first
readable dataset image supplies width and height when possible.

The GUI validates structured values before execution and continues to invoke
the existing `detect-targets-debug`, `select-target-observations`, and
`camera-calibrate` commands. Detection observations, M7b dataset preflight,
calibration artifacts, and M7a diagnostics use the existing automatic loaders.

## Managed workspace

For session `camera-demo`, generated and output paths are:

```text
/tmp/mscal/camera-demo/
  generated/
    target_config.yaml
    camera_config.yaml
  camera/
    detect/
    selected/
    calibration/
  reports/
```

The session component uses the existing sanitizer and all execution paths use
the existing normalization helpers. Renaming a session changes subsequent
defaults; it does not remove an older workspace.

## Target and camera settings

Checkerboard settings are inner-corner rows, inner-corner columns, and positive
square size in metres. AprilGrid settings are tag rows, tag columns, positive
tag size, non-negative spacing ratio, and tag family. Generated target YAML
uses the field names already accepted by the target-config parser.

Camera settings are sensor identifier, `pinhole` model, `radtan` distortion
model, and positive image dimensions. Generated camera YAML remains a camera
sensor document with a `resolution: [width, height]` field accepted by
`camera-calibrate`.

## Advanced / Import Existing and precedence

The collapsed Advanced / Import Existing area retains target YAML, camera YAML,
existing observations, detector output, selection output, and calibration
output controls, including native Browse controls. Configuration source is an
explicit pair:

- Generated uses both structured Target and Camera settings.
- Imported uses both imported YAML files and requires both to exist.

The workflow never combines one generated configuration with one imported
configuration. Output overrides affect only their named output directory.

## Session compatibility

The existing `mscal.gui_session.v1` camera block may contain an optional
`guided` mapping. Loading an older session without that mapping keeps guided
defaults and remains valid. No schema version or required field changed.

## Automated validation

The M7c unit test covers structured validation and both YAML serializers,
managed-path sanitization, image-dimension discovery, Guided defaults, and
generated/imported precedence. Session writer/loader tests cover optional
guided round trips and legacy sessions without the optional block.

Validation record:

- `bash scripts/check_env.sh`: passed (14 OK, 0 WARN, 0 FAIL).
- `cmake --build build/desktop-dev`: passed.
- focused Camera GUI, serialization, adapters, detector, calibration, session,
  M7a, M7b, legacy advanced, and path tests: passed. The focused run included
  the guided workflow unit test, session loader/writer, both camera adapters,
  target-config parser, detector and calibration E2E tests, M7a quality
  diagnostics, M7b dataset preflight, and native GUI regression smokes.
- `ctest --test-dir build/desktop-dev --output-on-failure`: passed, 107/107.
- `bash scripts/build_and_test.sh system-deps`: passed, 90/90.
- `mscal-gui --smoke-exit`: passed without opening a display.
- A deterministic AprilGrid detector run found the target in 4/4 frames.
- A deterministic checkerboard selection/calibration run selected 8/8 views,
  passed all quality gates, and wrote the complete M7a/M7b artifact set.
- `git diff 900cb3c -- apps/mscal_cli calibration backends core adapters`
  was empty. The execution commands, solver inputs, calibration math,
  intrinsics, distortion, residuals, quality gates, and diagnostic
  calculations are therefore unchanged from the M7b base.

## Xvfb inspection

Frame captures were written under `/tmp`, inspected, and not committed. Xvfb
rendering passed for:

- a fresh checkerboard Guided page and its missing-dimension validation;
- an AprilGrid page loaded from an image folder, with 552 x 552 dimensions
  discovered from the first valid image;
- 4/4 successful AprilGrid detections, overlays, and 100% 3x3 image coverage;
- a completed calibration bundle containing M7a quality summaries and M7b
  dataset summaries;
- expanded Advanced / Import Existing controls and explicit paired precedence;
- the 640 px stacked layout.

## Remaining limitations

- Camera execution is synchronous and has no cancellation or progress bar.
- Only one camera, pinhole/radtan calibration, and file-based datasets are
  supported.
- There is no live stream, stereo, multi-camera, or Camera-IMU extrinsics.
- The GUI does not remove images automatically.
- Existing sessions persist configuration and review state, not a running
  subprocess.
