Wave: M6j6
Title: Native path picker and path safety UX
Type: Native GUI UX

Base branch: wave/phase1-m6j5-mockup-gui-layout-redesign
Base commit: 8fdd6ee
Create branch: wave/phase1-m6j6-native-path-picker-ux

Objective:

Make GUI path entry convenient with native dialogs while retaining editable,
headless-safe text fields and preventing unsafe path interpretation.

Required changes:

- Add native open-file, save-file, and folder dialogs with an editable path
  fallback when native dialogs are unavailable or canceled.
- Normalize accepted paths and safely expand `~` and `~/...` without treating
  other tilde forms as the home directory.
- Prevent creation or use of a literal repo-local `./~`.
- Provide one shared path-picker row used consistently by path fields.
- Apply the shared UX to Camera, IMU, Artifact Review, Session load/save, and
  Reports / Export path fields.
- Cover Camera data/config/observation and output paths, IMU data/artifact and
  output paths, artifact bundle directories, session open/save paths, and
  unified report export paths with the appropriate dialog mode.
- Add **Use Default** actions for output paths. These actions populate fields
  but do not create directories.
- Ensure all headless and automated smoke paths never open native dialogs;
  dialogs may open only after an explicit user Browse action.
- Add path utility and GUI contract tests for expansion, normalization,
  repo-local `./~` prevention, shared rows, defaults, and headless behavior.

Non-goals:

- No calibration-math changes.
- No CLI behavior changes.
- No artifact or public schema changes.
- No broad GUI layout or architecture changes.

Acceptance criteria:

- Supported GUI path fields retain direct text editing and offer the correct
  native open, save, or folder picker.
- `~` and `~/...` resolve safely; literal repo-local `./~` is rejected or
  normalized away before filesystem writes.
- Output defaults are deterministic and safe, and **Use Default** only updates
  the field.
- Canceling or lacking a native dialog leaves a usable editable fallback.
- Existing and new headless smoke tests complete without opening dialogs.
- Automated tests cover path semantics and integration needles.

Special repository state:

No literal `./~` directory or generated path-picker output may remain in the
repository.

Additional validation:

```bash
ctest --test-dir build/system-deps --output-on-failure -R "path_utils|native_gui_path_picker_ux"
ctest --test-dir build/system-deps --output-on-failure -R "native_gui|gui"
```

Documentation:

Update the native GUI operator documentation and add a manual-validation record
covering dialog availability, editable fallback, path safety, defaults, and
headless limitations. Record interactive visual validation only if performed.

Commit title: gui: add native path picker workflow
