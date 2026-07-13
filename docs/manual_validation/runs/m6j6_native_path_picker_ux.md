# M6j6 — Native path picker and path safety UX

Wave: `wave/phase1-m6j6-native-path-picker-ux`
Scope: path-entry UX and path safety only. No calibration math, CLI behavior,
artifact schema, or M6j5 page-layout changes.

## Problem

Most GUI paths required manual typing. Typing `~/…` into an output field
created a literal `./~` directory inside the repository because the tilde was
never expanded (`std::filesystem::create_directories("~/x")` treats `~` as a
plain relative directory name).

## Dependency / integration

- **Library:** Native File Dialog Extended (NFD-Extended), vcpkg port
  `nativefiledialog-extended` 1.3.0 (zlib license), added to the `gui`
  vcpkg manifest feature. Built with the **D-Bus portal backend**
  (`NFD_PORTAL=ON` in the upstream port), so dialogs are served by
  `xdg-desktop-portal` at runtime; vcpkg builds `dbus` (libdbus) itself.
- **Overlay port:** `cmake/vcpkg-overlay-ports/dbus` — upstream dbus port
  with the default `systemd` feature removed. Only the libdbus client is
  needed; `libsystemd` requires meson/python3-venv tooling beyond the mscal
  baseline. Wired via `overlay-ports` in `vcpkg-configuration.json`.
- **System prerequisites (vcpkg autotools ports, e.g. libxcrypt):**
  `autoconf autoconf-archive automake libtool` — added to Group B in
  `scripts/bootstrap_ubuntu22.sh`.
- **Feature flag:** `MSCAL_WITH_NATIVE_FILE_DIALOGS` (default ON, declared in
  `cmake/Capabilities.cmake`, exported in `mscal/capabilities.hpp`). When OFF
  the GUI still compiles: Browse… buttons render disabled with a tooltip and
  manual path entry is the fallback. Only used when `MSCAL_WITH_GUI=ON`;
  `system-deps` builds are unaffected (GUI OFF).
- No dependency is downloaded at application runtime.

## Dialog service

`gui/workbench/native_file_dialog.{hpp,cpp}`:

- `choose_open_file(filters, default_path)`
- `choose_save_file(filters, default_path, default_name)`
- `choose_folder(default_path)`
- `native_file_dialogs_available()`, `shutdown_native_file_dialogs()`

UTF-8 paths (NFD `*U8` API), lazy `NFD_Init`, single `NFD_Quit` at app
shutdown. Cancellation is reported as `cancelled` (not an error) and leaves
the previous field value unchanged; dialog errors surface under the path row.

## Shared path utilities

`core/include/mscal/io/path_utils.hpp`, `core/src/io/path_utils.cpp`:

- `expand_user_path(input, error*)` — expands exactly `~` and `~/…` using
  `$HOME`; `folder/~name` and `~user/…` are never expanded; clear error when
  HOME is unset. No shell expansion.
- `normalize_user_path(input, base_dir, error*)` — expand + resolve relative
  paths against `base_dir` + `lexically_normal()`. Purely lexical (no
  `canonical()`), so non-existing output paths stay representable.

All GUI-run output paths (detector, selection, calibration, IMU calibration,
unified export, session save) pass through `normalized_picker_path()` before
`create_directories()`. This prevents any future literal `./~` directory.

## Path picker row

`draw_path_picker_row()` in `gui/workbench/ui_util.{hpp,cpp}`:

```text
Label
[ editable path input                ] [ Browse… ] [ Use Default ]
validation/status message
```

- editable text field keeps manual entry (copy/paste, automation, experts);
  a committed leading `~`/`~/` is expanded in place,
- Browse… opens the mode-appropriate native dialog (open file / save file /
  folder),
- optional Use Default fills the field only (never creates directories),
- textual status line: `Ready`, `File found`, `Folder found`,
  `Will be created`, `Missing`, `Wrong file type`, `Permission error`.

## Updated path fields

Camera (dataset panel):
- Dataset folder — folder chooser
- Target-config YAML — open file, filter `yaml,yml`
- Camera-config sensor.yaml — open file, filter `yaml,yml`
- Detector output directory — folder chooser + Use Default
- Target observations — open file, filter `yaml,yml`
- Calibration input observations — open file, filter `yaml,yml`
- Selection output directory — folder chooser + Use Default
- Calibration output directory — folder chooser + Use Default

IMU:
- IMU input CSV (raw preview) — open file, filter `csv`
- IMU calibrate input CSV — open file, filter `csv`
- IMU calibrate output directory — folder chooser + Use Default
- Allan artifact directory — folder chooser

Artifact Review / session:
- Artifact directory — folder chooser, plus **Open artifacts.yaml…** which
  resolves the file to its parent bundle directory
- Session file (load) — open file, `*.mscal-session.yaml` (YAML filter)
- Save session path — save file dialog with default name

Reports / Export:
- Unified export directory — folder chooser + Use Default

## Default output directories

`default_session_output_dir()` builds
`/tmp/mscal/<sanitized-session-name>/<leaf>` with leaves
`camera/detect`, `camera/selected`, `camera/calibration`, `imu/calibration`,
`unified-report`. Session name comes from the save-session name or the loaded
session; fallback `mscal_gui_session`. The component is sanitized to
`[A-Za-z0-9._-]`. “Use Default” only populates the text field; directories
are created when the user runs the operation.

## Headless behavior

All `--smoke-*` code paths exit before the render loop, so no dialog can ever
open headlessly; dialogs open only from a user Browse… click. All existing
smoke/CLI path arguments (`--open-artifacts`, `--camera-data-source`,
`--target-observations`, `--imu-data-source`, `--imu-allan-artifact-dir`,
`--imu-calibrate-output-dir`, `--unified-export-dir`, …) are unchanged.

## Tests

- `unit_path_utils` (`tests/unit/test_path_utils.cpp`) — tilde expansion,
  embedded-tilde non-expansion, HOME-unset error, relative normalization,
  non-existing output preservation, `./~` regression guard.
- `e2e_native_gui_path_picker_ux` — source/docs presence for the dialog
  service, picker row, filters, defaults, headless fallback, plus GUI
  headless smoke regression and a repo-root `~` tripwire.

## Validation record

- desktop-dev: full build OK; `unit_path_utils` PASS; GUI ctest suite PASS
  (see final wave report for counts).
- system-deps: full baseline PASS (see final wave report).
- Manual native-dialog validation: **not performed in this wave run** — the
  wave was executed on a headless host (Xvfb render smoke only). The portal
  backend additionally needs a running `xdg-desktop-portal`; see Known
  limitations.
  **Update (M6j9):** no longer pending. Open-file, save-file, and folder
  dialogs — plus cancel, Use Default, invalid-path feedback, the
  dialog-unavailable fallback, and the `./~` guard — were interactively
  validated on a real display-enabled portal session and all passed. See
  [M6j9 §6](m6j9_phase1_gui_final_validation.md).

## Known limitations

- Dialogs use the XDG desktop portal; on hosts without a running
  `xdg-desktop-portal` service the Browse… click reports a dialog error in
  the GUI (manual entry keeps working).
- Dialogs are modal and blocking, consistent with the existing synchronous
  run hooks (M6h4a/M6h5 prototypes).
- The Allan curve override fields (`allan_curve.csv`, noise summary) and the
  Artifact Review detail-panel override fields keep plain manual entry.
- Named-user expansion (`~user/…`) is intentionally unsupported.
