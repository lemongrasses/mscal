# M6j4 — Fix Fixed-Layout Tab Switching Flicker

## 1. Branch / commit

Branch: `wave/phase1-m6j4-fix-tab-switch-flicker`
Based on: `wave/phase1-m6j3-fixed-layout-gui-shell` (55400e5)

## 2. Scope

Bugfix wave. After M6j3 introduced a fixed tabbed layout, clicking a tab caused
visual flickering and/or unstable repeated switching. No features added, no
calibration behavior changed.

## 3. Root cause

In M6j3's `render_frame()`:

```cpp
int active_tab = 0;
for (int i = 0; i < 5; ++i) {
    if (kTabs[i].mode == state().active_mode) { active_tab = i; break; }
}
// ...
ImGuiTabItemFlags tab_flags =
    (i == active_tab) ? ImGuiTabItemFlags_SetSelected : 0;
```

`ImGuiTabItemFlags_SetSelected` was applied **every frame** to the tab matching
`active_mode`. `SetSelected` is a one-shot force-switch signal, not a "this is
the current tab" indicator. Setting it every frame means ImGui receives a
"force switch to tab X" request on each render pass, which interferes with its
internal selection tracking and causes repeated switching / flicker.

Additionally, `workbench_set_mode()` set `active_mode` directly, causing
external mode changes to fight the tab bar's own tracking on every subsequent
frame (not just the first frame after the switch).

## 4. Fix strategy

Introduce `pending_mode` — a single-use mode request that is consumed once per
render, using `std::optional<CalibrationWorkflowMode>`:

```cpp
struct WorkbenchState {
  CalibrationWorkflowMode                active_mode{CalibrationWorkflowMode::Home};
  std::optional<CalibrationWorkflowMode> pending_mode;
  // ...
};
```

`workbench_set_mode()` now sets `pending_mode` instead of `active_mode`:

```cpp
void workbench_set_mode(CalibrationWorkflowMode mode) {
  state().pending_mode = mode;
}
```

At the start of each `render_frame()` tab bar block, `pending_mode` is
consumed once:

```cpp
int force_tab_idx = -1;
if (state().pending_mode.has_value()) {
  state().active_mode  = state().pending_mode.value();
  state().pending_mode.reset();
  for (int i = 0; i < 5; ++i) {
    if (kTabs[i].mode == state().active_mode) { force_tab_idx = i; break; }
  }
}
```

`ImGuiTabItemFlags_SetSelected` is then applied only when `i == force_tab_idx`
(which is `-1` on all normal frames after the initial switch):

```cpp
ImGuiTabItemFlags tab_flags =
    (i == force_tab_idx) ? ImGuiTabItemFlags_SetSelected : 0;
```

On the frame the user clicks a tab, `BeginTabItem()` returns true for that tab
and `state().active_mode = kTabs[i].mode` is updated. No `SetSelected` is
involved for user-initiated clicks — ImGui's own click handling is used.

The three navigation shortcut buttons in `draw_home_content()` were also
changed to write `state().pending_mode` instead of `state().active_mode`
directly, so they go through the same one-shot path.

## 5. External mode behavior preserved

- `--open-artifacts` calls `workbench_load_artifact_directory()` then
  `workbench_set_mode(ArtifactReview)`. With the fix, this sets
  `pending_mode = ArtifactReview`. On the next frame, it is consumed once,
  `SetSelected` is applied once, and the Artifact Review tab is selected.
  Subsequent frames: no `SetSelected`, stable selection.

- Camera calibration run auto-switch (`camera_calibration_run.cpp` calls
  `workbench_set_mode(ArtifactReview)` after a successful run) works the same
  way — one-shot switch via `pending_mode`.

- Home / Session shortcut buttons now also use `pending_mode`, so they switch
  correctly without re-triggering every frame.

## 6. No docking re-enabled — no docking

- `ImGuiConfigFlags_DockingEnable` remains unset.
- `DockSpaceOverViewport` remains removed.
- `io.IniFilename = nullptr` unchanged.
- All fixed-layout window flags (`NoMove`, `NoResize`, `NoDocking`, etc.)
  unchanged.

Reports / Export, Camera Calibration, IMU Calibration, Artifact Review,
and Home / Session all continue to render inline inside the single root window.

## 7. Smoke / manual validation

Headless smokes all pass:
- `--smoke-exit`: ok
- `--open-artifacts ... --smoke-exit-after-load`: ok (pending_mode path)
- `--imu-data-source ... --smoke-exit-after-imu-load`: ok
- `--unified-camera-artifacts ... --smoke-exit-after-unified-export`: ok

E2E test `e2e_native_gui_fixed_layout_tab_switch.py` verifies:
- `pending_mode` present in workbench_shell.cpp
- `pending_mode.reset()` present (consumed once)
- `force_tab_idx` present (SetSelected only on forced frame)
- `workbench_set_mode()` body uses `pending_mode`, not `active_mode` directly
- All five tab names present
- `DockingEnable` and `DockSpaceOverViewport` absent
- All binary smoke regressions pass

Manual visual validation not performed (no display available). Flicker is a
runtime behavior that cannot be tested headlessly; the source-level test
verifies the correct single-shot pattern is in place.

## 8. Known limitations

- The `pending_mode` pattern requires at least one rendered frame between
  `workbench_set_mode()` and the visible tab switch. In headless smoke paths
  this is not a concern (smokes don't need visible rendering). In interactive
  use this is imperceptible (< 16 ms at 60 fps).
- If `workbench_set_mode()` is called twice before a frame renders, the second
  call wins (last pending_mode set wins). This is acceptable; it matches how
  rapid external requests naturally resolve.
