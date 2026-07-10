// native_file_dialog.hpp — native open/save/folder dialogs (M6j6).
//
// Thin wrapper around NFD-Extended (vcpkg port nativefiledialog-extended).
// When the build disables MSCAL_WITH_NATIVE_FILE_DIALOGS the same API is
// compiled as a stub: native_file_dialogs_available() returns false and every
// chooser reports a clear "not available in this build" error, so the GUI
// falls back to manual path entry.
//
// Dialogs are modal and blocking; they are only ever opened from a user
// Browse click inside the render loop, never during headless smoke runs
// (all --smoke-* paths exit before the render loop starts).

#pragma once

#include <span>
#include <string>

namespace mscal::gui::workbench {

/// One dialog filter, e.g. { "YAML", "yaml,yml" }.
/// extensions is a comma-separated list without dots or wildcards.
struct FileDialogFilter {
  std::string display_name;
  std::string extensions;
};

struct FileDialogResult {
  bool        accepted  = false;  ///< user picked a path
  bool        cancelled = false;  ///< user dismissed the dialog (not an error)
  std::string path;               ///< UTF-8 path when accepted
  std::string error;              ///< non-empty on dialog failure
};

/// True when this build has native dialog support compiled in and the
/// dialog backend initialized successfully.
bool native_file_dialogs_available();

/// Open-file dialog. default_path may be empty.
FileDialogResult choose_open_file(std::span<const FileDialogFilter> filters,
                                  const std::string& default_path);

/// Save-file dialog. default_name is the pre-filled file name.
FileDialogResult choose_save_file(std::span<const FileDialogFilter> filters,
                                  const std::string& default_path,
                                  const std::string& default_name);

/// Folder-selection dialog. default_path may be empty.
FileDialogResult choose_folder(const std::string& default_path);

/// Release dialog backend resources. Safe to call when never initialized.
/// Called once at application shutdown.
void shutdown_native_file_dialogs();

}  // namespace mscal::gui::workbench
