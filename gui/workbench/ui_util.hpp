// ui_util.hpp — shared ImGui helpers for workbench panels (M5i, M6j5, M6j6).
#pragma once

#include <cstddef>
#include <string>
#include <vector>

#include "workbench/native_file_dialog.hpp"

struct ImVec4;

namespace mscal::gui::workbench {

ImVec4 status_text_color(const std::string& status);
void   draw_status_badge(const std::string& status);

// --- M6j5 mockup-driven layout helpers -------------------------------------

/// Page heading: large title line plus dimmed subtitle.
void draw_page_title(const char* title, const char* subtitle);

/// Card-style section container. Always pair with draw_section_card_end().
/// Renders a bordered, padded child that auto-sizes vertically.
void draw_section_card_begin(const char* id, const char* title);
void draw_section_card_end();

/// Primary (blue) action button. Returns true when clicked.
bool draw_primary_button(const char* label);

/// Horizontal workflow step indicator: "1 Data > 2 Config > ...".
/// completed[i] marks steps already satisfied.
void draw_stepper(const char* const* labels, const bool* completed, int count);

/// Aligned "label: value" row for status summaries.
void draw_key_value(const char* label, const char* value);

// --- M6j6 native path picker row --------------------------------------------

enum class PathPickerMode {
  OpenFile,      ///< Browse… opens a native open-file dialog.
  SaveFile,      ///< Browse… opens a native save-file dialog.
  SelectFolder,  ///< Browse… opens a native folder chooser.
};

struct PathPickerOptions {
  PathPickerMode                mode = PathPickerMode::OpenFile;
  std::vector<FileDialogFilter> filters;       ///< open/save dialog filters
  std::string                   default_path;  ///< "Use Default" value
  std::string                   default_name;  ///< save dialog file name
  bool show_use_default = false;               ///< show a "Use Default" button
  bool require_existing = false;               ///< inputs must already exist
};

/// One labeled path row:
///   Label
///   [ editable path input          ] [ Browse… ] [ Use Default ]
///   validation/status message
///
/// Manual typing always works; a leading "~"/"~/" is expanded to $HOME when
/// the edit is committed (so a literal "./~" directory can never be created
/// from this row). Browse… fills the field from a native dialog; cancelling
/// the dialog leaves the previous value unchanged. Dialog errors are shown
/// under the row and copied to error_message when non-null.
///
/// Returns true when the path buffer changed this frame.
bool draw_path_picker_row(const char* label,
                          char* path_buf,
                          std::size_t path_buf_size,
                          const PathPickerOptions& options,
                          std::string* error_message = nullptr);

/// Expand "~" and normalize a user-entered path against the current working
/// directory (lexically; the path does not need to exist). Returns an empty
/// string and sets error_message on failure (e.g. HOME unset). All GUI
/// output paths must pass through this before create_directories().
std::string normalized_picker_path(const char* path_input,
                                   std::string* error_message = nullptr);

/// Sanitize one path component: keep [A-Za-z0-9._-], replace the rest with
/// '_'; empty input becomes "mscal_gui_session".
std::string sanitize_session_component(const std::string& name);

/// Deterministic default output directory:
///   /tmp/mscal/<sanitized-session-name>/<leaf>
/// Session name comes from the workbench session state when available,
/// otherwise "mscal_gui_session". Never creates the directory.
std::string default_session_output_dir(const char* leaf);

}  // namespace mscal::gui::workbench
