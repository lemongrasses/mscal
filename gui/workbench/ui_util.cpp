// ui_util.cpp - shared ImGui helpers for workbench panels (M5i, M6j5, M6j6).

#include "workbench/ui_util.hpp"

#include "workbench/native_file_dialog.hpp"
#include "workbench/workbench_shell.hpp"

#include <mscal/io/path_utils.hpp>

#include <algorithm>
#include <cctype>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <system_error>
#include <unordered_map>

#include <unistd.h>

#include <imgui.h>

namespace mscal::gui::workbench {

ImVec4 status_text_color(const std::string& status) {
  if (status == "passed") {
    return ImVec4(0.25f, 0.82f, 0.38f, 1.0f);
  }
  if (status == "passed_with_warnings") {
    return ImVec4(0.92f, 0.78f, 0.22f, 1.0f);
  }
  if (status == "failed") {
    return ImVec4(0.92f, 0.32f, 0.32f, 1.0f);
  }
  return ImGui::GetStyle().Colors[ImGuiCol_Text];
}

// M6j7: pill badge - tinted background + readable text. Meaning never relies
// on color alone; the status word itself is always rendered.
void draw_badge(const char* text, const ImVec4& color) {
  const char* label = (text != nullptr && text[0] != '\0') ? text : "unknown";
  ImDrawList* dl    = ImGui::GetWindowDrawList();
  const ImVec2 pad(6.0f, 2.0f);
  const ImVec2 size = ImGui::CalcTextSize(label);
  const ImVec2 pos  = ImGui::GetCursorScreenPos();

  ImVec4 bg = color;
  bg.w      = 0.18f;
  dl->AddRectFilled(pos,
                    ImVec2(pos.x + size.x + 2.0f * pad.x,
                           pos.y + size.y + 2.0f * pad.y),
                    ImGui::GetColorU32(bg), 4.0f);
  dl->AddText(ImVec2(pos.x + pad.x, pos.y + pad.y),
              ImGui::GetColorU32(color), label);
  ImGui::Dummy(ImVec2(size.x + 2.0f * pad.x, size.y + 2.0f * pad.y));
}

void draw_status_badge(const std::string& status) {
  const char* label = status.empty() ? "unknown" : status.c_str();
  draw_badge(label, status_text_color(status));
}

// --- M6j5 mockup-driven layout helpers -------------------------------------

void draw_page_title(const char* title, const char* subtitle) {
  ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.95f, 0.96f, 0.98f, 1.0f));
  ImGui::SetWindowFontScale(1.35f);
  ImGui::TextUnformatted(title);
  ImGui::SetWindowFontScale(1.0f);
  ImGui::PopStyleColor();
  if (subtitle != nullptr && subtitle[0] != '\0') {
    ImGui::TextDisabled("%s", subtitle);
  }
  ImGui::Spacing();
}

void draw_section_card_begin(const char* id, const char* title) {
  ImGui::PushStyleVar(ImGuiStyleVar_ChildRounding, 6.0f);
  ImGui::PushStyleColor(ImGuiCol_ChildBg, ImVec4(0.14f, 0.15f, 0.18f, 1.0f));
  ImGui::BeginChild(id, ImVec2(0.0f, 0.0f),
                    ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY |
                        ImGuiChildFlags_AlwaysUseWindowPadding);
  if (title != nullptr && title[0] != '\0') {
    ImGui::SeparatorText(title);
  }
}

void draw_section_card_end() {
  ImGui::EndChild();
  ImGui::PopStyleColor();
  ImGui::PopStyleVar();
  ImGui::Spacing();
}

bool draw_primary_button(const char* label) {
  ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.16f, 0.42f, 0.83f, 1.0f));
  ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.22f, 0.50f, 0.92f, 1.0f));
  ImGui::PushStyleColor(ImGuiCol_ButtonActive, ImVec4(0.12f, 0.34f, 0.70f, 1.0f));
  ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1.0f, 1.0f, 1.0f, 1.0f));
  const bool clicked = ImGui::Button(label);
  ImGui::PopStyleColor(4);
  return clicked;
}

// M6j7: font-safe stepper - "[x] 1 Data > [ ] 2 Config ...". ASCII only (the
// default ImGui font has no check-mark/circle glyphs) and wraps to a new line
// instead of overflowing when the page is narrow.
void draw_stepper(const char* const* labels, const bool* completed, int count) {
  const ImVec4 done_col{0.30f, 0.85f, 0.45f, 1.0f};
  const ImVec4 todo_col{0.60f, 0.62f, 0.66f, 1.0f};
  char item[96];
  for (int i = 0; i < count; ++i) {
    const bool done = completed != nullptr && completed[i];
    std::snprintf(item, sizeof(item), "[%s] %d %s", done ? "x" : " ", i + 1,
                  labels[i]);
    if (i > 0) {
      // Keep "> item" on the same line only when it still fits.
      ImGui::SameLine();
      const float needed = ImGui::CalcTextSize("> ").x +
                           ImGui::CalcTextSize(item).x +
                           2.0f * ImGui::GetStyle().ItemSpacing.x;
      if (needed > ImGui::GetContentRegionAvail().x) {
        ImGui::NewLine();
      }
      ImGui::TextDisabled(">");
      ImGui::SameLine();
    }
    ImGui::PushStyleColor(ImGuiCol_Text, done ? done_col : todo_col);
    ImGui::TextUnformatted(item);
    ImGui::PopStyleColor();
  }
  ImGui::Spacing();
}

// M6j7: values start at a shared column so stacked key-value rows align;
// labels longer than the column simply push the value right.
void draw_key_value(const char* label, const char* value) {
  constexpr float kValueColumnX = 110.0f;
  ImGui::TextDisabled("%s:", label);
  ImGui::SameLine(kValueColumnX, 6.0f);
  if (value != nullptr && value[0] != '\0') {
    ImGui::TextWrapped("%s", value);
  } else {
    ImGui::TextDisabled("(none)");
  }
}

// --- M6j7 shared visual system ----------------------------------------------

bool use_narrow_layout(float min_width) {
  return ImGui::GetContentRegionAvail().x < min_width;
}

bool draw_action_button(const char* label, bool enabled,
                        const char* disabled_reason) {
  if (!enabled) {
    ImGui::BeginDisabled(true);
  }
  const bool clicked = ImGui::Button(label);
  if (!enabled) {
    ImGui::EndDisabled();
    if (disabled_reason != nullptr && disabled_reason[0] != '\0' &&
        ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) {
      ImGui::SetTooltip("%s", disabled_reason);
    }
    return false;
  }
  return clicked;
}

bool draw_primary_action_button(const char* label, bool enabled,
                                const char* disabled_reason) {
  ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.16f, 0.42f, 0.83f, 1.0f));
  ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.22f, 0.50f, 0.92f, 1.0f));
  ImGui::PushStyleColor(ImGuiCol_ButtonActive, ImVec4(0.12f, 0.34f, 0.70f, 1.0f));
  ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1.0f, 1.0f, 1.0f, 1.0f));
  const bool clicked = draw_action_button(label, enabled, disabled_reason);
  ImGui::PopStyleColor(4);
  return clicked;
}

void draw_value_ellipsized(const char* value) {
  if (value == nullptr || value[0] == '\0') {
    ImGui::TextDisabled("(none)");
    return;
  }
  const float avail = ImGui::GetContentRegionAvail().x;
  if (ImGui::CalcTextSize(value).x <= avail) {
    ImGui::TextUnformatted(value);
    return;
  }
  // Clip from the front - the tail of a long path is the informative part.
  std::string tail(value);
  while (tail.size() > 12 &&
         ImGui::CalcTextSize(("..." + tail).c_str()).x > avail) {
    tail.erase(0, 8);
  }
  ImGui::TextUnformatted(("..." + tail).c_str());
  if (ImGui::IsItemHovered()) {
    ImGui::SetTooltip("%s", value);
  }
}

float bounded_table_height(std::size_t row_count,
                           std::size_t max_visible_rows) {
  const ImGuiStyle& style = ImGui::GetStyle();
  const std::size_t visible_rows =
      row_count < max_visible_rows ? row_count : max_visible_rows;
  const float row_height =
      ImGui::GetTextLineHeightWithSpacing() + 2.0f * style.CellPadding.y;
  // +1 header row; scrollbar margin keeps the last row fully visible when a
  // horizontal scrollbar appears.
  return row_height * (static_cast<float>(visible_rows) + 1.0f) +
         style.ScrollbarSize + 4.0f;
}

// --- M6j6 native path picker row --------------------------------------------

namespace {

enum class PathStatusLevel { Neutral, Ok, Warn, Error };

struct PathStatus {
  std::string     text;
  PathStatusLevel level = PathStatusLevel::Neutral;
};

// Per-row sticky state: last validated path (validation cache) and the last
// dialog error, keyed by the row's ImGui ID.
struct PathRowState {
  std::string validated_path;
  PathStatus  status;
  bool        has_status = false;
  std::string dialog_error;
};

std::unordered_map<ImGuiID, PathRowState>& row_states() {
  static std::unordered_map<ImGuiID, PathRowState> s;
  return s;
}

// True when the file extension matches one of the dialog filters
// (comma-separated extension lists, e.g. "yaml,yml"). No filters -> true.
bool extension_matches_filters(const std::filesystem::path& p,
                               const std::vector<FileDialogFilter>& filters) {
  if (filters.empty()) return true;
  std::string ext = p.extension().string();
  if (!ext.empty() && ext.front() == '.') ext.erase(ext.begin());
  std::transform(ext.begin(), ext.end(), ext.begin(),
                 [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  for (const auto& f : filters) {
    std::size_t start = 0;
    while (start <= f.extensions.size()) {
      const std::size_t comma = f.extensions.find(',', start);
      const std::string one   = f.extensions.substr(
          start, comma == std::string::npos ? std::string::npos : comma - start);
      if (one == ext) return true;
      if (comma == std::string::npos) break;
      start = comma + 1;
    }
  }
  return false;
}

// Nearest existing ancestor of a not-yet-existing path.
std::filesystem::path nearest_existing_ancestor(std::filesystem::path p) {
  std::error_code ec;
  while (!p.empty() && !std::filesystem::exists(p, ec)) {
    const std::filesystem::path parent = p.parent_path();
    if (parent == p) break;
    p = parent;
  }
  return p;
}

bool ancestor_writable(const std::filesystem::path& p) {
  const std::filesystem::path anc = nearest_existing_ancestor(p);
  if (anc.empty()) return false;
  return ::access(anc.c_str(), W_OK) == 0;
}

std::string filter_extension_summary(
    const std::vector<FileDialogFilter>& filters) {
  std::string out;
  for (const auto& f : filters) {
    if (!out.empty()) out += ", ";
    out += f.extensions;
  }
  return out;
}

PathStatus compute_path_status(const char* path_buf,
                               const PathPickerOptions& options) {
  PathStatus st;

  if (path_buf[0] == '\0') {
    if (options.require_existing) {
      st.text  = "Missing - enter or browse a path";
      st.level = PathStatusLevel::Warn;
    } else {
      st.text  = "Ready";
      st.level = PathStatusLevel::Neutral;
    }
    return st;
  }

  std::string norm_error;
  const std::string norm = normalized_picker_path(path_buf, &norm_error);
  if (!norm_error.empty()) {
    st.text  = "Error: " + norm_error;
    st.level = PathStatusLevel::Error;
    return st;
  }

  const std::filesystem::path p(norm);
  std::error_code ec;
  const bool exists    = std::filesystem::exists(p, ec);
  if (ec && ec != std::errc::no_such_file_or_directory) {
    st.text  = "Permission error - " + ec.message();
    st.level = PathStatusLevel::Error;
    return st;
  }
  const bool is_dir    = exists && std::filesystem::is_directory(p, ec);
  const bool is_file   = exists && std::filesystem::is_regular_file(p, ec);

  switch (options.mode) {
    case PathPickerMode::OpenFile:
      if (is_file) {
        if (extension_matches_filters(p, options.filters)) {
          st.text  = "File found";
          st.level = PathStatusLevel::Ok;
        } else {
          st.text  = "Wrong file type - expected: " +
                     filter_extension_summary(options.filters);
          st.level = PathStatusLevel::Warn;
        }
      } else if (is_dir) {
        st.text  = "Wrong file type - path is a folder";
        st.level = PathStatusLevel::Warn;
      } else {
        st.text  = "Missing - file not found";
        st.level = PathStatusLevel::Warn;
      }
      break;

    case PathPickerMode::SaveFile:
      if (is_file) {
        st.text  = "File found - will overwrite";
        st.level = PathStatusLevel::Ok;
      } else if (is_dir) {
        st.text  = "Wrong file type - path is a folder";
        st.level = PathStatusLevel::Warn;
      } else if (ancestor_writable(p)) {
        st.text  = "Will be created";
        st.level = PathStatusLevel::Ok;
      } else {
        st.text  = "Permission error - cannot write here";
        st.level = PathStatusLevel::Error;
      }
      break;

    case PathPickerMode::SelectFolder:
      if (is_dir) {
        st.text  = "Folder found";
        st.level = PathStatusLevel::Ok;
      } else if (exists) {
        st.text  = "Wrong file type - path is a file";
        st.level = PathStatusLevel::Warn;
      } else if (options.require_existing) {
        st.text  = "Missing - folder not found";
        st.level = PathStatusLevel::Warn;
      } else if (ancestor_writable(p)) {
        st.text  = "Will be created";
        st.level = PathStatusLevel::Ok;
      } else {
        st.text  = "Permission error - cannot create here";
        st.level = PathStatusLevel::Error;
      }
      break;
  }
  return st;
}

void draw_path_status_text(const PathStatus& st) {
  switch (st.level) {
    case PathStatusLevel::Ok:
      ImGui::TextColored(ImVec4(0.40f, 1.00f, 0.50f, 1.0f), "%s",
                         st.text.c_str());
      break;
    case PathStatusLevel::Warn:
      ImGui::TextColored(ImVec4(1.00f, 0.70f, 0.30f, 1.0f), "%s",
                         st.text.c_str());
      break;
    case PathStatusLevel::Error:
      ImGui::TextColored(ImVec4(1.00f, 0.45f, 0.45f, 1.0f), "%s",
                         st.text.c_str());
      break;
    case PathStatusLevel::Neutral:
      ImGui::TextDisabled("%s", st.text.c_str());
      break;
  }
}

void copy_into_buf(char* buf, std::size_t buf_size, const std::string& value) {
  std::snprintf(buf, buf_size, "%s", value.c_str());
}

// Run the native dialog for the row's mode. Returns true when the buffer
// changed (accepted); cancellation leaves the buffer untouched.
bool run_browse_dialog(char* path_buf, std::size_t path_buf_size,
                       const PathPickerOptions& options,
                       PathRowState& row) {
  const std::string current = path_buf;
  const std::string start   =
      !current.empty() ? current : options.default_path;

  FileDialogResult res;
  switch (options.mode) {
    case PathPickerMode::OpenFile:
      res = choose_open_file(options.filters, start);
      break;
    case PathPickerMode::SaveFile:
      res = choose_save_file(options.filters, start, options.default_name);
      break;
    case PathPickerMode::SelectFolder:
      res = choose_folder(start);
      break;
  }

  row.dialog_error.clear();
  if (res.accepted) {
    copy_into_buf(path_buf, path_buf_size, res.path);
    return true;
  }
  if (!res.cancelled && !res.error.empty()) {
    row.dialog_error = res.error;
  }
  return false;
}

}  // namespace

bool draw_path_picker_row(const char* label,
                          char* path_buf,
                          std::size_t path_buf_size,
                          const PathPickerOptions& options,
                          std::string* error_message) {
  ImGui::PushID(label);
  const ImGuiID row_id = ImGui::GetID("##picker_row");
  PathRowState& row    = row_states()[row_id];

  bool changed = false;

  // A "##" label prefix is used only as the row's ID (no visible caption).
  if (label != nullptr && label[0] != '\0' &&
      !(label[0] == '#' && label[1] == '#')) {
    ImGui::TextUnformatted(label);
  }

  // Bounded button widths; the input takes the remaining row width.
  const ImGuiStyle& style   = ImGui::GetStyle();
  const float browse_w      =
      ImGui::CalcTextSize("Browse...").x + 2.0f * style.FramePadding.x;
  const float use_default_w =
      options.show_use_default
          ? ImGui::CalcTextSize("Use Default").x + 2.0f * style.FramePadding.x
          : 0.0f;
  float input_w = ImGui::GetContentRegionAvail().x - browse_w -
                  style.ItemSpacing.x;
  if (options.show_use_default) {
    input_w -= use_default_w + style.ItemSpacing.x;
  }
  input_w = std::max(input_w, 80.0f);

  ImGui::SetNextItemWidth(input_w);
  if (ImGui::InputText("##path", path_buf,
                       static_cast<int>(path_buf_size))) {
    changed = true;
  }
  // Expand a committed leading "~"/"~/" in place so the user sees the real
  // path and no literal "./~" directory can be created later.
  if (ImGui::IsItemDeactivatedAfterEdit()) {
    const std::string typed = path_buf;
    if (typed == "~" || typed.rfind("~/", 0) == 0) {
      std::string expand_error;
      const std::filesystem::path expanded =
          mscal::io::expand_user_path(typed, &expand_error);
      if (expand_error.empty() && !expanded.empty()) {
        copy_into_buf(path_buf, path_buf_size, expanded.string());
        changed = true;
      } else if (!expand_error.empty()) {
        row.dialog_error = expand_error;
      }
    }
  }

  ImGui::SameLine();
  const bool dialogs_ok = native_file_dialogs_available();
  if (!dialogs_ok) {
    ImGui::BeginDisabled(true);
  }
  if (ImGui::Button("Browse...")) {
    if (run_browse_dialog(path_buf, path_buf_size, options, row)) {
      changed = true;
    }
  }
  if (!dialogs_ok) {
    ImGui::EndDisabled();
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) {
      ImGui::SetTooltip(
          "Native file dialogs are not available in this build.\n"
          "Type or paste the path manually.");
    }
  }

  if (options.show_use_default) {
    ImGui::SameLine();
    if (ImGui::Button("Use Default")) {
      copy_into_buf(path_buf, path_buf_size, options.default_path);
      row.dialog_error.clear();
      changed = true;
    }
    if (ImGui::IsItemHovered()) {
      ImGui::SetTooltip("%s", options.default_path.c_str());
    }
  }

  // Validation/status line. Re-validate only when the path changed to avoid
  // filesystem calls every frame.
  const std::string current = path_buf;
  if (!row.has_status || row.validated_path != current || changed) {
    row.status         = compute_path_status(path_buf, options);
    row.validated_path = current;
    row.has_status     = true;
  }
  draw_path_status_text(row.status);
  if (!row.dialog_error.empty()) {
    ImGui::TextColored(ImVec4(1.00f, 0.45f, 0.45f, 1.0f),
                       "Dialog error: %s", row.dialog_error.c_str());
  }
  if (error_message != nullptr) {
    *error_message = row.dialog_error;
  }

  ImGui::PopID();
  return changed;
}

std::string normalized_picker_path(const char* path_input,
                                   std::string* error_message) {
  if (error_message != nullptr) error_message->clear();
  const std::string input = path_input != nullptr ? path_input : "";
  if (input.empty()) {
    if (error_message != nullptr) *error_message = "path is empty";
    return "";
  }
  std::error_code ec;
  const std::filesystem::path base = std::filesystem::current_path(ec);
  const std::filesystem::path norm = mscal::io::normalize_user_path(
      input, ec ? std::filesystem::path() : base, error_message);
  return norm.string();
}

std::string sanitize_session_component(const std::string& name) {
  std::string out;
  out.reserve(name.size());
  for (const char c : name) {
    const bool ok = (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') ||
                    (c >= '0' && c <= '9') || c == '.' || c == '_' ||
                    c == '-';
    out += ok ? c : '_';
  }
  // A component of only dots would collapse to "."/".." path steps.
  if (out.empty() || out.find_first_not_of('.') == std::string::npos) {
    return "mscal_gui_session";
  }
  return out;
}

std::string default_session_output_dir(const char* leaf) {
  const char* session = workbench_session_name();
  const std::string component =
      sanitize_session_component(session != nullptr ? session : "");
  std::string out = "/tmp/mscal/" + component;
  if (leaf != nullptr && leaf[0] != '\0') {
    out += "/";
    out += leaf;
  }
  return out;
}

}  // namespace mscal::gui::workbench
