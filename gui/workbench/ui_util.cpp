// ui_util.cpp — shared ImGui helpers for workbench panels (M5i).

#include "workbench/ui_util.hpp"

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

void draw_status_badge(const std::string& status) {
  const char* label = status.empty() ? "unknown" : status.c_str();
  ImGui::PushStyleColor(ImGuiCol_Text, status_text_color(status));
  ImGui::TextUnformatted(label);
  ImGui::PopStyleColor();
}

}  // namespace mscal::gui::workbench
