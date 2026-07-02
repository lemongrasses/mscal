// ui_util.cpp — shared ImGui helpers for workbench panels (M5i, M6j5).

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

void draw_stepper(const char* const* labels, const bool* completed, int count) {
  const ImVec4 done_col{0.30f, 0.85f, 0.45f, 1.0f};
  const ImVec4 todo_col{0.60f, 0.62f, 0.66f, 1.0f};
  for (int i = 0; i < count; ++i) {
    if (i > 0) {
      ImGui::SameLine();
      ImGui::TextDisabled(">");
      ImGui::SameLine();
    }
    const bool done = completed != nullptr && completed[i];
    ImGui::PushStyleColor(ImGuiCol_Text, done ? done_col : todo_col);
    ImGui::Text("%s %d %s", done ? "\xe2\x9c\x93" : "\xe2\x97\x8b", i + 1,
                labels[i]);
    ImGui::PopStyleColor();
  }
  ImGui::Spacing();
}

void draw_key_value(const char* label, const char* value) {
  ImGui::TextDisabled("%s:", label);
  ImGui::SameLine(0.0f, 6.0f);
  if (value != nullptr && value[0] != '\0') {
    ImGui::TextWrapped("%s", value);
  } else {
    ImGui::TextDisabled("(none)");
  }
}

}  // namespace mscal::gui::workbench
