// ui_util.hpp — shared ImGui helpers for workbench panels (M5i, M6j5).
#pragma once

#include <string>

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

}  // namespace mscal::gui::workbench
