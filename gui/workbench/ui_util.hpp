// ui_util.hpp — shared ImGui helpers for workbench panels (M5i).
#pragma once

#include <string>

struct ImVec4;

namespace mscal::gui::workbench {

ImVec4 status_text_color(const std::string& status);
void   draw_status_badge(const std::string& status);

}  // namespace mscal::gui::workbench
