// workbench_shell.hpp — native mscal workbench frame (M5f skeleton).
#pragma once

struct GLFWwindow;

namespace mscal::gui::workbench {

/// Draw one ImGui frame (menu, panels, status). Call between NewFrame and Render.
void render_frame();

/// Initialize workbench state once after ImGui context creation.
void initialize();

}  // namespace mscal::gui::workbench
