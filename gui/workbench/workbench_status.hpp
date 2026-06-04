// workbench_status.hpp — status line updates from workbench panels (M5q).
#pragma once

namespace mscal::gui::workbench {

void workbench_register_set_status(void (*handler)(const char* message));

void workbench_set_status(const char* message);

}  // namespace mscal::gui::workbench
