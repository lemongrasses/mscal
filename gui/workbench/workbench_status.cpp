// workbench_status.cpp — status line hook for panels (M5q).

#include "workbench/workbench_status.hpp"

namespace mscal::gui::workbench {
namespace {

void (*status_handler)(const char*) = nullptr;

}  // namespace

void workbench_register_set_status(void (*handler)(const char*)) {
  status_handler = handler;
}

void workbench_set_status(const char* message) {
  if (status_handler != nullptr && message != nullptr) {
    status_handler(message);
  }
}

}  // namespace mscal::gui::workbench
