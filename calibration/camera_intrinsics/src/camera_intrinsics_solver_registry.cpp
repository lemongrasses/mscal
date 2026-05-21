#include "mscal/calibration/camera_intrinsics/camera_intrinsics_solver_registry.hpp"

#include <cctype>
#include <memory>
#include <string>
#include <utility>

#include "mscal/core/error_codes.hpp"
#include "mscal/core/status.hpp"

namespace mscal::calibration::camera_intrinsics {
namespace {

std::string to_lower(std::string s) {
  for (auto& c : s) {
    c = static_cast<char>(
        std::tolower(static_cast<unsigned char>(c)));
  }
  return s;
}

std::string format_supported_list(const std::vector<std::string>& names) {
  std::string out;
  for (std::size_t i = 0; i < names.size(); ++i) {
    if (i) out += ", ";
    out += names[i];
  }
  return out;
}

}  // namespace

void CameraIntrinsicsSolverRegistry::register_solver(Entry entry) {
  entry.name = to_lower(entry.name);
  for (auto it = entries_.begin(); it != entries_.end(); ++it) {
    if (it->name == entry.name) {
      *it = std::move(entry);
      return;
    }
  }
  entries_.push_back(std::move(entry));
}

std::vector<std::string> CameraIntrinsicsSolverRegistry::supported_solvers() const {
  std::vector<std::string> out;
  out.reserve(entries_.size());
  for (const auto& e : entries_) out.push_back(e.name);
  return out;
}

bool CameraIntrinsicsSolverRegistry::has_solver(
    const std::string& name) const noexcept {
  const std::string lc = to_lower(name);
  for (const auto& e : entries_) {
    if (e.name == lc) return true;
  }
  return false;
}

::mscal::Expected<std::unique_ptr<ICameraIntrinsicsSolver>>
CameraIntrinsicsSolverRegistry::resolve_solver(const std::string& name) const {
  using ::mscal::ErrorCode;
  using ::mscal::Status;

  const std::string requested = to_lower(name);
  for (const auto& e : entries_) {
    if (e.name == requested) return e.factory();
  }

  std::string msg = "unsupported camera intrinsics solver '" + name +
                    "'. Supported solvers: " +
                    format_supported_list(supported_solvers()) + ".";
  return Status::fail(ErrorCode::InvalidArgument, std::move(msg));
}

::mscal::Expected<std::unique_ptr<ICameraIntrinsicsSolver>>
CameraIntrinsicsSolverRegistry::resolve_for_camera_model(
    std::string_view camera_model) const {
  using ::mscal::ErrorCode;
  using ::mscal::Status;

  const std::string model = to_lower(std::string{camera_model});
  for (const auto& e : entries_) {
    if (e.supports && e.supports(model)) return e.factory();
  }

  std::string msg = "no camera intrinsics solver registered for camera model '" +
                    std::string{camera_model} + "'. Registered solvers: " +
                    format_supported_list(supported_solvers()) + ".";
  return Status::fail(ErrorCode::InvalidArgument, std::move(msg));
}

}  // namespace mscal::calibration::camera_intrinsics
