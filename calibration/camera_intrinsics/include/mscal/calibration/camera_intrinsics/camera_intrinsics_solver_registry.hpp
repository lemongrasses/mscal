// CameraIntrinsicsSolverRegistry — explicit registration of intrinsics solvers (M4a).

#pragma once

#include <functional>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

#include "mscal/calibration/camera_intrinsics/camera_intrinsics_solver.hpp"
#include "mscal/core/expected.hpp"

namespace mscal::calibration::camera_intrinsics {

class CameraIntrinsicsSolverRegistry {
 public:
  using FactoryFn  = std::function<std::unique_ptr<ICameraIntrinsicsSolver>()>;
  using SupportsFn = std::function<bool(std::string_view)>;

  struct Entry {
    std::string name;
    FactoryFn   factory;
    SupportsFn  supports;
    std::string description;
  };

  CameraIntrinsicsSolverRegistry() = default;

  void register_solver(Entry entry);

  std::vector<std::string> supported_solvers() const;

  bool has_solver(const std::string& name) const noexcept;

  ::mscal::Expected<std::unique_ptr<ICameraIntrinsicsSolver>> resolve_solver(
      const std::string& name) const;

  ::mscal::Expected<std::unique_ptr<ICameraIntrinsicsSolver>> resolve_for_camera_model(
      std::string_view camera_model) const;

 private:
  std::vector<Entry> entries_;
};

}  // namespace mscal::calibration::camera_intrinsics
