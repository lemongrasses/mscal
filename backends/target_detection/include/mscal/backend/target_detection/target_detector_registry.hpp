// TargetDetectorRegistry — runtime registry of target detector backends.
//
// Registration is explicit (no static auto-registration). The CLI and tests
// register the detectors they need. No production detector is registered by
// default in this library.

#pragma once

#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "mscal/backend/target_detection/target_detector.hpp"
#include "mscal/core/expected.hpp"
#include "mscal/targets/target_type.hpp"

namespace mscal::backend::target_detection {

class TargetDetectorRegistry {
 public:
  using FactoryFn  = std::function<std::unique_ptr<ITargetDetector>()>;
  using SupportsFn = std::function<bool(TargetType)>;

  struct Entry {
    std::string name;
    FactoryFn   factory;
    SupportsFn  supports;
    std::string description;
  };

  TargetDetectorRegistry() = default;

  void register_detector(Entry entry);

  std::vector<std::string> supported_detectors() const;

  bool has_detector(const std::string& name) const noexcept;

  ::mscal::Expected<std::unique_ptr<ITargetDetector>> resolve_detector(
      const std::string& name) const;

  ::mscal::Expected<std::unique_ptr<ITargetDetector>> resolve_for_target(
      TargetType target_type) const;

 private:
  std::vector<Entry> entries_;
};

}  // namespace mscal::backend::target_detection
