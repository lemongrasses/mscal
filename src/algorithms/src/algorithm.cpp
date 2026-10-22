#include "mscal/algorithms/algorithm.hpp"

#include <cmath>

#include "camera_imu/camera_imu.hpp"
#include "camera_intrinsics/camera_intrinsics.hpp"
#include "imu_noise/imu_noise.hpp"
#include "lidar_camera/lidar_camera.hpp"

namespace mscal::algorithms {

Json AlgorithmInfo::default_settings() const {
  Json j = Json::object();
  for (const auto& s : settings) j[s.key] = s.default_value;
  return j;
}

Registry& Registry::builtin() {
  static Registry* r = [] {
    auto* reg = new Registry();
    camera_intrinsics::register_builtin(*reg);
    imu_noise::register_builtin(*reg);
    camera_imu::register_builtin(*reg);
    lidar_camera::register_builtin(*reg);
    return reg;
  }();
  return *r;
}

void Registry::add(std::shared_ptr<Algorithm> a) { algorithms_.push_back(std::move(a)); }
void Registry::add(std::shared_ptr<Validator> v) { validators_.push_back(std::move(v)); }

std::shared_ptr<Algorithm> Registry::algorithm(const std::string& id) const {
  for (const auto& a : algorithms_) {
    if (a->info().id == id) return a;
  }
  return nullptr;
}

std::shared_ptr<Validator> Registry::validator(const std::string& id) const {
  for (const auto& v : validators_) {
    if (v->id() == id) return v;
  }
  return nullptr;
}

std::vector<std::shared_ptr<Algorithm>> Registry::algorithms() const { return algorithms_; }

std::vector<std::shared_ptr<Algorithm>> Registry::algorithms_for(const std::string& kind) const {
  std::vector<std::shared_ptr<Algorithm>> out;
  for (const auto& a : algorithms_) {
    if (a->info().kind == kind) out.push_back(a);
  }
  return out;
}

model::CheckResult numeric_check(const CheckSpec& spec, const Json& thresholds, double value,
                                 bool enabled) {
  model::CheckResult r;
  r.id = spec.id;
  r.title = spec.title;
  r.check_class = spec.check_class;
  r.enabled = enabled;
  r.comparator = spec.comparator;
  r.unit = spec.unit;
  const Json thr = (spec.threshold_adjustable && thresholds.contains(spec.id)) ? thresholds.at(spec.id)
                                                                               : spec.default_threshold;
  r.threshold = thr;
  if (!std::isfinite(value)) {
    r.status = model::CheckStatus::Failed;
    r.reason = "value is not finite";
    return r;
  }
  r.value = value;
  const double t = thr.get<double>();
  bool pass = true;
  if (spec.comparator == "<=") pass = value <= t;
  else if (spec.comparator == ">=") pass = value >= t;
  r.status = pass ? model::CheckStatus::Passed : model::CheckStatus::Failed;
  if (!pass) r.reason = "value " + std::to_string(value) + " violates " + spec.comparator + " " + std::to_string(t);
  return r;
}

model::CheckResult skipped_check(const CheckSpec& spec, const std::string& reason, bool enabled) {
  model::CheckResult r;
  r.id = spec.id;
  r.title = spec.title;
  r.check_class = spec.check_class;
  r.enabled = enabled;
  r.comparator = spec.comparator;
  r.unit = spec.unit;
  r.threshold = spec.default_threshold;
  r.status = model::CheckStatus::Skipped;
  r.reason = reason;
  return r;
}

const CheckSpec* find_check(const AlgorithmInfo& info, const std::string& id) {
  for (const auto& c : info.checks) {
    if (c.id == id) return &c;
  }
  return nullptr;
}

}  // namespace mscal::algorithms
