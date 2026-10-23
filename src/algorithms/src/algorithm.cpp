#include "mscal/algorithms/algorithm.hpp"

#include <cmath>

#include "camera_imu/camera_imu.hpp"
#include "camera_intrinsics/camera_intrinsics.hpp"
#include "imu_noise/imu_noise.hpp"
#include "lidar_camera/lidar_camera.hpp"
#include "lidar_imu/lidar_imu.hpp"

namespace mscal::algorithms {

namespace {

Status check_rigid(const Json& T, const std::string& what) {
  try {
    double R[3][3];
    for (int r = 0; r < 3; ++r) {
      for (int c = 0; c < 3; ++c) R[r][c] = T.at("rotation").at(static_cast<std::size_t>(r)).at(static_cast<std::size_t>(c)).get<double>();
    }
    for (int r = 0; r < 3; ++r) (void)T.at("translation").at(static_cast<std::size_t>(r)).get<double>();
    for (int a = 0; a < 3; ++a) {  // orthonormal rows
      for (int b = 0; b < 3; ++b) {
        double d = 0;
        for (int k = 0; k < 3; ++k) d += R[a][k] * R[b][k];
        if (std::abs(d - (a == b ? 1.0 : 0.0)) > 1e-4) return make_error("params.values", what + ".rotation is not a rotation matrix");
      }
    }
    const double det = R[0][0] * (R[1][1] * R[2][2] - R[1][2] * R[2][1]) - R[0][1] * (R[1][0] * R[2][2] - R[1][2] * R[2][0]) +
                       R[0][2] * (R[1][0] * R[2][1] - R[1][1] * R[2][0]);
    if (det < 0) return make_error("params.values", what + ".rotation is a reflection (det -1), not a rotation (a left-handed frame?)");
  } catch (const std::exception& e) {
    return make_error("params.values", what + " needs rotation (3x3) and translation (3): " + e.what());
  }
  return ok_status();
}

}  // namespace

Status check_result_values(const std::string& kind, const Json& values) {
  if (kind == "camera_intrinsics") {
    auto c = camera_intrinsics::CameraModel::from_json(values);
    if (!c.ok()) return c.error();
    if (c.value().width <= 0 || c.value().height <= 0 || !(c.value().fx > 0) || !(c.value().fy > 0)) {
      return make_error("params.values", "camera intrinsics need a positive image size and focal length");
    }
    return ok_status();
  }
  if (kind == "camera_imu") return values.contains("T_cam_imu") ? check_rigid(values["T_cam_imu"], "T_cam_imu") : make_error("params.values", "missing T_cam_imu");
  if (kind == "lidar_camera") return values.contains("T_cam_lidar") ? check_rigid(values["T_cam_lidar"], "T_cam_lidar") : make_error("params.values", "missing T_cam_lidar");
  if (kind == "lidar_imu") return values.contains("T_lidar_imu") ? check_rigid(values["T_lidar_imu"], "T_lidar_imu") : make_error("params.values", "missing T_lidar_imu");
  if (kind == "imu_noise") {
    if (!values.contains("kalibr")) return make_error("params.values", "missing the noise densities and random walks (kalibr)");
    for (const char* key : {"accelerometer_noise_density", "accelerometer_random_walk", "gyroscope_noise_density", "gyroscope_random_walk"}) {
      if (!values["kalibr"].contains(key) || !values["kalibr"][key].is_number() || !(values["kalibr"][key].get<double>() > 0)) {
        return make_error("params.values", std::string(key) + " must be a positive number");
      }
    }
    return ok_status();
  }
  return make_error("params.kind", "external parameters of kind '" + kind + "' are not supported");
}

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
    lidar_imu::register_builtin(*reg);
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
