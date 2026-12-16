#include "mscal/model/records.hpp"

namespace mscal::model {
namespace {

template <class E>
std::string enum_name(E e) {
  return Json(e).template get<std::string>();
}

}  // namespace

Outcome compute_outcome(const std::vector<CheckResult>& checks) {
  bool any_decisive = false;
  bool any_missing = false;
  for (const auto& c : checks) {
    if (c.check_class == CheckClass::Advisory) continue;
    if (c.check_class == CheckClass::Optional && !c.enabled) continue;
    any_decisive = true;
    if (c.status == CheckStatus::Failed) return Outcome::Failed;
    if (c.status != CheckStatus::Passed) any_missing = true;
  }
  if (!any_decisive) return Outcome::NotEvaluated;
  return any_missing ? Outcome::Inconclusive : Outcome::Passed;
}

bool is_information(const CheckResult& c) {
  return c.check_class == CheckClass::Advisory && c.comparator.empty() && c.threshold.is_null() &&
         c.status == CheckStatus::NotEvaluated;
}

std::string status_text(const CheckResult& c) { return is_information(c) ? "information" : to_string(c.status); }

std::string slot_key(const std::string& kind, const std::vector<std::string>& sensors) {
  std::string key = kind + ":";
  for (std::size_t i = 0; i < sensors.size(); ++i) {
    if (i) key += ",";
    key += sensors[i];
  }
  return key;
}

std::string to_string(RunStatus s) { return enum_name(s); }
std::string to_string(Outcome o) { return enum_name(o); }
std::string to_string(CheckStatus s) { return enum_name(s); }
std::string to_string(CheckClass c) { return enum_name(c); }
std::string to_string(ValidationMode m) { return enum_name(m); }
std::string to_string(SensorRole r) { return enum_name(r); }
std::string to_string(WorkspaceKind k) { return enum_name(k); }

bool parse_role(const std::string& s, SensorRole* out) {
  for (SensorRole r : {SensorRole::Camera, SensorRole::Imu, SensorRole::Lidar, SensorRole::Gnss}) {
    if (to_string(r) == s) {
      *out = r;
      return true;
    }
  }
  return false;
}

}  // namespace mscal::model
