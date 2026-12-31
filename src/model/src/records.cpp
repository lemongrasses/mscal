#include "mscal/model/records.hpp"

#include <algorithm>
#include <map>

namespace mscal::model {
namespace {

template <class E>
std::string enum_name(E e) {
  return Json(e).template get<std::string>();
}

// Every field of a board's description by its type, as targets::to_json writes them and from_json reads them.
const std::map<std::string, std::vector<std::string>>& board_fields() {
  static const std::map<std::string, std::vector<std::string>> fields{
      {"checkerboard", {"type", "rows", "cols", "square_size_m", "col_spacing_m", "row_spacing_m"}},
      {"checkerboard_set", {"type", "square_size_m", "min_corners"}},
      {"aprilgrid", {"type", "tag_rows", "tag_cols", "tag_size_m", "tag_spacing", "tag_family", "min_detected_tags", "subpix_window", "edge_margin_px",
                     "tag_border_bits", "upsample", "separate_corners", "decode_sharpening", "quad_sigma", "max_hamming", "print_decided"}}};
  return fields;
}

template <class T>
std::string version_of(const T& record) {
  const auto boards = boards_of(record);
  if (std::any_of(boards.begin(), boards.end(), board_needs_v3)) return T::kNewestSchema;
  return record.schema == T::kNewestSchema ? T::kSchema : record.schema;
}

}  // namespace

bool board_needs_v3(const Json& target) { return target.is_object() && (target.contains("col_spacing_m") || target.contains("row_spacing_m")); }

std::string unknown_board_field(const Json& target) {
  if (!target.is_object()) return {};
  const auto type = target.find("type");
  if (type == target.end() || !type->is_string()) return "type";
  const auto known = board_fields().find(type->get<std::string>());
  if (known == board_fields().end()) return "type " + type->get<std::string>();
  for (const auto& [key, value] : target.items()) {
    if (std::find(known->second.begin(), known->second.end(), key) == known->second.end()) return key;
  }
  return {};
}

std::vector<Json> boards_of(const Task& t) {
  if (t.settings.is_object() && t.settings.contains("target")) return {t.settings["target"]};
  return {};
}

std::vector<Json> boards_of(const Run& r) {
  std::vector<Json> out;
  if (r.settings.is_object() && r.settings.contains("target")) out.push_back(r.settings["target"]);
  if (r.selection.is_object() && r.selection.contains("resolved_target")) out.push_back(r.selection["resolved_target"]);
  return out;
}

std::string schema_for(const Task& t) { return version_of(t); }
std::string schema_for(const Run& r) { return version_of(r); }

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
