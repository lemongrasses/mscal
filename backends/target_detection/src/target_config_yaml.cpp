#include "mscal/backend/target_detection/target_config_yaml.hpp"

#include <yaml-cpp/yaml.h>

#include <filesystem>
#include <string>

#include "mscal/core/error_codes.hpp"
#include "mscal/core/status.hpp"

namespace mscal::backend::target_detection {
namespace {

using ::mscal::ErrorCode;
using ::mscal::Status;

// Returns the first present key from the candidate list, or a null node.
YAML::Node first_of(const YAML::Node& root,
                    std::initializer_list<const char*> keys) {
  for (const char* k : keys) {
    if (root[k]) return root[k];
  }
  return YAML::Node{};  // null
}

Status require_int(const YAML::Node& node, const char* field, int* out) {
  if (!node || !node.IsScalar()) {
    return Status::fail(ErrorCode::TargetConfigInvalid,
                        std::string{"target-config: missing or non-scalar '"} +
                            field + "'");
  }
  try {
    *out = node.as<int>();
  } catch (const std::exception& e) {
    return Status::fail(ErrorCode::ParseError,
                        std::string{"target-config: '"} + field +
                            "' is not an integer: " + e.what());
  }
  return {};
}

Status require_double(const YAML::Node& node, const char* field, double* out) {
  if (!node || !node.IsScalar()) {
    return Status::fail(ErrorCode::TargetConfigInvalid,
                        std::string{"target-config: missing or non-scalar '"} +
                            field + "'");
  }
  try {
    *out = node.as<double>();
  } catch (const std::exception& e) {
    return Status::fail(ErrorCode::ParseError,
                        std::string{"target-config: '"} + field +
                            "' is not a number: " + e.what());
  }
  return {};
}

Expected<TargetConfig> parse_aprilgrid(const YAML::Node& root) {
  AprilGridConfig cfg;

  if (auto s = require_int(first_of(root, {"tagRows", "tag_rows"}), "tagRows",
                           &cfg.tag_rows);
      !s.ok()) {
    return s;
  }
  if (auto s = require_int(first_of(root, {"tagCols", "tag_cols"}), "tagCols",
                           &cfg.tag_cols);
      !s.ok()) {
    return s;
  }
  if (auto s = require_double(first_of(root, {"tagSize", "tag_size", "tagSize_m"}),
                              "tagSize", &cfg.tag_size_m);
      !s.ok()) {
    return s;
  }
  if (auto s = require_double(first_of(root, {"tagSpacing", "tag_spacing"}),
                              "tagSpacing", &cfg.tag_spacing);
      !s.ok()) {
    return s;
  }

  // Tag family is optional; default to tag36h11 when absent or blank.
  cfg.tag_family = kDefaultAprilGridFamily;
  if (YAML::Node fam = first_of(root, {"tagFamily", "tag_family", "family"});
      fam && fam.IsScalar()) {
    const std::string value = fam.as<std::string>();
    if (!value.empty()) cfg.tag_family = value;
  }

  if (auto v = cfg.validate(); !v.ok()) {
    return v;
  }
  return TargetConfig{cfg};
}

}  // namespace

Expected<TargetConfig> load_target_config_from_file(const std::string& path) {
  std::error_code ec;
  if (!std::filesystem::exists(path, ec) || ec) {
    return Status::fail(ErrorCode::IoError,
                        "target-config: file not found: " + path);
  }
  if (std::filesystem::is_directory(path, ec)) {
    return Status::fail(ErrorCode::IoError,
                        "target-config: path is a directory: " + path);
  }

  YAML::Node root;
  try {
    root = YAML::LoadFile(path);
  } catch (const std::exception& e) {
    return Status::fail(ErrorCode::ParseError,
                        "target-config: invalid YAML in '" + path +
                            "': " + e.what());
  }

  if (!root || !root.IsMap()) {
    return Status::fail(ErrorCode::ParseError,
                        "target-config: root must be a YAML mapping: " + path);
  }

  // Kalibr uses target_type for aprilgrid and targetType for checkerboard.
  YAML::Node type_node = first_of(root, {"target_type", "targetType"});
  if (!type_node || !type_node.IsScalar()) {
    return Status::fail(ErrorCode::TargetConfigInvalid,
                        "target-config: missing 'target_type': " + path);
  }
  const std::string target_type = type_node.as<std::string>();

  if (target_type == "aprilgrid") {
    return parse_aprilgrid(root);
  }
  if (target_type == "checkerboard") {
    return Status::fail(
        ErrorCode::TargetTypeUnsupported,
        "target-config: checkerboard target-config parsing is not implemented "
        "(use manual --checkerboard-* flags): " +
            path);
  }
  return Status::fail(ErrorCode::TargetTypeUnsupported,
                      "target-config: unsupported target_type '" + target_type +
                          "' (supported: aprilgrid): " + path);
}

}  // namespace mscal::backend::target_detection
