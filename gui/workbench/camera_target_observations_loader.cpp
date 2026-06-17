// camera_target_observations_loader.cpp — GUI target_observations.yaml (M5n).

#include "workbench/camera_target_observations_loader.hpp"

#include <cmath>
#include <set>

#include <yaml-cpp/yaml.h>

namespace mscal::gui::workbench {
namespace {

constexpr const char* kExpectedSchema = "mscal.target_observations.v1";

std::string yaml_string(const YAML::Node& n, const char* key) {
  const YAML::Node v = n[key];
  if (!v || !v.IsScalar()) {
    return {};
  }
  return v.as<std::string>();
}

std::optional<double> yaml_double(const YAML::Node& n, const char* key) {
  const YAML::Node v = n[key];
  if (!v || !v.IsScalar()) {
    return std::nullopt;
  }
  try {
    const double d = v.as<double>();
    if (!std::isfinite(d)) {
      return std::nullopt;
    }
    return d;
  } catch (const YAML::Exception&) {
    return std::nullopt;
  }
}

std::optional<std::size_t> yaml_size(const YAML::Node& n, const char* key) {
  const auto d = yaml_double(n, key);
  if (!d || *d < 0.0) {
    return std::nullopt;
  }
  return static_cast<std::size_t>(*d);
}

std::optional<int64_t> yaml_int64(const YAML::Node& n, const char* key) {
  const YAML::Node v = n[key];
  if (!v || !v.IsScalar()) {
    return std::nullopt;
  }
  try {
    return v.as<int64_t>();
  } catch (const YAML::Exception&) {
    return std::nullopt;
  }
}

std::optional<bool> yaml_bool(const YAML::Node& n, const char* key) {
  const YAML::Node v = n[key];
  if (!v || !v.IsScalar()) {
    return std::nullopt;
  }
  try {
    return v.as<bool>();
  } catch (const YAML::Exception&) {
    return std::nullopt;
  }
}

std::optional<int> yaml_int(const YAML::Node& n, const char* key) {
  const auto d = yaml_double(n, key);
  if (!d) {
    return std::nullopt;
  }
  return static_cast<int>(*d);
}

bool parse_corner(const YAML::Node& node, CameraCornerObservation* out,
                  std::vector<std::string>* warnings) {
  if (!node || !node.IsMap()) {
    return false;
  }
  if (const auto v = yaml_int(node, "id")) {
    out->id = *v;
  }
  if (const auto v = yaml_int(node, "row")) {
    out->row = *v;
  }
  if (const auto v = yaml_int(node, "col")) {
    out->col = *v;
  }
  if (const auto x = yaml_double(node, "image_x")) {
    out->image_x = *x;
  } else {
    warnings->push_back("corner missing finite image_x");
    return false;
  }
  if (const auto y = yaml_double(node, "image_y")) {
    out->image_y = *y;
  } else {
    warnings->push_back("corner missing finite image_y");
    return false;
  }
  if (const auto v = yaml_double(node, "object_x")) {
    out->object_x = *v;
  }
  if (const auto v = yaml_double(node, "object_y")) {
    out->object_y = *v;
  }
  if (const auto v = yaml_double(node, "object_z")) {
    out->object_z = *v;
  }
  return true;
}

bool parse_observation(const YAML::Node& entry, std::size_t seq_index,
                       CameraObservationFrame* frame,
                       CameraTargetObservations* doc) {
  if (!entry || !entry.IsMap()) {
    doc->errors.push_back("observations[" + std::to_string(seq_index) +
                          "]: not a map");
    return false;
  }

  if (const auto v = yaml_size(entry, "frame_index")) {
    frame->frame_index = *v;
  } else {
    frame->frame_index = seq_index;
  }
  frame->frame_path = yaml_string(entry, "frame_path");
  frame->timestamp_ns = yaml_int64(entry, "timestamp_ns");
  frame->target_type  = yaml_string(entry, "target_type");
  if (const auto ok = yaml_bool(entry, "success")) {
    frame->success     = *ok;
    frame->has_success = true;
    if (!*ok) {
      doc->warnings.push_back("observations[" + std::to_string(seq_index) +
                              "]: success=false skipped");
      return false;
    }
  }
  if (const auto cc = yaml_size(entry, "corner_count")) {
    frame->corner_count     = *cc;
    frame->has_corner_count = true;
  }

  const YAML::Node corners = entry["corners"];
  if (!corners || !corners.IsSequence()) {
    doc->errors.push_back("observations[" + std::to_string(seq_index) +
                          "]: missing corners sequence");
    return false;
  }

  std::set<int> seen_ids;
  for (std::size_t ci = 0; ci < corners.size(); ++ci) {
    CameraCornerObservation corner;
    if (!parse_corner(corners[static_cast<int>(ci)], &corner, &doc->warnings)) {
      doc->warnings.push_back("observations[" + std::to_string(seq_index) +
                              "] corner[" + std::to_string(ci) + "]: invalid");
      continue;
    }
    if (!seen_ids.insert(corner.id).second) {
      doc->errors.push_back("observations[" + std::to_string(seq_index) +
                            "]: duplicate corner id " +
                            std::to_string(corner.id));
    }
    frame->corners.push_back(corner);
  }

  if (frame->has_corner_count && frame->corner_count != frame->corners.size()) {
    doc->warnings.push_back(
        "observations[" + std::to_string(seq_index) +
        "]: corner_count mismatch (yaml=" +
        std::to_string(frame->corner_count) + ", parsed=" +
        std::to_string(frame->corners.size()) + ")");
  }

  return !frame->corners.empty();
}

}  // namespace

CameraTargetObservations load_camera_target_observations(
    const std::filesystem::path& path) {
  CameraTargetObservations doc;
  doc.source_path = path;

  if (!std::filesystem::exists(path)) {
    doc.errors.push_back("file does not exist: " + path.string());
    return doc;
  }
  if (!std::filesystem::is_regular_file(path)) {
    doc.errors.push_back("not a regular file: " + path.string());
    return doc;
  }

  YAML::Node root;
  try {
    root = YAML::LoadFile(path.string());
  } catch (const YAML::Exception& ex) {
    doc.errors.push_back(std::string("YAML parse error: ") + ex.what());
    return doc;
  }

  doc.schema = yaml_string(root, "schema");
  if (doc.schema != kExpectedSchema) {
    doc.errors.push_back("unexpected schema: " +
                         (doc.schema.empty() ? "(missing)" : doc.schema) +
                         "; expected " + kExpectedSchema);
    return doc;
  }

  doc.sensor_id     = yaml_string(root, "sensor_id");
  doc.detector_name = yaml_string(root, "detector_name");
  doc.target_type   = yaml_string(root, "target_type");

  if (doc.target_type == "aprilgrid") {
    const YAML::Node cfg = root["target_config"];
    if (cfg && cfg.IsMap()) {
      const auto rows = yaml_int(cfg, "aprilgrid_tag_rows");
      const auto cols = yaml_int(cfg, "aprilgrid_tag_cols");
      if (rows && cols && *rows > 0 && *cols > 0) {
        doc.aprilgrid_label_config = AprilGridLabelConfig{*rows, *cols};
      }
    }
  }

  if (const auto v = yaml_size(root, "frame_count")) {
    doc.frame_count = *v;
  }
  if (const auto v = yaml_size(root, "successful_frame_count")) {
    doc.successful_frame_count = *v;
  }
  if (const auto v = yaml_size(root, "failed_frame_count")) {
    doc.failed_frame_count = *v;
  }

  const YAML::Node observations = root["observations"];
  if (!observations || !observations.IsSequence()) {
    doc.errors.push_back("missing observations sequence");
    return doc;
  }

  doc.frames.reserve(observations.size());
  for (std::size_t i = 0; i < observations.size(); ++i) {
    CameraObservationFrame frame;
    if (parse_observation(observations[static_cast<int>(i)], i, &frame, &doc)) {
      doc.frames.push_back(std::move(frame));
    }
  }

  doc.observation_count = doc.frames.size();
  if (doc.frames.empty()) {
    doc.errors.push_back("no successful observations parsed");
  }

  return doc;
}

}  // namespace mscal::gui::workbench
