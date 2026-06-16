#include "mscal/calibration/camera_intrinsics/target_observations_reader.hpp"

#include <yaml-cpp/yaml.h>

#include <cmath>
#include <cstdint>
#include <fstream>
#include <sstream>
#include <unordered_set>

#include "mscal/calibration/camera_intrinsics/aprilgrid_object_points.hpp"
#include "mscal/core/error_codes.hpp"
#include "mscal/core/status.hpp"
#include "mscal/targets/target_type.hpp"

namespace mscal::calibration::camera_intrinsics {
namespace {

constexpr const char* kSchemaV1 = "mscal.target_observations.v1";

using ::mscal::ErrorCode;
using ::mscal::Expected;
using ::mscal::SensorId;
using ::mscal::SensorKind;
using ::mscal::Status;
using ::mscal::TargetObservation;
using ::mscal::TargetType;
using ::mscal::Timestamp;
using ::mscal::Vec2;
using ::mscal::Vec3;

Status yaml_parse_error(const std::string& context, const std::exception& e) {
  return Status::fail(ErrorCode::ParseError,
                      context + ": " + e.what());
}

bool is_finite(double v) {
  return std::isfinite(v);
}

Status require_node(const YAML::Node& parent, const char* key, YAML::Node* out) {
  if (!parent[key]) {
    return Status::fail(ErrorCode::ParseError,
                        std::string{"missing YAML field: "} + key);
  }
  *out = parent[key];
  return Status{};
}

Status require_string(const YAML::Node& node, const char* field,
                      std::string* out, ErrorCode code) {
  if (!node || !node.IsScalar()) {
    return Status::fail(code, std::string{"expected scalar field: "} + field);
  }
  try {
    *out = node.as<std::string>();
    return Status{};
  } catch (const std::exception& e) {
    return yaml_parse_error(field, e);
  }
}

Status require_int(const YAML::Node& node, const char* field, int* out,
                   ErrorCode code) {
  if (!node || !node.IsScalar()) {
    return Status::fail(code, std::string{"expected integer field: "} + field);
  }
  try {
    *out = node.as<int>();
    return Status{};
  } catch (const std::exception& e) {
    return yaml_parse_error(field, e);
  }
}

Status require_int64(const YAML::Node& node, const char* field, std::int64_t* out,
                     ErrorCode code, bool allow_negative = false) {
  if (!node || !node.IsScalar()) {
    return Status::fail(code, std::string{"expected integer field: "} + field);
  }
  try {
    const std::int64_t value = node.as<std::int64_t>();
    if (!allow_negative && value < 0) {
      return Status::fail(code, std::string{field} + " must be >= 0");
    }
    *out = value;
    return Status{};
  } catch (const std::exception& e) {
    return yaml_parse_error(field, e);
  }
}

Status require_double(const YAML::Node& node, const char* field, double* out,
                      ErrorCode code) {
  if (!node || !node.IsScalar()) {
    return Status::fail(code, std::string{"expected numeric field: "} + field);
  }
  try {
    *out = node.as<double>();
    return Status{};
  } catch (const std::exception& e) {
    return yaml_parse_error(field, e);
  }
}

Status parse_sensor_id(const std::string& text, SensorId* out) {
  const auto colon = text.find(':');
  if (colon == std::string::npos || colon == 0 || colon + 1 >= text.size()) {
    return Status::fail(ErrorCode::ParseError,
                        "invalid sensor_id format (expected kind:id): " + text);
  }
  const std::string kind = text.substr(0, colon);
  const std::string id   = text.substr(colon + 1);
  if (id.empty()) {
    return Status::fail(ErrorCode::ParseError, "sensor_id must not be empty");
  }
  if (kind == "camera") {
    *out = SensorId{SensorKind::Camera, id};
    return Status{};
  }
  return Status::fail(ErrorCode::ParseError,
                      "unsupported sensor kind in sensor_id: " + kind);
}

Status parse_supported_target_type(std::string_view name, TargetType* out) {
  if (name == "checkerboard") {
    *out = TargetType::Checkerboard;
    return Status{};
  }
  if (name == "aprilgrid") {
    *out = TargetType::AprilGrid;
    return Status{};
  }
  return Status::fail(ErrorCode::TargetTypeUnsupported,
                      "unsupported target_type for observation reader: " +
                          std::string{name});
}

struct ParsedTargetObservation {
  int              frame_index{0};
  std::string      frame_path;
  TargetObservation observation;
};

Status parse_observation(const YAML::Node& entry, const SensorId& sensor_id,
                         TargetType target_type, std::string_view target_type_name,
                         int checkerboard_cols,
                         const AprilGridObjectGeometry* aprilgrid_geom,
                         ParsedTargetObservation* out) {
  YAML::Node node;
  const bool is_aprilgrid = target_type == TargetType::AprilGrid;

  if (auto st = require_node(entry, "frame_index", &node); !st.ok()) return st;
  int frame_index = 0;
  if (auto st = require_int(node, "frame_index", &frame_index, ErrorCode::ParseError);
      !st.ok()) {
    return st;
  }

  if (auto st = require_node(entry, "frame_path", &node); !st.ok()) return st;
  std::string frame_path;
  if (auto st = require_string(node, "frame_path", &frame_path, ErrorCode::ParseError);
      !st.ok()) {
    return st;
  }

  if (auto st = require_node(entry, "timestamp_ns", &node); !st.ok()) return st;
  std::int64_t timestamp_ns = 0;
  if (auto st = require_int64(node, "timestamp_ns", &timestamp_ns, ErrorCode::ParseError);
      !st.ok()) {
    return st;
  }

  if (auto st = require_node(entry, "target_type", &node); !st.ok()) return st;
  std::string obs_target_type;
  if (auto st = require_string(node, "target_type", &obs_target_type,
                               ErrorCode::ParseError);
      !st.ok()) {
    return st;
  }
  if (obs_target_type != target_type_name) {
    return Status::fail(ErrorCode::TargetTypeUnsupported,
                        "observation target_type '" + obs_target_type +
                            "' does not match document target_type '" +
                            std::string{target_type_name} + "'");
  }

  if (auto st = require_node(entry, "success", &node); !st.ok()) return st;
  bool success = false;
  try {
    success = node.as<bool>();
  } catch (const std::exception& e) {
    return yaml_parse_error("success", e);
  }
  if (!success) {
    return Status::fail(ErrorCode::ParseError,
                        "observation success=false is not a calibration view");
  }

  if (auto st = require_node(entry, "corner_count", &node); !st.ok()) return st;
  int corner_count = 0;
  if (auto st = require_int(node, "corner_count", &corner_count,
                            ErrorCode::ParseError);
      !st.ok()) {
    return st;
  }

  if (auto st = require_node(entry, "corners", &node); !st.ok()) return st;
  if (!node.IsSequence()) {
    return Status::fail(ErrorCode::ParseError, "corners must be a sequence");
  }
  if (static_cast<int>(node.size()) != corner_count) {
    return Status::fail(
        ErrorCode::ParseError,
        "corner_count " + std::to_string(corner_count) +
            " does not match corners sequence size " +
            std::to_string(node.size()));
  }

  TargetObservation obs;
  obs.camera_id   = sensor_id;
  obs.target_type = target_type;
  obs.t           = Timestamp::from_nanoseconds(timestamp_ns);
  obs.quality.notes = "frame_index=" + std::to_string(frame_index) +
                      "; frame_path=" + frame_path;
  out->frame_index = frame_index;
  out->frame_path  = frame_path;

  std::unordered_set<int> corner_ids;
  for (const auto& corner : node) {
    YAML::Node corner_field;
    if (auto st = require_node(corner, "id", &corner_field); !st.ok()) return st;
    int id = 0;
    if (auto st = require_int(corner_field, "id", &id, ErrorCode::ParseError); !st.ok()) {
      return st;
    }
    if (id < 0) {
      return Status::fail(ErrorCode::ParseError, "corner id must be >= 0");
    }
    if (!corner_ids.insert(id).second) {
      return Status::fail(ErrorCode::ParseError,
                          "duplicate corner id " + std::to_string(id) +
                              " in observation");
    }

    double image_x = 0.0;
    double image_y = 0.0;

    if (auto st = require_node(corner, "image_x", &corner_field); !st.ok()) return st;
    if (auto st = require_double(corner_field, "image_x", &image_x, ErrorCode::ParseError);
        !st.ok()) {
      return st;
    }
    if (auto st = require_node(corner, "image_y", &corner_field); !st.ok()) return st;
    if (auto st = require_double(corner_field, "image_y", &image_y, ErrorCode::ParseError);
        !st.ok()) {
      return st;
    }
    if (!is_finite(image_x) || !is_finite(image_y)) {
      return Status::fail(ErrorCode::ParseError,
                          "corner image coordinates must be finite");
    }

    double object_x = 0.0;
    double object_y = 0.0;
    double object_z = 0.0;

    if (is_aprilgrid) {
      // AprilGrid object points are derived from the global corner id and the
      // target_config geometry; per-corner object_x/y/z in YAML are ignored.
      auto pt = aprilgrid_object_point(*aprilgrid_geom, id);
      if (!pt.ok()) {
        const auto& err = pt.error();
        if (err.code() == ErrorCode::InvalidArgument) {
          return Status::fail(ErrorCode::ParseError, err.message());
        }
        return err;
      }
      object_x = pt.value().x();
      object_y = pt.value().y();
      object_z = pt.value().z();
    } else {
      if (auto st = require_node(corner, "object_x", &corner_field); !st.ok()) return st;
      if (auto st = require_double(corner_field, "object_x", &object_x,
                                   ErrorCode::ParseError);
          !st.ok()) {
        return st;
      }
      if (auto st = require_node(corner, "object_y", &corner_field); !st.ok()) return st;
      if (auto st = require_double(corner_field, "object_y", &object_y,
                                   ErrorCode::ParseError);
          !st.ok()) {
        return st;
      }
      if (auto st = require_node(corner, "object_z", &corner_field); !st.ok()) return st;
      if (auto st = require_double(corner_field, "object_z", &object_z,
                                   ErrorCode::ParseError);
          !st.ok()) {
        return st;
      }
      if (!is_finite(object_x) || !is_finite(object_y) || !is_finite(object_z)) {
        return Status::fail(ErrorCode::ParseError,
                            "corner object coordinates must be finite");
      }

      int row = id / checkerboard_cols;
      int col = id % checkerboard_cols;
      if (corner["row"] && corner["col"]) {
        if (auto st = require_int(corner["row"], "row", &row, ErrorCode::ParseError);
            !st.ok()) {
          return st;
        }
        if (auto st = require_int(corner["col"], "col", &col, ErrorCode::ParseError);
            !st.ok()) {
          return st;
        }
      }
      (void)row;
      (void)col;
    }

    obs.target_point_ids.push_back(id);
    obs.image_points_px.emplace_back(image_x, image_y);
    obs.object_points_target.emplace_back(object_x, object_y, object_z);
  }

  obs.quality.accepted_point_count = static_cast<int>(obs.point_count());
  out->observation                 = std::move(obs);
  return Status{};
}

}  // namespace

Expected<TargetObservationsYamlDocument> read_target_observations_yaml_from_string(
    const std::string& yaml_text) {
  YAML::Node root;
  try {
    root = YAML::Load(yaml_text);
  } catch (const std::exception& e) {
    return yaml_parse_error("target_observations YAML", e);
  }

  YAML::Node node;
  if (auto st = require_node(root, "schema", &node); !st.ok()) {
    return Status::fail(ErrorCode::SchemaMismatch, st.message());
  }
  std::string schema;
  if (auto st = require_string(node, "schema", &schema, ErrorCode::SchemaMismatch);
      !st.ok()) {
    return st;
  }
  if (schema != kSchemaV1) {
    return Status::fail(ErrorCode::SchemaMismatch,
                        "unsupported target_observations schema: " + schema);
  }

  if (auto st = require_node(root, "sensor_id", &node); !st.ok()) return st;
  std::string sensor_id_text;
  if (auto st = require_string(node, "sensor_id", &sensor_id_text,
                               ErrorCode::ParseError);
      !st.ok()) {
    return st;
  }

  TargetObservationsYamlDocument doc;
  doc.schema = schema;
  if (auto st = parse_sensor_id(sensor_id_text, &doc.sensor_id); !st.ok()) {
    return st;
  }
  if (doc.sensor_id.kind() != SensorKind::Camera) {
    return Status::fail(ErrorCode::ParseError,
                        "target_observations sensor_id must be a camera");
  }

  if (auto st = require_node(root, "target_type", &node); !st.ok()) return st;
  if (auto st = require_string(node, "target_type", &doc.target_type,
                               ErrorCode::ParseError);
      !st.ok()) {
    return st;
  }
  TargetType parsed_target = TargetType::Custom;
  if (auto st = parse_supported_target_type(doc.target_type, &parsed_target);
      !st.ok()) {
    return st;
  }

  if (auto st = require_node(root, "detector_name", &node); !st.ok()) return st;
  if (auto st = require_string(node, "detector_name", &doc.detector_name,
                               ErrorCode::ParseError);
      !st.ok()) {
    return st;
  }

  YAML::Node target_cfg;
  if (auto st = require_node(root, "target_config", &target_cfg); !st.ok()) {
    return st;
  }

  AprilGridObjectGeometry aprilgrid_geom;
  if (parsed_target == TargetType::AprilGrid) {
    // tag_family is optional; default to tag36h11 when omitted.
    doc.aprilgrid_tag_family = "tag36h11";
    if (target_cfg["aprilgrid_tag_family"]) {
      if (auto st = require_string(target_cfg["aprilgrid_tag_family"],
                                   "aprilgrid_tag_family", &doc.aprilgrid_tag_family,
                                   ErrorCode::ParseError);
          !st.ok()) {
        return st;
      }
    }
    if (auto st = require_node(target_cfg, "aprilgrid_tag_rows", &node); !st.ok()) {
      return st;
    }
    if (auto st = require_int(node, "aprilgrid_tag_rows", &doc.aprilgrid_tag_rows,
                              ErrorCode::ParseError);
        !st.ok()) {
      return st;
    }
    if (auto st = require_node(target_cfg, "aprilgrid_tag_cols", &node); !st.ok()) {
      return st;
    }
    if (auto st = require_int(node, "aprilgrid_tag_cols", &doc.aprilgrid_tag_cols,
                              ErrorCode::ParseError);
        !st.ok()) {
      return st;
    }
    if (auto st = require_node(target_cfg, "aprilgrid_tag_size_m", &node); !st.ok()) {
      return st;
    }
    if (auto st = require_double(node, "aprilgrid_tag_size_m", &doc.aprilgrid_tag_size_m,
                                 ErrorCode::ParseError);
        !st.ok()) {
      return st;
    }
    if (auto st = require_node(target_cfg, "aprilgrid_tag_spacing", &node); !st.ok()) {
      return st;
    }
    if (auto st = require_double(node, "aprilgrid_tag_spacing", &doc.aprilgrid_tag_spacing,
                                 ErrorCode::ParseError);
        !st.ok()) {
      return st;
    }
    if (doc.aprilgrid_tag_family.empty()) {
      return Status::fail(ErrorCode::TargetConfigInvalid,
                          "aprilgrid_tag_family must be non-empty");
    }
    aprilgrid_geom.tag_rows    = doc.aprilgrid_tag_rows;
    aprilgrid_geom.tag_cols    = doc.aprilgrid_tag_cols;
    aprilgrid_geom.tag_size_m  = doc.aprilgrid_tag_size_m;
    aprilgrid_geom.tag_spacing = doc.aprilgrid_tag_spacing;
    if (auto st = validate_aprilgrid_geometry(aprilgrid_geom); !st.ok()) {
      return st;
    }
  } else {
    if (auto st = require_node(target_cfg, "checkerboard_rows", &node); !st.ok()) {
      return st;
    }
    if (auto st = require_int(node, "checkerboard_rows", &doc.checkerboard_rows,
                              ErrorCode::ParseError);
        !st.ok()) {
      return st;
    }
    if (auto st = require_node(target_cfg, "checkerboard_cols", &node); !st.ok()) {
      return st;
    }
    if (auto st = require_int(node, "checkerboard_cols", &doc.checkerboard_cols,
                              ErrorCode::ParseError);
        !st.ok()) {
      return st;
    }
    if (auto st = require_node(target_cfg, "square_size", &node); !st.ok()) {
      return st;
    }
    if (auto st = require_double(node, "square_size", &doc.square_size,
                                 ErrorCode::ParseError);
        !st.ok()) {
      return st;
    }
    if (doc.checkerboard_rows <= 0 || doc.checkerboard_cols <= 0) {
      return Status::fail(ErrorCode::TargetConfigInvalid,
                          "checkerboard_rows and checkerboard_cols must be > 0");
    }
    if (doc.square_size <= 0.0) {
      return Status::fail(ErrorCode::TargetConfigInvalid,
                          "square_size must be > 0");
    }
  }

  if (root["frame_count"]) {
    doc.frame_count = root["frame_count"].as<int>(0);
  }
  if (root["successful_frame_count"]) {
    doc.successful_frame_count = root["successful_frame_count"].as<int>(0);
  }
  if (root["failed_frame_count"]) {
    doc.failed_frame_count = root["failed_frame_count"].as<int>(0);
  }

  if (auto st = require_node(root, "observations", &node); !st.ok()) return st;
  if (!node.IsSequence()) {
    return Status::fail(ErrorCode::ParseError, "observations must be a sequence");
  }

  for (const auto& entry : node) {
    bool success = true;
    if (entry["success"]) {
      try {
        success = entry["success"].as<bool>();
      } catch (const std::exception& e) {
        return yaml_parse_error("success", e);
      }
    }
    if (!success) {
      continue;
    }

    ParsedTargetObservation parsed;
    const AprilGridObjectGeometry* geom_ptr =
        parsed_target == TargetType::AprilGrid ? &aprilgrid_geom : nullptr;
    if (auto st = parse_observation(entry, doc.sensor_id, parsed_target,
                                    doc.target_type, doc.checkerboard_cols,
                                    geom_ptr, &parsed);
        !st.ok()) {
      return st;
    }
    if (!parsed.observation.empty()) {
      doc.observation_frame_indices.push_back(parsed.frame_index);
      doc.observation_frame_paths.push_back(std::move(parsed.frame_path));
      doc.observations.push_back(std::move(parsed.observation));
    }
  }

  return doc;
}

Expected<TargetObservationsYamlDocument> read_target_observations_yaml(
    const std::filesystem::path& path) {
  std::ifstream in{path};
  if (!in) {
    return Status::fail(ErrorCode::IoError,
                        "cannot open target_observations file: " +
                            path.string());
  }
  std::ostringstream buf;
  buf << in.rdbuf();
  return read_target_observations_yaml_from_string(buf.str());
}

Expected<CameraIntrinsicsCalibrationRequest> make_camera_intrinsics_request(
    const TargetObservationsYamlDocument& document,
    int image_width,
    int image_height,
    std::string_view camera_model) {
  CameraIntrinsicsCalibrationRequest req;
  req.sensor_id    = document.sensor_id;
  req.target_type  = document.target_type;
  req.observations = document.observations;
  req.image_width  = image_width;
  req.image_height = image_height;
  req.options["camera_model"] = std::string{camera_model};
  if (document.checkerboard_cols > 0) {
    req.options["checkerboard_cols"] = std::to_string(document.checkerboard_cols);
  }
  return req;
}

Expected<CameraIntrinsicsCalibrationRequest>
read_camera_intrinsics_request_from_target_observations_yaml(
    const std::filesystem::path& path,
    int image_width,
    int image_height,
    std::string_view camera_model) {
  auto doc = read_target_observations_yaml(path);
  if (!doc.ok()) return doc.error();
  return make_camera_intrinsics_request(doc.value(), image_width, image_height,
                                        camera_model);
}

}  // namespace mscal::calibration::camera_intrinsics
