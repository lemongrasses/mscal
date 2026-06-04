// camera_residual_artifact_loader.cpp — GUI reprojection_residuals.yaml (M5v).

#include "workbench/camera_residual_artifact_loader.hpp"

#include <cmath>

#include <yaml-cpp/yaml.h>

namespace mscal::gui::workbench {
namespace {

constexpr const char* kExpectedSchema = "mscal.camera_reprojection_residuals.v1";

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

std::vector<std::string> yaml_string_list(const YAML::Node& n,
                                          const char* key) {
  std::vector<std::string> out;
  const YAML::Node v = n[key];
  if (!v || !v.IsSequence()) {
    return out;
  }
  for (const auto& item : v) {
    if (item.IsScalar()) {
      out.push_back(item.as<std::string>());
    }
  }
  return out;
}

bool parse_corner(const YAML::Node& node, CameraCornerResidual* out,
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
  const auto obs_x = yaml_double(node, "observed_x");
  const auto obs_y = yaml_double(node, "observed_y");
  const auto proj_x = yaml_double(node, "projected_x");
  const auto proj_y = yaml_double(node, "projected_y");
  const auto res_x  = yaml_double(node, "residual_x");
  const auto res_y  = yaml_double(node, "residual_y");
  const auto norm   = yaml_double(node, "residual_norm_px");
  if (!obs_x || !obs_y || !proj_x || !proj_y || !res_x || !res_y || !norm) {
    warnings->push_back("corner missing finite residual fields");
    return false;
  }
  if (*norm < 0.0) {
    warnings->push_back("corner residual_norm_px is negative");
    return false;
  }
  out->observed_x       = *obs_x;
  out->observed_y       = *obs_y;
  out->projected_x      = *proj_x;
  out->projected_y      = *proj_y;
  out->residual_x       = *res_x;
  out->residual_y       = *res_y;
  out->residual_norm_px = *norm;
  return true;
}

bool parse_view(const YAML::Node& item, CameraViewResiduals* view,
                std::vector<std::string>* doc_warnings) {
  if (!item || !item.IsMap()) {
    return false;
  }
  if (const auto v = yaml_size(item, "view_index")) {
    view->view_index = *v;
  }
  view->frame_path = yaml_string(item, "frame_path");
  view->timestamp_ns = yaml_int64(item, "timestamp_ns");
  if (const auto ok = yaml_bool(item, "pose_ok")) {
    view->pose_ok     = *ok;
    view->has_pose_ok = true;
  }
  if (const auto pc = yaml_size(item, "point_count")) {
    view->point_count = *pc;
  }
  if (const auto r = yaml_double(item, "rmse_px")) {
    view->rmse_px     = *r;
    view->has_rmse_px = true;
  }
  if (const auto m = yaml_double(item, "mean_error_px")) {
    view->mean_error_px     = *m;
    view->has_mean_error_px = true;
  }
  if (const auto mx = yaml_double(item, "max_error_px")) {
    view->max_error_px     = *mx;
    view->has_max_error_px = true;
  }
  view->warnings = yaml_string_list(item, "warnings");

  const YAML::Node corners = item["corners"];
  if (!corners || !corners.IsSequence()) {
    doc_warnings->push_back("view missing corners sequence");
    return false;
  }
  view->corners.reserve(corners.size());
  for (const auto& corner_node : corners) {
    CameraCornerResidual corner;
    if (parse_corner(corner_node, &corner, doc_warnings)) {
      view->corners.push_back(corner);
    }
  }
  if (view->point_count > 0 && view->corners.size() != view->point_count) {
    doc_warnings->push_back("view point_count does not match corners size");
  }
  if (view->corners.empty()) {
    doc_warnings->push_back("view has no valid corners");
    return false;
  }
  return true;
}

}  // namespace

bool camera_residuals_load_ok(const CameraReprojectionResiduals& doc) {
  return doc.errors.empty() && doc.schema == kExpectedSchema && !doc.views.empty();
}

CameraReprojectionResiduals load_camera_reprojection_residuals(
    const std::filesystem::path& path) {
  CameraReprojectionResiduals doc;
  doc.source_path = path;

  if (!std::filesystem::is_regular_file(path)) {
    doc.errors.push_back("file not found: " + path.string());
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

  doc.sensor_id    = yaml_string(root, "sensor_id");
  doc.solver_name  = yaml_string(root, "solver_name");
  doc.camera_model = yaml_string(root, "camera_model");

  const YAML::Node image_size = root["image_size"];
  if (image_size && image_size.IsMap()) {
    if (const auto w = yaml_size(image_size, "width")) {
      doc.image_width     = *w;
      doc.has_image_width = true;
    }
    if (const auto h = yaml_size(image_size, "height")) {
      doc.image_height     = *h;
      doc.has_image_height = true;
    }
  } else {
    if (const auto w = yaml_size(root, "image_width")) {
      doc.image_width     = *w;
      doc.has_image_width = true;
    }
    if (const auto h = yaml_size(root, "image_height")) {
      doc.image_height     = *h;
      doc.has_image_height = true;
    }
  }

  const YAML::Node convention = root["residual_convention"];
  if (convention && convention.IsMap()) {
    doc.convention.residual_x = yaml_string(convention, "residual_x");
    doc.convention.residual_y = yaml_string(convention, "residual_y");
    doc.convention.units      = yaml_string(convention, "units");
  }

  if (const auto v = yaml_size(root, "view_count")) {
    doc.view_count = *v;
  }
  if (const auto v = yaml_size(root, "observation_count")) {
    doc.observation_count = *v;
  }
  if (const auto v = yaml_size(root, "total_point_count")) {
    doc.total_point_count = *v;
  }
  if (const auto v = yaml_double(root, "rmse_px")) {
    doc.rmse_px     = *v;
    doc.has_rmse_px = true;
  }
  if (const auto v = yaml_double(root, "mean_error_px")) {
    doc.mean_error_px     = *v;
    doc.has_mean_error_px = true;
  }
  if (const auto v = yaml_double(root, "median_error_px")) {
    doc.median_error_px     = *v;
    doc.has_median_error_px = true;
  }
  if (const auto v = yaml_double(root, "max_error_px")) {
    doc.max_error_px     = *v;
    doc.has_max_error_px = true;
  }

  doc.warnings = yaml_string_list(root, "warnings");

  const YAML::Node views = root["views"];
  if (!views || !views.IsSequence()) {
    doc.errors.push_back("missing views sequence");
    return doc;
  }

  doc.views.reserve(views.size());
  for (const auto& item : views) {
    CameraViewResiduals view;
    if (parse_view(item, &view, &doc.warnings)) {
      doc.views.push_back(std::move(view));
    }
  }

  if (doc.views.empty()) {
    doc.errors.push_back("no residual views parsed");
  }

  return doc;
}

}  // namespace mscal::gui::workbench
