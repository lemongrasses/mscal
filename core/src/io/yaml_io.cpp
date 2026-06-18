// Implementation of mscal/io/yaml_io.hpp using yaml-cpp.
//
// yaml-cpp headers are only included from this TU; no public header in
// core/include/mscal/ references them. The boundary check enforces this.

#include "mscal/io/yaml_io.hpp"

#include <yaml-cpp/yaml.h>

#include <fstream>
#include <sstream>
#include <stdexcept>
#include <type_traits>
#include <utility>

namespace mscal::io {
namespace {

// ---- File helpers -----------------------------------------------------------

Expected<std::string> read_file(const std::string& path) {
  std::ifstream in{path};
  if (!in) {
    return Status::fail(ErrorCode::IoError,
                        "cannot open file for read: " + path);
  }
  std::ostringstream ss;
  ss << in.rdbuf();
  return ss.str();
}

Status write_file(const std::string& path, const std::string& contents) {
  std::ofstream out{path};
  if (!out) {
    return Status::fail(ErrorCode::IoError,
                        "cannot open file for write: " + path);
  }
  out << contents;
  return out.good()
             ? Status{}
             : Status::fail(ErrorCode::IoError, "write failed: " + path);
}

// ---- CameraModel helpers ----------------------------------------------------

CameraModel parse_camera_model(const std::string& s) noexcept {
  if (s == "pinhole_radtan")      return CameraModel::PinholeRadTan;
  if (s == "pinhole_equidistant") return CameraModel::PinholeEquidistant;
  if (s == "fisheye")             return CameraModel::PinholeEquidistant;
  return CameraModel::Unknown;
}

// ---- TargetConfig <-> YAML --------------------------------------------------

YAML::Node target_config_to_yaml(const TargetConfig& cfg) {
  YAML::Node out;
  std::visit(
      [&out](auto const& c) {
        using T = std::decay_t<decltype(c)>;
        if constexpr (std::is_same_v<T, CheckerboardConfig>) {
          out["type"]          = "checkerboard";
          out["rows"]          = c.rows;
          out["cols"]          = c.cols;
          out["square_size_m"] = c.square_size_m;
        } else if constexpr (std::is_same_v<T, AprilGridConfig>) {
          out["type"]              = "aprilgrid";
          out["tag_family"]        = c.tag_family;
          out["tag_rows"]          = c.tag_rows;
          out["tag_cols"]          = c.tag_cols;
          out["tag_size_m"]        = c.tag_size_m;
          out["tag_spacing"]       = c.tag_spacing;
          out["min_detected_tags"] = c.min_detected_tags;
        } else if constexpr (std::is_same_v<T, ArucoGridConfig>) {
          out["type"]                = "aruco_grid";
          out["dictionary"]          = c.dictionary;
          out["rows"]                = c.rows;
          out["cols"]                = c.cols;
          out["marker_length_m"]     = c.marker_length_m;
          out["marker_separation_m"] = c.marker_separation_m;
        } else if constexpr (std::is_same_v<T, CharucoConfig>) {
          out["type"]            = "charuco";
          out["squares_x"]       = c.squares_x;
          out["squares_y"]       = c.squares_y;
          out["square_length_m"] = c.square_length_m;
          out["marker_length_m"] = c.marker_length_m;
          out["dictionary"]      = c.dictionary;
        }
      },
      cfg);
  return out;
}

Expected<TargetConfig> target_config_from_yaml(const YAML::Node& n) {
  if (!n || !n.IsMap()) {
    return Status::fail(ErrorCode::ParseError, "target config must be a map");
  }
  const auto type_node = n["type"];
  if (!type_node) {
    return Status::fail(ErrorCode::ParseError, "target config: missing 'type'");
  }
  const std::string type = type_node.as<std::string>();

  if (type == "checkerboard") {
    CheckerboardConfig c;
    c.rows          = n["rows"]          .as<int>(0);
    c.cols          = n["cols"]          .as<int>(0);
    c.square_size_m = n["square_size_m"] .as<double>(0.0);
    return TargetConfig{c};
  }
  if (type == "aprilgrid") {
    AprilGridConfig c;
    c.tag_family        = n["tag_family"]        .as<std::string>("tag36h11");
    c.tag_rows          = n["tag_rows"]          .as<int>(0);
    c.tag_cols          = n["tag_cols"]          .as<int>(0);
    c.tag_size_m        = n["tag_size_m"]        .as<double>(0.0);
    c.tag_spacing       = n["tag_spacing"]       .as<double>(0.0);
    c.min_detected_tags = n["min_detected_tags"] .as<int>(4);
    return TargetConfig{c};
  }
  if (type == "aruco_grid") {
    ArucoGridConfig c;
    c.dictionary          = n["dictionary"]          .as<std::string>("DICT_5X5_100");
    c.rows                = n["rows"]                .as<int>(0);
    c.cols                = n["cols"]                .as<int>(0);
    c.marker_length_m     = n["marker_length_m"]     .as<double>(0.0);
    c.marker_separation_m = n["marker_separation_m"] .as<double>(0.0);
    return TargetConfig{c};
  }
  if (type == "charuco") {
    CharucoConfig c;
    c.squares_x       = n["squares_x"]       .as<int>(0);
    c.squares_y       = n["squares_y"]       .as<int>(0);
    c.square_length_m = n["square_length_m"] .as<double>(0.0);
    c.marker_length_m = n["marker_length_m"] .as<double>(0.0);
    c.dictionary      = n["dictionary"]      .as<std::string>("DICT_6X6_250");
    return TargetConfig{c};
  }
  return Status::fail(ErrorCode::TargetTypeUnsupported,
                      "unsupported target type: " + type);
}

// ---- Emitter helpers --------------------------------------------------------

std::string emit(const YAML::Node& root) {
  YAML::Emitter em;
  em.SetIndent(2);
  em.SetSeqFormat(YAML::Block);
  em << root;
  std::string out{em.c_str() ? em.c_str() : ""};
  if (!out.empty() && out.back() != '\n') out.push_back('\n');
  return out;
}

// Wrap a yaml-cpp parse exception into a Status without leaking yaml-cpp
// types in the caller's frame.
Expected<YAML::Node> safe_load(const std::string& yaml_text) {
  try {
    return YAML::Load(yaml_text);
  } catch (const YAML::Exception& e) {
    return Status::fail(ErrorCode::ParseError,
                        std::string{"yaml parse error: "} + e.what());
  } catch (const std::exception& e) {
    return Status::fail(ErrorCode::ParseError,
                        std::string{"yaml load failed: "} + e.what());
  }
}

}  // namespace

// ---- ArtifactIndex ---------------------------------------------------------

Expected<ArtifactIndex> load_artifact_index_from_string(const std::string& yaml_text) {
  auto root = safe_load(yaml_text);
  if (!root.ok()) return root.error();
  const YAML::Node& n = root.value();
  if (!n.IsMap()) {
    return Status::fail(ErrorCode::SchemaMismatch,
                        "artifact index root must be a map");
  }

  ArtifactIndex out;
  out.schema           = n["schema"]           .as<std::string>("mscal.artifacts.v1");
  out.calibration_type = n["calibration_type"] .as<std::string>("");
  out.run_id           = n["run_id"]           .as<std::string>("");
  out.sensor_id        = n["sensor_id"]        .as<std::string>("");
  out.out_dir          = n["out_dir"]          .as<std::string>("");

  if (out.schema != "mscal.artifacts.v1") {
    return Status::fail(ErrorCode::SchemaMismatch,
                        "expected schema mscal.artifacts.v1, got " + out.schema);
  }

  if (auto named = n["named"]; named && named.IsMap()) {
    for (auto it = named.begin(); it != named.end(); ++it) {
      out.named[it->first.as<std::string>()] = it->second.as<std::string>();
    }
  }
  if (auto extras = n["extras"]; extras && extras.IsSequence()) {
    for (auto const& e : extras) {
      ArtifactEntry entry;
      entry.name        = e["name"]        .as<std::string>("");
      entry.path        = e["path"]        .as<std::string>("");
      entry.mime        = e["mime"]        .as<std::string>("text/plain");
      entry.description = e["description"] .as<std::string>("");
      out.extras.push_back(std::move(entry));
    }
  }
  return out;
}

Expected<ArtifactIndex> load_artifact_index_from_file(const std::string& path) {
  auto txt = read_file(path);
  if (!txt.ok()) return txt.error();
  return load_artifact_index_from_string(txt.value());
}

Expected<std::string> save_artifact_index_to_string(const ArtifactIndex& a) {
  YAML::Node root;
  root["schema"]  = a.schema;
  if (!a.calibration_type.empty()) root["calibration_type"] = a.calibration_type;
  if (!a.sensor_id.empty())        root["sensor_id"]        = a.sensor_id;
  root["run_id"]  = a.run_id;
  root["out_dir"] = a.out_dir;

  YAML::Node named;
  for (auto const& kv : a.named) named[kv.first] = kv.second;
  root["named"] = named;

  YAML::Node extras{YAML::NodeType::Sequence};
  for (auto const& e : a.extras) {
    YAML::Node n;
    n["name"]        = e.name;
    n["path"]        = e.path;
    n["mime"]        = e.mime;
    n["description"] = e.description;
    extras.push_back(n);
  }
  root["extras"] = extras;
  return emit(root);
}

Status save_artifact_index_to_file(const ArtifactIndex& a, const std::string& path) {
  auto txt = save_artifact_index_to_string(a);
  if (!txt.ok()) return txt.error();
  return write_file(path, txt.value());
}

// ---- ImuNoiseRequest -------------------------------------------------------

namespace {

Expected<ImuNoiseRequest> parse_imu_noise_request(const YAML::Node& n) {
  if (!n.IsMap()) {
    return Status::fail(ErrorCode::SchemaMismatch,
                        "calibration request root must be a map");
  }
  ImuNoiseRequest req;
  req.schema           = n["schema"]           .as<std::string>("mscal.calibration_request.v1");
  req.calibration_type = "imu_noise";
  req.mode             = n["mode"]             .as<std::string>("offline");

  if (req.schema != "mscal.calibration_request.v1") {
    return Status::fail(ErrorCode::SchemaMismatch,
                        "expected schema mscal.calibration_request.v1, got " + req.schema);
  }

  if (auto imu = n["imu"]; imu && imu.IsMap()) {
    const std::string id = imu["id"].as<std::string>("imu0");
    req.sensor_id        = SensorId{SensorKind::Imu, id};
    req.csv_path         = imu["csv"].as<std::string>("");
  }
  if (auto a = n["allan"]; a && a.IsMap()) {
    req.allan.min_tau_s             = a["min_tau_s"]             .as<double>(req.allan.min_tau_s);
    req.allan.max_tau_s             = a["max_tau_s"]             .as<double>(req.allan.max_tau_s);
    req.allan.tau_points_per_decade = a["tau_points_per_decade"] .as<int>   (req.allan.tau_points_per_decade);
    req.allan.use_overlapping       = a["use_overlapping"]       .as<bool>  (req.allan.use_overlapping);
  }
  req.quality_profile = n["quality_profile"] .as<std::string>(req.quality_profile);
  req.out_dir         = n["out_dir"]         .as<std::string>("");
  return req;
}

YAML::Node imu_noise_request_to_yaml(const ImuNoiseRequest& r) {
  YAML::Node root;
  root["schema"]           = r.schema;
  root["calibration_type"] = r.calibration_type;
  root["mode"]             = r.mode;

  YAML::Node imu;
  imu["id"]  = r.sensor_id.id();
  imu["csv"] = r.csv_path;
  root["imu"] = imu;

  YAML::Node allan;
  allan["min_tau_s"]             = r.allan.min_tau_s;
  allan["max_tau_s"]             = r.allan.max_tau_s;
  allan["tau_points_per_decade"] = r.allan.tau_points_per_decade;
  allan["use_overlapping"]       = r.allan.use_overlapping;
  root["allan"] = allan;

  root["quality_profile"] = r.quality_profile;
  root["out_dir"]         = r.out_dir;
  return root;
}

}  // namespace

Expected<ImuNoiseRequest> load_imu_noise_request_from_string(const std::string& yaml_text) {
  auto root = safe_load(yaml_text);
  if (!root.ok()) return root.error();
  return parse_imu_noise_request(root.value());
}

Expected<ImuNoiseRequest> load_imu_noise_request_from_file(const std::string& path) {
  auto txt = read_file(path);
  if (!txt.ok()) return txt.error();
  return load_imu_noise_request_from_string(txt.value());
}

Expected<std::string> save_imu_noise_request_to_string(const ImuNoiseRequest& req) {
  return emit(imu_noise_request_to_yaml(req));
}

Status save_imu_noise_request_to_file(const ImuNoiseRequest& req, const std::string& path) {
  auto txt = save_imu_noise_request_to_string(req);
  if (!txt.ok()) return txt.error();
  return write_file(path, txt.value());
}

// ---- CameraIntrinsicsRequest -----------------------------------------------

namespace {

Expected<CameraIntrinsicsRequest> parse_camera_intrinsics_request(const YAML::Node& n) {
  if (!n.IsMap()) {
    return Status::fail(ErrorCode::SchemaMismatch,
                        "calibration request root must be a map");
  }
  CameraIntrinsicsRequest req;
  req.schema           = n["schema"]           .as<std::string>("mscal.calibration_request.v1");
  req.calibration_type = "camera_intrinsics";
  req.mode             = n["mode"]             .as<std::string>("offline");

  if (req.schema != "mscal.calibration_request.v1") {
    return Status::fail(ErrorCode::SchemaMismatch,
                        "expected schema mscal.calibration_request.v1, got " + req.schema);
  }

  if (auto cam = n["camera"]; cam && cam.IsMap()) {
    req.camera_id            = SensorId{SensorKind::Camera, cam["id"].as<std::string>("cam0")};
    req.image_dir            = cam["image_dir"]            .as<std::string>("");
    req.image_timestamps_csv = cam["image_timestamps_csv"] .as<std::string>("");
    req.model                = parse_camera_model(cam["model"].as<std::string>("pinhole_radtan"));
  }

  if (auto tgt = n["target"]; tgt) {
    auto parsed = target_config_from_yaml(tgt);
    if (!parsed.ok()) return parsed.error();
    req.target = parsed.value();
  } else {
    return Status::fail(ErrorCode::TargetConfigInvalid,
                        "camera_intrinsics request missing 'target'");
  }

  if (auto qg = n["quality_gate"]; qg && qg.IsMap()) {
    req.quality_profile = qg["profile"].as<std::string>(req.quality_profile);
  } else {
    req.quality_profile = n["quality_profile"].as<std::string>(req.quality_profile);
  }
  req.out_dir = n["out_dir"].as<std::string>("");
  return req;
}

YAML::Node camera_intrinsics_request_to_yaml(const CameraIntrinsicsRequest& r) {
  YAML::Node root;
  root["schema"]           = r.schema;
  root["calibration_type"] = r.calibration_type;
  root["mode"]             = r.mode;

  YAML::Node cam;
  cam["id"]                    = r.camera_id.id();
  cam["image_dir"]             = r.image_dir;
  cam["image_timestamps_csv"]  = r.image_timestamps_csv;
  cam["model"]                 = camera_model_name(r.model);
  root["camera"]               = cam;

  root["target"] = target_config_to_yaml(r.target);

  YAML::Node qg;
  qg["profile"] = r.quality_profile;
  root["quality_gate"] = qg;

  root["out_dir"] = r.out_dir;
  return root;
}

}  // namespace

Expected<CameraIntrinsicsRequest> load_camera_intrinsics_request_from_string(const std::string& yaml_text) {
  auto root = safe_load(yaml_text);
  if (!root.ok()) return root.error();
  return parse_camera_intrinsics_request(root.value());
}

Expected<CameraIntrinsicsRequest> load_camera_intrinsics_request_from_file(const std::string& path) {
  auto txt = read_file(path);
  if (!txt.ok()) return txt.error();
  return load_camera_intrinsics_request_from_string(txt.value());
}

Expected<std::string> save_camera_intrinsics_request_to_string(const CameraIntrinsicsRequest& req) {
  return emit(camera_intrinsics_request_to_yaml(req));
}

Status save_camera_intrinsics_request_to_file(const CameraIntrinsicsRequest& req,
                                              const std::string&            path) {
  auto txt = save_camera_intrinsics_request_to_string(req);
  if (!txt.ok()) return txt.error();
  return write_file(path, txt.value());
}

// ---- Polymorphic dispatch --------------------------------------------------

Expected<CalibrationRequest> load_calibration_request_from_string(const std::string& yaml_text) {
  auto root = safe_load(yaml_text);
  if (!root.ok()) return root.error();
  const YAML::Node& n = root.value();
  if (!n.IsMap()) {
    return Status::fail(ErrorCode::SchemaMismatch,
                        "calibration request root must be a map");
  }
  const std::string type =
      n["calibration"]
          ? n["calibration"]["type"].as<std::string>("")
          : n["calibration_type"].as<std::string>("");

  if (type == "imu_noise") {
    auto r = parse_imu_noise_request(n);
    if (!r.ok()) return r.error();
    return CalibrationRequest{r.value()};
  }
  if (type == "camera_intrinsics") {
    auto r = parse_camera_intrinsics_request(n);
    if (!r.ok()) return r.error();
    return CalibrationRequest{r.value()};
  }
  return Status::fail(ErrorCode::SchemaMismatch,
                      "unsupported calibration type: '" + type + "'");
}

Expected<CalibrationRequest> load_calibration_request_from_file(const std::string& path) {
  auto txt = read_file(path);
  if (!txt.ok()) return txt.error();
  return load_calibration_request_from_string(txt.value());
}

Expected<std::string> save_calibration_request_to_string(const CalibrationRequest& req) {
  return std::visit(
      [](auto const& r) -> Expected<std::string> {
        using T = std::decay_t<decltype(r)>;
        if constexpr (std::is_same_v<T, ImuNoiseRequest>) {
          return save_imu_noise_request_to_string(r);
        } else if constexpr (std::is_same_v<T, CameraIntrinsicsRequest>) {
          return save_camera_intrinsics_request_to_string(r);
        } else {
          return Status::fail(ErrorCode::NotImplemented,
                              "unknown calibration variant");
        }
      },
      req);
}

Status save_calibration_request_to_file(const CalibrationRequest& req,
                                        const std::string&        path) {
  auto txt = save_calibration_request_to_string(req);
  if (!txt.ok()) return txt.error();
  return write_file(path, txt.value());
}

// ---- Diagnostics ------------------------------------------------------------

namespace {

YAML::Node imu_diagnostics_to_yaml(const ImuDiagnostics& d) {
  YAML::Node n;
  n["input_path"]                = d.input_path;
  YAML::Node sensor;
  sensor["kind"] = std::string{sensor_kind_name(d.sensor_id.kind())};
  sensor["id"]   = d.sensor_id.id();
  n["sensor"] = sensor;
  n["sample_count"]              = d.sample_count;
  n["duration_s"]                = d.duration_s;
  n["sample_rate_hz"]            = d.sample_rate_hz;
  n["median_dt_s"]               = d.median_dt_s;
  n["max_gap_s"]                 = d.max_gap_s;
  n["gap_threshold_s"]           = d.gap_threshold_s;
  n["gap_count"]                 = d.gap_count;
  n["timestamp_monotonic"]       = d.timestamp_monotonic;
  n["non_monotonic_count"]       = d.non_monotonic_count;
  n["duplicate_timestamp_count"] = d.duplicate_timestamp_count;
  n["inferred_time_unit"]        = std::string{time_unit_name(d.inferred_time_unit)};
  n["gyro_norm_min"]             = d.gyro_norm_min;
  n["gyro_norm_mean"]            = d.gyro_norm_mean;
  n["gyro_norm_max"]             = d.gyro_norm_max;
  n["gyro_norm_std"]             = d.gyro_norm_std;
  n["accel_norm_min"]            = d.accel_norm_min;
  n["accel_norm_mean"]           = d.accel_norm_mean;
  n["accel_norm_max"]            = d.accel_norm_max;
  n["accel_norm_std"]            = d.accel_norm_std;
  n["static_segment_count"]      = d.static_segment_count;

  YAML::Node warns{YAML::NodeType::Sequence};
  for (const auto& w : d.warnings) warns.push_back(w);
  n["warnings"] = warns;

  YAML::Node rej{YAML::NodeType::Sequence};
  for (const auto& r : d.rejection_reasons) rej.push_back(r);
  n["rejection_reasons"] = rej;
  return n;
}

YAML::Node camera_diagnostics_to_yaml(const CameraDiagnostics& d) {
  YAML::Node n;
  n["frames_total"]       = d.frames_total;
  n["frames_detected"]    = d.frames_detected;
  n["frames_rejected"]    = d.frames_rejected;
  n["observations_total"] = d.observations_total;
  n["target_type"]        = d.target_type;
  n["detector_name"]      = d.detector_name;
  YAML::Node warns{YAML::NodeType::Sequence};
  for (const auto& w : d.warnings) warns.push_back(w);
  n["warnings"] = warns;
  return n;
}

YAML::Node imu_noise_axis_fit_to_yaml(const ImuNoiseAxisFit& f) {
  YAML::Node n;
  n["noise_density"]              = f.noise_density;
  n["random_walk"]                = f.random_walk;
  n["bias_instability"]           = f.bias_instability;
  n["bias_instability_tau_s"]    = f.bias_instability_tau_s;
  n["fit_residual"]               = f.fit_residual;
  n["noise_density_converted"]    = f.noise_density_converted;
  n["random_walk_converted"]      = f.random_walk_converted;
  n["bias_instability_converted"] = f.bias_instability_converted;
  n["random_walk_fit_index"]      = f.random_walk_fit_index;
  n["rate_random_walk_fit_index"] = f.rate_random_walk_fit_index;
  n["bias_fit_index"]             = f.bias_fit_index;
  n["random_walk_ok"]             = f.random_walk_ok;
  n["rate_random_walk_ok"]        = f.rate_random_walk_ok;
  n["bias_instability_ok"]        = f.bias_instability_ok;
  return n;
}

YAML::Node imu_noise_result_to_yaml(const ImuNoiseResult& r) {
  YAML::Node root;
  root["schema"] = r.schema;
  root["run_id"] = r.run_id;
  YAML::Node sensor;
  sensor["kind"] = std::string{sensor_kind_name(r.sensor_id.kind())};
  sensor["id"]   = r.sensor_id.id();
  root["sensor"] = sensor;
  root["input_path"]    = r.input_path;
  root["sample_count"]  = r.sample_count;
  root["sample_rate_hz"] = r.sample_rate_hz;
  root["duration_s"]    = r.duration_s;
  YAML::Node allan;
  allan["method"]             = r.allan_method;
  allan["integrated_signal"]  = r.allan_integrated_signal;
  allan["mean_dt_t0"]         = r.allan_mean_dt_t0;
  allan["max_num_m"]          = r.allan_max_num_m;
  root["allan"] = allan;
  YAML::Node gyro;
  gyro["x"] = imu_noise_axis_fit_to_yaml(r.gyro_x);
  gyro["y"] = imu_noise_axis_fit_to_yaml(r.gyro_y);
  gyro["z"] = imu_noise_axis_fit_to_yaml(r.gyro_z);
  root["gyro"] = gyro;
  YAML::Node accel;
  accel["x"] = imu_noise_axis_fit_to_yaml(r.accel_x);
  accel["y"] = imu_noise_axis_fit_to_yaml(r.accel_y);
  accel["z"] = imu_noise_axis_fit_to_yaml(r.accel_z);
  root["accel"] = accel;
  YAML::Node warns{YAML::NodeType::Sequence};
  for (const auto& w : r.warnings) warns.push_back(w);
  root["warnings"] = warns;
  return root;
}

YAML::Node quality_report_to_yaml(const QualityReport& q) {
  YAML::Node root;
  root["schema"]  = q.schema;
  root["status"]  = quality_status_name(q.status);
  root["profile"] = q.profile;
  YAML::Node metrics;
  for (const auto& [k, v] : q.metrics) metrics[k] = v;
  root["metrics"] = metrics;
  YAML::Node warns{YAML::NodeType::Sequence};
  for (const auto& w : q.warnings) warns.push_back(w);
  root["warnings"] = warns;
  YAML::Node rej{YAML::NodeType::Sequence};
  for (const auto& r : q.rejections) {
    YAML::Node item;
    item["code"]   = r.code;
    item["reason"] = r.reason;
    rej.push_back(item);
  }
  root["rejections"] = rej;
  if (!q.target_detection.empty()) {
    YAML::Node td;
    for (const auto& [k, v] : q.target_detection) td[k] = v;
    root["target_detection"] = td;
  }
  return root;
}

}  // namespace

Expected<std::string> save_imu_noise_result_to_string(const ImuNoiseResult& result) {
  return emit(imu_noise_result_to_yaml(result));
}

Status save_imu_noise_result_to_file(const ImuNoiseResult& result,
                                     const std::string&    path) {
  auto txt = save_imu_noise_result_to_string(result);
  if (!txt.ok()) return txt.error();
  return write_file(path, txt.value());
}

Expected<std::string> save_quality_report_to_string(const QualityReport& report) {
  return emit(quality_report_to_yaml(report));
}

Status save_quality_report_to_file(const QualityReport& report,
                                   const std::string&   path) {
  auto txt = save_quality_report_to_string(report);
  if (!txt.ok()) return txt.error();
  return write_file(path, txt.value());
}

Expected<std::string> save_diagnostics_to_string(const Diagnostics& d) {
  YAML::Node root;
  root["schema"] = d.schema;
  root["run_id"] = d.run_id;
  root["has_imu"]    = d.has_imu;
  root["has_camera"] = d.has_camera;
  if (d.has_imu)    root["imu"]    = imu_diagnostics_to_yaml(d.imu);
  if (d.has_camera) root["camera"] = camera_diagnostics_to_yaml(d.camera);

  YAML::Node notes{YAML::NodeType::Sequence};
  for (const auto& nt : d.notes) notes.push_back(nt);
  root["notes"] = notes;

  return emit(root);
}

Status save_diagnostics_to_file(const Diagnostics& d, const std::string& path) {
  auto txt = save_diagnostics_to_string(d);
  if (!txt.ok()) return txt.error();
  return write_file(path, txt.value());
}

}  // namespace mscal::io
