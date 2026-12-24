// Exports: calibration JSON (with provenance), Kalibr-style camchain YAML, and a
// self-contained HTML report. HTML is the report source; PDF is produced externally.

#include <yaml-cpp/yaml.h>

#include <cstdio>
#include <fstream>
#include <sstream>

#include "mscal/core/fs.hpp"
#include "mscal/core/time.hpp"
#include "mscal/core/version.hpp"
#include "mscal/data/dataset_reader.hpp"
#include "mscal/engine/capture.hpp"
#include "mscal/engine/engine.hpp"
#include "mscal/engine/evidence.hpp"
#include "mscal/engine/workflow.hpp"
#include "mscal/targets/target.hpp"

namespace mscal::engine {
namespace {

std::string base64(const std::string& in) {
  static const char* tbl = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  std::string out;
  out.reserve((in.size() + 2) / 3 * 4);
  std::size_t i = 0;
  for (; i + 2 < in.size(); i += 3) {
    const auto n = (static_cast<unsigned char>(in[i]) << 16) | (static_cast<unsigned char>(in[i + 1]) << 8) |
                   static_cast<unsigned char>(in[i + 2]);
    out += tbl[(n >> 18) & 63];
    out += tbl[(n >> 12) & 63];
    out += tbl[(n >> 6) & 63];
    out += tbl[n & 63];
  }
  if (i + 1 == in.size()) {
    const auto n = static_cast<unsigned char>(in[i]) << 16;
    out += tbl[(n >> 18) & 63];
    out += tbl[(n >> 12) & 63];
    out += "==";
  } else if (i + 2 == in.size()) {
    const auto n = (static_cast<unsigned char>(in[i]) << 16) | (static_cast<unsigned char>(in[i + 1]) << 8);
    out += tbl[(n >> 18) & 63];
    out += tbl[(n >> 12) & 63];
    out += tbl[(n >> 6) & 63];
    out += '=';
  }
  return out;
}

std::string esc(const std::string& s) {
  std::string o;
  for (char c : s) {
    switch (c) {
      case '<': o += "&lt;"; break;
      case '>': o += "&gt;"; break;
      case '&': o += "&amp;"; break;
      case '"': o += "&quot;"; break;
      default: o += c;
    }
  }
  return o;
}

std::string num(const Json& j) {
  if (j.is_null()) return "—";
  if (j.is_number_float()) {
    char b[32];
    std::snprintf(b, sizeof(b), "%.6g", j.get<double>());
    return b;
  }
  return esc(j.dump());
}

// Kalibr camchain: `intrinsics` (a camera_intrinsics result, may be null) and, for camchain-imucam, the
// camera-IMU extrinsic and time shift (a camera_imu result, may be null). Full double precision.
std::string camchain_yaml(const Json& intrinsics, const Json& camera_imu = nullptr) {
  YAML::Emitter y;
  y.SetDoublePrecision(17);
  y << YAML::BeginMap << YAML::Key << "cam0" << YAML::Value << YAML::BeginMap;
  if (!camera_imu.is_null()) {
    const Json& T = camera_imu.at("T_cam_imu");
    y << YAML::Key << "T_cam_imu" << YAML::Value << YAML::BeginSeq;
    for (std::size_t r = 0; r < 3; ++r) {
      y << YAML::Flow << std::vector<double>{T["rotation"][r][0].get<double>(), T["rotation"][r][1].get<double>(),
                                             T["rotation"][r][2].get<double>(), T["translation"][r].get<double>()};
    }
    y << YAML::Flow << std::vector<double>{0.0, 0.0, 0.0, 1.0} << YAML::EndSeq;
    y << YAML::Key << "timeshift_cam_imu" << YAML::Value << camera_imu.value("timeshift_cam_imu_s", 0.0);
  }
  if (!intrinsics.is_null()) {
    const std::string model = intrinsics.value("model", "");
    const Json& in = intrinsics.at("intrinsics");
    y << YAML::Key << "camera_model" << YAML::Value << "pinhole";
    y << YAML::Key << "intrinsics" << YAML::Value << YAML::Flow
      << std::vector<double>{in["fx"].get<double>(), in["fy"].get<double>(), in["cx"].get<double>(), in["cy"].get<double>()};
    y << YAML::Key << "distortion_model" << YAML::Value << (model == "pinhole-equi" ? "equidistant" : "radtan");
    y << YAML::Key << "distortion_coeffs" << YAML::Value << YAML::Flow
      << intrinsics.at("distortion").at("coefficients").get<std::vector<double>>();
    y << YAML::Key << "resolution" << YAML::Value << YAML::Flow
      << std::vector<int>{intrinsics.at("width").get<int>(), intrinsics.at("height").get<int>()};
  }
  y << YAML::EndMap << YAML::EndMap;
  return std::string("# Kalibr-style camchain written by mscal ") + kVersion +
         (camera_imu.is_null() ? "" : "\n# p_cam = T_cam_imu * p_imu; t_imu = t_cam + timeshift_cam_imu [s]") + "\n" + y.c_str() + "\n";
}

// ROS camera_info / camera_calibration YAML (ost.yaml): plumb_bob (radtan, k3 = 0 when not estimated) or
// equidistant. Rectification identity and projection = K (no stereo rectification).
std::string ros_camera_info_yaml(const Json& result, const std::string& camera_name) {
  const Json& in = result.at("intrinsics");
  auto coeffs = result.at("distortion").at("coefficients").get<std::vector<double>>();
  const bool equi = result.value("model", "") == "pinhole-equi";
  if (!equi && coeffs.size() == 4) coeffs.push_back(0.0);
  const double fx = in["fx"].get<double>(), fy = in["fy"].get<double>(), cx = in["cx"].get<double>(), cy = in["cy"].get<double>();
  std::ostringstream o;
  o.precision(17);
  auto mat = [&](const char* name, int rows, int cols, const std::vector<double>& d) {
    o << name << ":\n  rows: " << rows << "\n  cols: " << cols << "\n  data: [";
    for (std::size_t i = 0; i < d.size(); ++i) o << (i ? ", " : "") << d[i];
    o << "]\n";
  };
  o << "# ROS camera_info written by mscal " << kVersion << "\n";
  o << "image_width: " << result.value("width", 0) << "\nimage_height: " << result.value("height", 0) << "\n";
  o << "camera_name: " << camera_name << "\n";
  mat("camera_matrix", 3, 3, {fx, 0, cx, 0, fy, cy, 0, 0, 1});
  o << "distortion_model: " << (equi ? "equidistant" : "plumb_bob") << "\n";
  mat("distortion_coefficients", 1, static_cast<int>(coeffs.size()), coeffs);
  mat("rectification_matrix", 3, 3, {1, 0, 0, 0, 1, 0, 0, 0, 1});
  mat("projection_matrix", 3, 4, {fx, 0, cx, 0, 0, fy, cy, 0, 0, 0, 1, 0});
  return o.str();
}

// KITTI raw calibration text (calib_velo_to_cam.txt / calib_imu_to_velo.txt): p_to = R p_from + T.
std::string kitti_rt(const Json& T, const std::string& what) {
  std::ostringstream o;
  o.precision(17);
  o << "calib_time: " << utc_now_iso8601() << " (written by mscal " << kVersion << ": " << what << ")\nR:";
  for (std::size_t r = 0; r < 3; ++r) {
    for (std::size_t c = 0; c < 3; ++c) o << " " << T["rotation"][r][c].get<double>();
  }
  o << "\nT:";
  for (std::size_t r = 0; r < 3; ++r) o << " " << T["translation"][r].get<double>();
  o << "\n";
  return o.str();
}

// OpenCV FileStorage-compatible camera file (cv::FileStorage reads it with K, D, image size).
std::string opencv_yaml(const Json& result) {
  const Json& in = result.at("intrinsics");
  const auto coeffs = result.at("distortion").at("coefficients").get<std::vector<double>>();
  std::ostringstream o;
  o.precision(17);
  o << "%YAML:1.0\n---\n";
  o << "# camera model: " << result.value("model", "") << " (" << result["distortion"].value("model", "")
    << "); for pinhole-equi use cv::fisheye with D\n";
  o << "image_width: " << result.value("width", 0) << "\nimage_height: " << result.value("height", 0) << "\n";
  o << "distortion_model: " << result["distortion"].value("model", "") << "\n";  // radtan | equidistant (read back by mscal)
  o << "K: !!opencv-matrix\n   rows: 3\n   cols: 3\n   dt: d\n   data: [ " << in["fx"].get<double>() << ", 0., "
    << in["cx"].get<double>() << ", 0., " << in["fy"].get<double>() << ", " << in["cy"].get<double>()
    << ", 0., 0., 1. ]\n";
  o << "D: !!opencv-matrix\n   rows: 1\n   cols: " << coeffs.size() << "\n   dt: d\n   data: [ ";
  for (std::size_t i = 0; i < coeffs.size(); ++i) o << (i ? ", " : "") << coeffs[i];
  o << " ]\n";
  return o.str();
}

}  // namespace

Result<ExportResult> Engine::export_slot(const std::string& slot_key, const ExportOptions& opts) {
  for (const auto& s : active_slots(true)) {
    if (s.slot_key == slot_key) return export_impl(s.run, &s.validation, &s.active, s.reasons, describe_slot(*this, s).label, opts);
  }
  return make_error("export.no_active", "no Active result for slot '" + slot_key + "'");
}

Result<ExportResult> Engine::export_run(const std::string& run_id, const std::string& validation_id,
                                        const ExportOptions& opts) {
  auto r = store_->run(run_id);
  if (!r.ok()) return r.error();
  model::Validation v;
  const model::Validation* vp = nullptr;
  if (!validation_id.empty()) {
    auto vr = store_->validation(validation_id);
    if (!vr.ok()) return vr.error();
    v = vr.value();
    vp = &v;
  }
  std::vector<std::string> reasons = {"not the Active result (diagnostic export)"};
  for (const auto& s : active_slots(true)) {
    if (s.active.run_id == run_id) return export_impl(s.run, &s.validation, &s.active, s.reasons, describe_slot(*this, s).label, opts);
  }
  return export_impl(r.value(), vp, nullptr, reasons, "Not adopted", opts);
}

Result<ExportResult> Engine::export_impl(const model::Run& run, const model::Validation* val,
                                         const model::AdoptionEvent* active,
                                         const std::vector<std::string>& reasons_in, const std::string& state_label,
                                         const ExportOptions& opts) {
  ExportResult res;
  res.reasons = reasons_in;
  if (run.status != model::RunStatus::Succeeded) res.reasons.push_back("run status is " + model::to_string(run.status));
  if (!val) res.reasons.push_back("no validation selected");
  else if (val->outcome != model::Outcome::Passed) res.reasons.push_back("validation outcome is " + model::to_string(val->outcome));
  // A formal export states that these are the sealed records. It carries their content hashes, so a
  // record that no longer hashes to the one it holds must not go out as formal; it is still exported,
  // as a diagnostic, with the reason in the report.
  for (const auto& problem : seal_problems(run, val)) res.reasons.push_back(problem);
  res.formal = active != nullptr && res.reasons.empty();

  const std::string stamp = utc_now_iso8601().substr(0, 19);
  std::string safe = stamp;
  for (char& c : safe) if (c == ':') c = '-';
  res.dir = opts.out_dir.empty() ? store_->exports_dir() / (safe + "_" + run.kind) : opts.out_dir;
  std::error_code ec;
  fs::create_directories(res.dir, ec);
  if (ec) return make_error("io.error", "cannot create export dir '" + res.dir.string() + "'");

  const auto ws = store_->workspace();
  Json sensors = Json::array();
  for (const auto& id : run.sensors) {
    auto s = find_sensor(id);
    if (s.ok()) sensors.push_back({{"id", s.value().id}, {"name", s.value().name}, {"frame_id", s.value().frame_id},
                                   {"model", s.value().model}});
  }
  Json datasets = Json::array();
  for (const auto& d : run.datasets) {
    auto rec = store_->dataset(d.dataset_id);
    datasets.push_back({{"id", d.dataset_id}, {"name", rec.ok() ? rec.value().name : ""},
                        {"path", rec.ok() ? rec.value().path : ""}, {"fingerprint", d.fingerprint}});
  }
  // Inputs with their provenance: an Active result (run, validation) or an external parameter
  // set (never solved by mscal: its source and frame conventions are carried along).
  Json inputs = Json::array();
  for (const auto& in : run.inputs) {
    Json i = {{"name", in.name}, {"source", in.source}, {"values_sha256", in.values_sha256}};
    if (in.source == "external") {
      i["external_id"] = in.external_id;
      i["external_revision"] = in.external_revision;
      if (auto p = store_->parameters(in.external_id); p.ok()) {
        i["parameter_set"] = {{"name", p.value().name}, {"source", p.value().source}, {"frames", p.value().frames},
                              {"content_sha256", p.value().content_sha256}};
      }
    } else {
      i["slot_key"] = in.slot_key;
      i["run_id"] = in.run_id;
      i["validation_id"] = in.validation_id;
      if (in.area_of_use.is_object()) i["area_of_use"] = in.area_of_use;  // where the input was validated for use
    }
    inputs.push_back(std::move(i));
  }
  Json doc = {
      // v2 (2026-10-29): accuracy_acceptance, validation.quality. v3 (2026-11-04): status "candidate" (was
      // "formal_checks_only") for kinds whose accuracy is not accepted; validation.area_of_use. v1/v2 still read.
      {"schema", "mscal.calibration_export.v3"},
      {"status", res.formal ? "formal" : "diagnostic"},
      {"state", state_label},  // as the Workflow page, Status tab and `mscal status` show it
      {"reasons", res.reasons},
      {"exported_at", utc_now_iso8601()},
      {"software_version", kVersion},
      {"workspace", {{"id", ws.id}, {"name", ws.name}, {"kind", model::to_string(ws.kind)}}},
      {"kind", run.kind},
      {"sensors", sensors},
      {"result", run.result},
      {"provenance",
       {{"run_id", run.id}, {"run_content_sha256", run.content_sha256}, {"task_id", run.task_id},
        {"task_revision", run.task_revision}, {"algorithm", {{"id", run.algorithm_id}, {"version", run.algorithm_version}}},
        {"settings", run.settings}, {"datasets", datasets}, {"inputs", inputs}, {"selection", run.selection}}}};
  if (val) {
    doc["validation"] = {{"id", val->id}, {"mode", model::to_string(val->mode)},
                         {"validator", {{"id", val->validator_id}, {"version", val->validator_version}}},
                         {"acceptance_revision", val->acceptance_revision}, {"outcome", model::to_string(val->outcome)},
                         {"checks", val->checks}, {"content_sha256", val->content_sha256}};
    if (val->data.contains("quality")) doc["validation"]["quality"] = val->data["quality"];
    if (val->data.contains("area_of_use")) doc["validation"]["area_of_use"] = val->data["area_of_use"];  // intrinsics 1.2
  }
  if (active) doc["adoption"] = {{"seq", active->seq}, {"at", active->at}, {"actor", active->actor}};
  // What a passed validation of this kind does not establish (e.g. accuracy not formally accepted).
  const auto standing = result_standing(*this, run, val);
  const std::string& caution = standing.caution;
  if (!standing.accuracy_acceptance.is_null()) doc["accuracy_acceptance"] = standing.accuracy_acceptance;
  if (!caution.empty()) doc["caution"] = caution;
  if (!caution.empty() && res.formal) {
    doc["status"] = "candidate";  // never "formal" for a kind whose accuracy is not accepted (owner, 2026-11-04)
    res.accuracy_limitation = caution;
  }

  // Text exports of a cautioned kind say so in the file itself (KITTI readers skip non-numeric lines).
  const std::string acc_line = caution.empty() ? "" : "accuracy_acceptance: not_accepted (candidate result, checks only; caution in calibration.json)\n";
  const std::string acc_comment = caution.empty() ? "" : "# CANDIDATE RESULT - ACCURACY NOT FORMALLY ACCEPTED (checks only): " + caution + "\n";
  if (opts.json) {
    MSCAL_TRY(write_file_atomic(res.dir / "calibration.json", doc.dump(2) + "\n"));
    res.files.push_back(res.dir / "calibration.json");
  }
  if (opts.yaml && run.kind == "imu_noise" && run.result.contains("kalibr")) {
    const Json& k = run.result["kalibr"];
    std::ostringstream y;
    y.precision(17);
    y << "# Kalibr-style IMU noise parameters written by mscal " << kVersion << "\n"
      << "# Values are Allan-variance estimates (maximum over axes), NOT inflated.\n"
      << "# Kalibr users commonly inflate them (e.g. noise x2, random walk x10) for real motion.\n";
    {  // separate quality of the two (validator 1.1)
      const Json q = val && val->data.contains("quality") ? val->data["quality"] : Json();
      const bool wn = q.is_object() && q["white_noise"].value("reliable", false);
      const bool rw = q.is_object() && q["random_walk"].value("reliable", false);
      y << "# noise_density (white noise): " << (q.is_object() ? (wn ? "reliable" : "NOT reliable") : "not assessed") << "\n"
        << "# random_walk: " << (q.is_object() ? (rw ? "reliable" : "NOT ESTABLISHED (unstable or too little data)") : "not assessed")
        << "\n";
      if (q.is_object() && !rw) {
        for (const auto& r : q["random_walk"].value("reasons", Json::array())) y << "#   " << r.get<std::string>() << "\n";
      }
    }
    y
      << "accelerometer_noise_density: " << k.value("accelerometer_noise_density", 0.0) << "  # [m/s^2/sqrt(Hz)]\n"
      << "accelerometer_random_walk: " << k.value("accelerometer_random_walk", 0.0) << "  # [m/s^3/sqrt(Hz)]\n"
      << "gyroscope_noise_density: " << k.value("gyroscope_noise_density", 0.0) << "  # [rad/s/sqrt(Hz)]\n"
      << "gyroscope_random_walk: " << k.value("gyroscope_random_walk", 0.0) << "  # [rad/s^2/sqrt(Hz)]\n";
    const double rate = run.result.value("data", Json::object()).value("sample_rate_hz", 0.0);
    if (rate > 0) y << "update_rate: " << rate << "  # [Hz]\n";
    else y << "# update_rate: unknown (set it to the IMU rate for Kalibr)\n";
    MSCAL_TRY(write_file_atomic(res.dir / "imu.yaml", y.str()));
    res.files.push_back(res.dir / "imu.yaml");
  }
  if (opts.yaml && run.kind == "camera_intrinsics" && run.result.contains("intrinsics")) {
    // The area the validation covered (validator 1.2), as a trailing comment (OpenCV YAML must start with %YAML).
    std::string area;
    if (val && val->data.contains("area_of_use")) {
      const Json& a = val->data["area_of_use"];
      char b[240];
      std::snprintf(b, sizeof(b), "# validated within r <= %.0f px of the principal point (%s); not validated beyond\n",
                    a.value("radius_px", 0.0), a.value("source", std::string("area of use")).c_str());
      area = b;
    }
    // Kalibr radtan has 4 coefficients; a 5-coefficient (k3) result is OpenCV-only.
    if (run.result["distortion"]["coefficients"].size() == 4) {
      MSCAL_TRY(write_file_atomic(res.dir / "camchain.yaml", camchain_yaml(run.result) + area));
      res.files.push_back(res.dir / "camchain.yaml");
    }
    MSCAL_TRY(write_file_atomic(res.dir / "opencv_camera.yaml", opencv_yaml(run.result) + area));
    res.files.push_back(res.dir / "opencv_camera.yaml");
    const std::string camera_name = sensors.empty() ? "camera" : sensors[0].value("name", "camera");
    MSCAL_TRY(write_file_atomic(res.dir / "camera_info.yaml", ros_camera_info_yaml(run.result, camera_name) + area));
    res.files.push_back(res.dir / "camera_info.yaml");
  }
  if (opts.yaml && run.kind == "camera_imu" && run.result.contains("T_cam_imu")) {
    // Kalibr camchain-imucam: the extrinsic and time shift with the camera intrinsics the run used (when
    // Kalibr can represent them: 4 distortion coefficients).
    Json intrinsics = nullptr;
    std::string area;  // where the intrinsics were used (camera_imu >= 1.2), as a trailing comment
    for (const auto& in : run.inputs) {
      if (in.name == "intrinsics" && in.values.contains("intrinsics") &&
          in.values["distortion"]["coefficients"].size() == 4) {
        intrinsics = in.values;
      }
    }
    if (run.diagnostics.contains("intrinsics_area_of_use")) {
      const Json& a = run.diagnostics["intrinsics_area_of_use"];
      const std::string src = a.value("source", std::string("none"));
      char b[260];
      if (src == "none") std::snprintf(b, sizeof(b), "# intrinsics: no validated area of use; corners out to %.0f px used\n",
                                       a.value("max_corner_radius_used_px", 0.0));
      else std::snprintf(b, sizeof(b), "# intrinsics used within r <= %.0f px of the principal point (%s); corners beyond were not used\n",
                         a.value("radius_px", 0.0), src.c_str());
      area = b;
    }
    if (const std::string t = data::stream_times_note(run.diagnostics); !t.empty()) {
      area += "# timeshift_cam_imu: " + t + "\n";
    }
    if (const std::string print = targets::print_note(run.diagnostics); !print.empty()) area += "# " + print + "\n";
    MSCAL_TRY(write_file_atomic(res.dir / "camchain-imucam.yaml", camchain_yaml(intrinsics, run.result) + area));
    res.files.push_back(res.dir / "camchain-imucam.yaml");
  }
  if (opts.yaml && run.kind == "lidar_camera" && run.result.contains("T_cam_lidar")) {
    MSCAL_TRY(write_file_atomic(res.dir / "calib_velo_to_cam.txt",
                                kitti_rt(run.result["T_cam_lidar"], "T_cam_lidar, p_cam = R p_lidar + T, metres") + acc_line));
    res.files.push_back(res.dir / "calib_velo_to_cam.txt");
  }
  if (opts.yaml && run.kind == "lidar_imu" && run.result.contains("T_lidar_imu")) {
    MSCAL_TRY(write_file_atomic(res.dir / "calib_imu_to_velo.txt",
                                kitti_rt(run.result["T_lidar_imu"], "T_lidar_imu, p_lidar = R p_imu + T, metres; time shift in lidar_imu.yaml") +
                                    acc_line));
    res.files.push_back(res.dir / "calib_imu_to_velo.txt");
  }
  if (opts.yaml && run.kind == "camera_imu" && run.result.contains("T_cam_imu")) {
    const Json& T = run.result["T_cam_imu"];
    std::ostringstream y;
    y.precision(17);
    y << "# Camera-IMU extrinsic written by mscal " << kVersion << " (Kalibr camchain conventions)\n"
      << "# p_cam = T_cam_imu * p_imu; t_imu = t_cam + timeshift_cam_imu\n"
      << "T_cam_imu:\n";
    for (int r = 0; r < 3; ++r) {
      y << "  - [" << T["rotation"][static_cast<std::size_t>(r)][0].get<double>() << ", "
        << T["rotation"][static_cast<std::size_t>(r)][1].get<double>() << ", " << T["rotation"][static_cast<std::size_t>(r)][2].get<double>()
        << ", " << T["translation"][static_cast<std::size_t>(r)].get<double>() << "]\n";
    }
    y << "  - [0.0, 0.0, 0.0, 1.0]\n"
      << "timeshift_cam_imu: " << run.result.value("timeshift_cam_imu_s", 0.0) << "\n";
    MSCAL_TRY(write_file_atomic(res.dir / "camera_imu.yaml", y.str()));
    res.files.push_back(res.dir / "camera_imu.yaml");
  }
  if (opts.yaml && run.kind == "lidar_camera" && run.result.contains("T_cam_lidar")) {
    const Json& T = run.result["T_cam_lidar"];
    std::ostringstream y;
    y.precision(17);
    y << "# LiDAR-camera extrinsic written by mscal " << kVersion << "\n" << acc_comment
      << "# p_cam = T_cam_lidar * p_lidar (same direction as KITTI calib_velo_to_cam R|T)\n"
      << "T_cam_lidar:\n";
    for (int r = 0; r < 3; ++r) {
      y << "  - [" << T["rotation"][static_cast<std::size_t>(r)][0].get<double>() << ", "
        << T["rotation"][static_cast<std::size_t>(r)][1].get<double>() << ", " << T["rotation"][static_cast<std::size_t>(r)][2].get<double>()
        << ", " << T["translation"][static_cast<std::size_t>(r)].get<double>() << "]\n";
    }
    y << "  - [0.0, 0.0, 0.0, 1.0]\n";
    MSCAL_TRY(write_file_atomic(res.dir / "lidar_camera.yaml", y.str()));
    res.files.push_back(res.dir / "lidar_camera.yaml");
  }
  if (opts.yaml && run.kind == "lidar_imu" && run.result.contains("T_lidar_imu")) {
    std::ostringstream y;
    y.precision(17);
    y << "# LiDAR-IMU extrinsic written by mscal " << kVersion << "\n" << acc_comment
      << "# p_lidar = T_lidar_imu * p_imu; T_imu_lidar = inverse (LiDAR pose in the IMU frame)\n"
      << "# t_imu = t_lidar + timeshift_lidar_imu\n";
    // The inverse is computed here (not read), so it always matches T_lidar_imu, also for imported results.
    const Json& F = run.result["T_lidar_imu"];
    Json inv = {{"rotation", Json::array()}, {"translation", Json::array()}};
    for (std::size_t r = 0; r < 3; ++r) {
      inv["rotation"].push_back({F["rotation"][0][r], F["rotation"][1][r], F["rotation"][2][r]});
    }
    for (std::size_t r = 0; r < 3; ++r) {
      double t = 0;
      for (std::size_t c = 0; c < 3; ++c) t -= F["rotation"][c][r].get<double>() * F["translation"][c].get<double>();
      inv["translation"].push_back(t);
    }
    for (const auto& [name, T] : std::vector<std::pair<const char*, Json>>{{"T_lidar_imu", F}, {"T_imu_lidar", inv}}) {
      y << name << ":\n";
      for (std::size_t r = 0; r < 3; ++r) {
        y << "  - [" << T["rotation"][r][0].get<double>() << ", " << T["rotation"][r][1].get<double>() << ", "
          << T["rotation"][r][2].get<double>() << ", " << T["translation"][r].get<double>() << "]\n";
      }
      y << "  - [0.0, 0.0, 0.0, 1.0]\n";
    }
    y << "timeshift_lidar_imu: " << run.result.value("timeshift_lidar_imu_s", 0.0) << "\n";
    MSCAL_TRY(write_file_atomic(res.dir / "lidar_imu.yaml", y.str()));
    res.files.push_back(res.dir / "lidar_imu.yaml");
  }
  // An input from outside that says nothing of its accuracy changes nothing here, but the reader is told.
  if (!standing.input_note.empty()) {
    for (const auto& file : res.files) {
      if (file.extension() != ".yaml") continue;
      std::ifstream in(file, std::ios::binary);
      const std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
      MSCAL_TRY(write_file_atomic(file, text + "# " + standing.input_note + "\n"));
    }
  }
  // A text file travels without its calibration.json, so each one of a candidate says so itself (KI-46).
  if (!acc_comment.empty()) {
    for (const auto& file : res.files) {
      if (file.extension() != ".yaml") continue;
      std::ifstream in(file, std::ios::binary);
      const std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
      if (text.find(acc_comment) == std::string::npos) MSCAL_TRY(write_file_atomic(file, text + acc_comment));
    }
  }
  if (opts.html) {
    std::ostringstream h;
    h << "<!doctype html><html lang=\"en\"><head><meta charset=\"utf-8\"><title>mscal calibration report</title>"
         "<style>body{font-family:system-ui,sans-serif;max-width:1000px;margin:24px auto;padding:0 16px;color:#222}"
         "table{border-collapse:collapse;margin:8px 0}td,th{border:1px solid #ccc;padding:4px 8px;text-align:left}"
         ".formal{background:#e6f4ea;border:1px solid #34a853;padding:8px}.diag{background:#fdecea;border:1px solid #d93025;padding:8px}"
         ".passed{color:#188038}.failed{color:#d93025}.skipped,.not_evaluated{color:#b06000}"
         ".information{color:#5f6368}img{max-width:100%;border:1px solid #ddd}"
         "</style></head><body>";
    h << "<h1>Calibration report: " << esc(run.kind) << "</h1>";
    if (res.formal && !standing.method_known) {
      h << "<div class=\"diag\"><b>Candidate result — " << kMethodNotKnown << ".</b> Active, validated and no open validity "
           "reasons, but this version of mscal does not have the method that made it and cannot say what its checks establish: for "
           "research and comparison, not a formally accepted calibration.</div>";
    } else if (res.formal && !standing.inputs_accepted) {
      h << "<div class=\"diag\"><b>Candidate result — accuracy not formally accepted.</b> Active, validated and no open "
           "validity reasons, but a result is at most as accepted as the calibrations it was computed with (see the caution "
           "below): for research and comparison, not a formally accepted calibration.</div>";
    } else if (res.formal && !caution.empty()) {
      h << "<div class=\"diag\"><b>Candidate result — accuracy not formally accepted.</b> Active, validated and no open "
           "validity reasons, but the checks of this kind cannot establish its accuracy (see the caution below): for "
           "research and comparison, not a formally accepted calibration.</div>";
    } else if (res.formal) {
      h << "<div class=\"formal\"><b>Formal result</b>: Active, validated, no open validity reasons.</div>";
    } else {
      h << "<div class=\"diag\"><b>Diagnostic output — not a formal calibration.</b><ul>";
      for (const auto& r : res.reasons) h << "<li>" << esc(r) << "</li>";
      h << "</ul></div>";
    }
    if (!caution.empty()) h << "<div class=\"diag\"><b>Caution</b>: " << esc(caution) << "</div>";
    if (!standing.input_note.empty()) h << "<p>" << esc(standing.input_note) << "</p>";
    h << "<h2>Sensor</h2><table><tr><th>Name</th><th>Frame</th><th>Model</th><th>ID</th></tr>";
    for (const auto& s : sensors) {
      h << "<tr><td>" << esc(s["name"]) << "</td><td>" << esc(s["frame_id"]) << "</td><td>" << esc(s["model"])
        << "</td><td><code>" << esc(s["id"]) << "</code></td></tr>";
    }
    h << "</table>";
    if (run.result.contains("gyro") && run.result.contains("accel")) {
      h << "<h2>Result</h2><p>Allan-variance noise coefficients (SI). N: white-noise density, K: rate random "
           "walk (bias random walk density), B: bias instability.</p><table><tr><th>Axis</th><th>N</th><th>K</th>"
           "<th>B</th><th>&tau;<sub>B</sub> [s]</th><th>Converted</th></tr>";
      for (const char* sensor : {"gyro", "accel"}) {
        const Json& u = run.result[sensor]["units"];
        for (const char* a : {"x", "y", "z"}) {
          const Json& ax = run.result[sensor]["axes"][a];
          std::string conv;
          for (auto it = ax["converted"].begin(); it != ax["converted"].end(); ++it) conv += it.key() + "=" + num(it.value()) + " ";
          h << "<tr><td>" << sensor << " " << a << "</td><td>" << num(ax["N"]) << " " << esc(u.value("N", "")) << "</td><td>"
            << num(ax["K"]) << " " << esc(u.value("K", "")) << "</td><td>" << num(ax["B"]) << " " << esc(u.value("B", ""))
            << "</td><td>" << num(ax["tau_B_s"]) << "</td><td>" << esc(conv) << "</td></tr>";
        }
      }
      const Json& dd = run.result["data"];
      h << "</table><p>Data: " << num(dd.value("duration_s", Json())) << " s at " << num(dd.value("sample_rate_hz", Json()))
        << " Hz, " << dd.value("samples", 0) << " samples.</p>";
    }
    if (run.result.contains("intrinsics")) {
      const Json& in = run.result["intrinsics"];
      h << "<h2>Result</h2><table><tr><th>Model</th><td>" << esc(run.result.value("model", "")) << "</td></tr>"
        << "<tr><th>Resolution</th><td>" << run.result.value("width", 0) << " × " << run.result.value("height", 0) << "</td></tr>"
        << "<tr><th>fx, fy</th><td>" << num(in["fx"]) << ", " << num(in["fy"]) << " px</td></tr>"
        << "<tr><th>cx, cy</th><td>" << num(in["cx"]) << ", " << num(in["cy"]) << " px</td></tr>"
        << "<tr><th>Distortion (" << esc(run.result["distortion"].value("model", "")) << ")</th><td>";
      const Json coeffs = run.result["distortion"].value("coefficients", Json::array());
      const Json order = run.result["distortion"].value("order", Json::array());  // absent in older/hand-made results
      for (std::size_t i = 0; i < coeffs.size(); ++i) {
        h << (i ? ", " : "") << esc(order.size() > i ? order[i].get<std::string>() : "") << "=" << num(coeffs[i]);
      }
      h << "</td></tr><tr><th>Reprojection RMS</th><td>" << num(run.result.value("rms_reprojection_px", Json()))
        << " px</td></tr>";
      if (const auto by_hand = chosen_by_hand(run.settings); !by_hand.empty()) h << "<tr><th>Pictures chosen by hand</th><td>" << by_hand << "</td></tr>";
      h << "</table>";
    }
    if (val) {
      h << "<h2>Validation</h2><p>Outcome: <b class=\"" << model::to_string(val->outcome) << "\">"
        << model::to_string(val->outcome) << "</b>"
        << (val->outcome != model::Outcome::Passed || caution.empty() ? std::string()
            : standing.method_known                             ? std::string(" — ") + kCheckedNotAccepted
                                                                : std::string(" — candidate result: ") + kMethodNotKnown)
        << " (" << model::to_string(val->mode) << ", acceptance revision "
        << val->acceptance_revision << ", validator " << esc(val->validator_id) << " " << esc(val->validator_version)
        << ")</p><table><tr><th>Check</th><th>Class</th><th>Value</th><th>Threshold</th><th>Status</th><th>Note</th></tr>";
      for (const auto& c : val->checks) {
        h << "<tr><td>" << esc(c.title) << "</td><td>" << model::to_string(c.check_class) << (c.enabled ? "" : " (off)")
          << "</td><td>" << num(c.value) << " " << esc(c.unit) << "</td><td>" << esc(c.comparator) << " " << num(c.threshold)
          << "</td><td class=\"" << model::status_text(c) << "\">" << model::status_text(c) << "</td><td>"
          << esc(c.reason) << "</td></tr>";
      }
      h << "</table>";
    }
    h << "<h2>Evidence</h2>";
    for (const auto& a : run.artifacts) {
      if (a.path.size() < 4 || a.path.substr(a.path.size() - 4) != ".png") continue;
      auto bytes = read_file(store_->run_dir(run.id) / a.path);
      if (!bytes.ok()) continue;
      h << "<h3>" << esc(a.description) << "</h3><img alt=\"" << esc(a.description) << "\" src=\"data:image/png;base64,"
        << base64(bytes.value()) << "\">";
    }
    h << "<h2>Provenance</h2><table>"
      << "<tr><th>Run</th><td><code>" << esc(run.id) << "</code> (" << esc(run.started_at) << " → " << esc(run.finished_at) << ")</td></tr>"
      << "<tr><th>Run content hash</th><td><code>" << esc(run.content_sha256) << "</code></td></tr>"
      << "<tr><th>Algorithm</th><td>" << esc(run.algorithm_id) << " " << esc(run.algorithm_version) << "</td></tr>"
      << "<tr><th>Task</th><td><code>" << esc(run.task_id) << "</code> revision " << run.task_revision << "</td></tr>";
    for (const auto& d : datasets) {
      h << "<tr><th>Dataset</th><td>" << esc(d["name"]) << " — <code>" << esc(d["path"]) << "</code><br>fingerprint <code>"
        << esc(d["fingerprint"]) << "</code></td></tr>";
    }
    if (const std::string t = data::stream_times_note(run.diagnostics); !t.empty()) {
      h << "<tr><th>Clocks</th><td>" << esc(t) << "</td></tr>";
    }
    if (const std::string print = targets::print_note(run.diagnostics); !print.empty()) {
      h << "<tr><th>Board</th><td>" << esc(print) << "</td></tr>";
    }
    for (const auto& n : corner_notes(*store_, run, val)) h << "<tr><th>Note</th><td>" << esc(n) << "</td></tr>";
    for (const auto& i : inputs) {
      h << "<tr><th>Input " << esc(i["name"]) << "</th><td>";
      if (i["source"] == "external") {
        const Json ps = i.value("parameter_set", Json::object());
        const Json src = ps.value("source", Json::object());
        h << "<b>external parameters</b> (not solved by mscal) <code>" << esc(i["external_id"]) << "</code> "
          << esc(ps.value("name", "")) << "<br>source: " << esc(src.value("type", "")) << " — "
          << esc(src.value("description", "")) << "<br>file <code>" << esc(src.value("file", "")) << "</code> ("
          << esc(src.value("format", "")) << " " << esc(src.value("selector", "")) << "), sha256 <code>"
          << esc(src.value("file_sha256", "")) << "</code><br>frames: " << esc(ps.value("frames", Json::object()).dump());
      } else {
        h << "Active result <code>" << esc(i["run_id"]) << "</code>, validation <code>" << esc(i["validation_id"]) << "</code>";
      }
      h << "</td></tr>";
    }
    if (active) h << "<tr><th>Adopted</th><td>" << esc(active->at) << " by " << esc(active->actor) << " (event " << active->seq << ")</td></tr>";
    h << "<tr><th>Settings</th><td><pre>" << esc(run.settings.dump(2)) << "</pre></td></tr></table>";
    h << "<p style=\"color:#888\">Generated by mscal " << kVersion << " at " << esc(utc_now_iso8601())
      << ". PDF: print this page or convert with an external renderer.</p></body></html>\n";
    MSCAL_TRY(write_file_atomic(res.dir / "report.html", h.str()));
    res.files.push_back(res.dir / "report.html");
  }
  return res;
}

}  // namespace mscal::engine
