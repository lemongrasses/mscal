#include "param_formats.hpp"

#include <yaml-cpp/yaml.h>

#include <fstream>
#include <map>
#include <sstream>
#include <vector>

namespace mscal::engine::detail {
namespace {

using model::Json;

// "KEY: v1 v2 ..." lines (KITTI calibration text files).
Result<std::map<std::string, std::vector<double>>> read_kitti(const std::filesystem::path& file) {
  std::ifstream in(file);
  if (!in) return make_error("params.io", "cannot read '" + file.string() + "'");
  std::map<std::string, std::vector<double>> out;
  std::string line;
  while (std::getline(in, line)) {
    const auto colon = line.find(':');
    if (colon == std::string::npos) continue;
    std::istringstream vs(line.substr(colon + 1));
    std::vector<double> v;
    double x = 0;
    while (vs >> x) v.push_back(x);
    if (vs.fail() && !vs.eof()) continue;  // non-numeric value (e.g. calib_time)
    out[line.substr(0, colon)] = v;
  }
  return out;
}

Json rows3(const std::vector<double>& m, std::size_t stride) {
  Json R = Json::array();
  for (std::size_t r = 0; r < 3; ++r) R.push_back({m[r * stride], m[r * stride + 1], m[r * stride + 2]});
  return R;
}

Json camera_values(const std::string& model, int w, int h, double fx, double fy, double cx, double cy,
                   const std::vector<double>& dist) {
  const bool equi = model == "pinhole-equi";
  return {{"model", model},
          {"width", w},
          {"height", h},
          {"intrinsics", {{"fx", fx}, {"fy", fy}, {"cx", cx}, {"cy", cy}}},
          {"distortion",
           {{"model", equi ? "equidistant" : "radtan"},
            {"coefficients", dist},
            {"order", equi ? Json::array({"k1", "k2", "k3", "k4"})
                           : (dist.size() == 5 ? Json::array({"k1", "k2", "p1", "p2", "k3"})
                                               : Json::array({"k1", "k2", "p1", "p2"}))}}}};
}

Result<ParsedParameters> kitti_cam_to_cam(const std::filesystem::path& file, const std::string& kind, std::string sel) {
  if (kind != "camera_intrinsics") return make_error("params.kind", "kitti_cam_to_cam provides camera_intrinsics");
  if (sel.empty()) sel = "00";
  auto k = read_kitti(file);
  if (!k.ok()) return k.error();
  const auto& m = k.value();
  const auto get = [&](const std::string& key, std::size_t n) -> Result<std::vector<double>> {
    const auto it = m.find(key);
    if (it == m.end() || it->second.size() != n) return make_error("params.format", key + " missing or not " + std::to_string(n) + " numbers");
    return it->second;
  };
  auto S = get("S_" + sel, 2);
  if (!S.ok()) return S.error();
  auto K = get("K_" + sel, 9);
  if (!K.ok()) return K.error();
  auto D = get("D_" + sel, 5);
  if (!D.ok()) return D.error();
  ParsedParameters p;
  p.selector = sel;
  p.values = camera_values("pinhole-radtan", static_cast<int>(S.value()[0]), static_cast<int>(S.value()[1]), K.value()[0],
                           K.value()[4], K.value()[2], K.value()[5], D.value());
  p.frames = {{"image", "unrectified image_" + sel + " (" + std::to_string(static_cast<int>(S.value()[0])) + "x" +
                            std::to_string(static_cast<int>(S.value()[1])) + ", S_" + sel + "), before rectification"},
              {"intrinsics", "K_" + sel + ", D_" + sel + " (k1 k2 p1 p2 k3, OpenCV order)"},
              {"not_applicable", "R_rect / P_rect (rectified images) are not part of this set"}};
  return p;
}

Result<ParsedParameters> kitti_velo_to_cam(const std::filesystem::path& file, const std::string& kind) {
  if (kind != "lidar_camera") return make_error("params.kind", "kitti_velo_to_cam provides lidar_camera");
  auto k = read_kitti(file);
  if (!k.ok()) return k.error();
  const auto& m = k.value();
  const auto R = m.find("R"), T = m.find("T");
  if (R == m.end() || R->second.size() != 9 || T == m.end() || T->second.size() != 3) {
    return make_error("params.format", "R (9 numbers) and T (3 numbers) expected");
  }
  ParsedParameters p;
  p.values = {{"T_cam_lidar", {{"rotation", rows3(R->second, 3)}, {"translation", T->second}}},
              {"conventions", {{"T_cam_lidar", "p_cam = R * p_lidar + t (KITTI calib_velo_to_cam: velodyne -> camera)"}}}};
  p.frames = {{"T_cam_lidar", "p_cam0 = R p_velodyne + T; cam0 = unrectified camera 00 (devkit: (R|T)_velo_to_cam, "
                              "R_rect_00 is a separate step for rectified images)"}};
  return p;
}

Result<ParsedParameters> kalibr_camchain(const std::filesystem::path& file, const std::string& kind, std::string sel) {
  if (sel.empty()) sel = "cam0";
  YAML::Node root;
  try {
    root = YAML::LoadFile(file.string());
  } catch (const std::exception& e) {
    return make_error("params.io", "cannot read '" + file.string() + "': " + e.what());
  }
  const YAML::Node cam = root[sel];
  if (!cam || !cam.IsMap()) return make_error("params.format", "no camera '" + sel + "' in the camchain");
  ParsedParameters p;
  p.selector = sel;
  try {
    if (kind == "camera_intrinsics") {
      const auto model = cam["camera_model"].as<std::string>();
      const auto dmodel = cam["distortion_model"].as<std::string>();
      if (model != "pinhole" || (dmodel != "radtan" && dmodel != "equidistant")) {
        return make_error("params.format", "supported: pinhole with radtan or equidistant, not " + model + "/" + dmodel);
      }
      const auto in = cam["intrinsics"].as<std::vector<double>>();
      const auto res = cam["resolution"].as<std::vector<int>>();
      const auto d = cam["distortion_coeffs"].as<std::vector<double>>();
      if (in.size() != 4 || res.size() != 2 || d.size() != 4) return make_error("params.format", "unexpected intrinsics/resolution/distortion sizes");
      p.values = camera_values(dmodel == "radtan" ? "pinhole-radtan" : "pinhole-equi", res[0], res[1], in[0], in[1], in[2], in[3], d);
      p.frames = {{"image", sel + " images at " + std::to_string(res[0]) + "x" + std::to_string(res[1])},
                  {"intrinsics", "Kalibr pinhole [fu fv pu pv], " + dmodel + " distortion"}};
      return p;
    }
    if (kind == "camera_imu") {
      const YAML::Node T = cam["T_cam_imu"];
      if (!T || T.size() != 4) return make_error("params.format", sel + ".T_cam_imu (4x4) missing");
      std::vector<double> m;
      for (std::size_t r = 0; r < 3; ++r) {
        const auto row = T[r].as<std::vector<double>>();
        if (row.size() != 4) return make_error("params.format", "T_cam_imu rows need 4 numbers");
        m.insert(m.end(), row.begin(), row.end());
      }
      p.values = {{"T_cam_imu", {{"rotation", rows3(m, 4)}, {"translation", {m[3], m[7], m[11]}}}},
                  {"timeshift_cam_imu_s", cam["timeshift_cam_imu"] ? cam["timeshift_cam_imu"].as<double>() : 0.0},
                  {"conventions", {{"T_cam_imu", "p_cam = T_cam_imu * p_imu (Kalibr camchain T_cam_imu, 'imu0 to cam0')"},
                                   {"timeshift_cam_imu_s", "t_imu = t_cam + timeshift_cam_imu_s (Kalibr)"}}}};
      p.frames = {{"T_cam_imu", "Kalibr: p_" + sel + " = T_cam_imu p_imu0"},
                  {"timeshift_cam_imu", "t_imu = t_cam + shift"}};
      return p;
    }
  } catch (const std::exception& e) {
    return make_error("params.format", std::string("invalid camchain entry: ") + e.what());
  }
  return make_error("params.kind", "kalibr_camchain provides camera_intrinsics or camera_imu");
}

Result<ParsedParameters> kitti_imu_to_velo(const std::filesystem::path& file, const std::string& kind) {
  if (kind != "lidar_imu") return make_error("params.kind", "kitti_imu_to_velo provides lidar_imu");
  auto k = read_kitti(file);
  if (!k.ok()) return k.error();
  const auto& m = k.value();
  const auto R = m.find("R"), T = m.find("T");
  if (R == m.end() || R->second.size() != 9 || T == m.end() || T->second.size() != 3) {
    return make_error("params.format", "R (9 numbers) and T (3 numbers) expected");
  }
  ParsedParameters p;
  p.values = {{"T_lidar_imu", {{"rotation", rows3(R->second, 3)}, {"translation", T->second}}},
              {"conventions", {{"T_lidar_imu", "p_lidar = T_lidar_imu * p_imu (KITTI calib_imu_to_velo: imu -> velodyne)"}}}};
  p.frames = {{"T_lidar_imu", "p_velodyne = R p_imu + T (KITTI devkit (R|T)_imu_to_velo, OXTS IMU frame)"},
              {"time", "no time offset in this file (timeshift not set)"}};
  return p;
}

// YAML file, tolerating OpenCV FileStorage's "%YAML:1.0" directive (not YAML 1.2).
Result<YAML::Node> load_yaml(const std::filesystem::path& file) {
  std::ifstream in(file);
  if (!in) return make_error("params.io", "cannot read '" + file.string() + "'");
  std::ostringstream text;
  std::string line;
  while (std::getline(in, line)) {
    if (line.rfind("%YAML", 0) == 0) continue;
    text << line << "\n";
  }
  try {
    return YAML::Load(text.str());
  } catch (const std::exception& e) {
    return make_error("params.format", "'" + file.filename().string() + "' is not valid YAML: " + e.what());
  }
}

// Matrix data of {rows, cols, data} (OpenCV !!opencv-matrix and ROS camera_info) or a plain sequence.
std::vector<double> matrix_data(const YAML::Node& n) {
  if (n.IsMap() && n["data"]) return n["data"].as<std::vector<double>>();
  return n.as<std::vector<double>>();
}

Result<ParsedParameters> camera_from_kd(const std::vector<double>& K, std::vector<double> D, int w, int h,
                                        const std::string& distortion, const std::string& what) {
  if (K.size() != 9) return make_error("params.format", "the camera matrix needs 9 numbers");
  std::string model;
  if (distortion == "equidistant" || distortion == "fisheye") {
    model = "pinhole-equi";
    if (D.size() != 4) return make_error("params.format", "equidistant distortion needs 4 coefficients (k1..k4)");
  } else if (distortion.empty() || distortion == "radtan" || distortion == "plumb_bob") {
    model = "pinhole-radtan";
    if (D.size() == 5 && D[4] == 0.0) D.resize(4);  // k3 = 0: the 4-coefficient (Kalibr radtan) form
    if (D.size() != 4 && D.size() != 5) return make_error("params.format", "radtan / plumb_bob needs 4 or 5 coefficients");
  } else {
    return make_error("params.format", "distortion model '" + distortion + "' is not supported (radtan/plumb_bob, equidistant)");
  }
  ParsedParameters p;
  p.values = camera_values(model, w, h, K[0], K[4], K[2], K[5], D);
  p.frames = {{"image", "distorted (raw) image, " + std::to_string(w) + "x" + std::to_string(h) + " px"},
              {"intrinsics", what + ", " + (model == "pinhole-equi" ? "equidistant (OpenCV fisheye)" : "radtan k1 k2 p1 p2 [k3]")}};
  return p;
}

Result<ParsedParameters> opencv_yaml(const std::filesystem::path& file, const std::string& kind) {
  if (kind != "camera_intrinsics") return make_error("params.kind", "opencv_yaml provides camera_intrinsics");
  auto y = load_yaml(file);
  if (!y.ok()) return y.error();
  const auto& n = y.value();
  try {
    const YAML::Node K = n["K"] ? n["K"] : n["camera_matrix"];
    const YAML::Node D = n["D"] ? n["D"] : n["distortion_coefficients"];
    if (!K || !D) return make_error("params.format", "K / D (or camera_matrix / distortion_coefficients) expected");
    const int w = n["image_width"].as<int>(), h = n["image_height"].as<int>();
    const std::string dist = n["distortion_model"] ? n["distortion_model"].as<std::string>() : "";
    return camera_from_kd(matrix_data(K), matrix_data(D), w, h, dist, "OpenCV camera matrix and distortion");
  } catch (const std::exception& e) {
    return make_error("params.format", std::string("invalid OpenCV camera file: ") + e.what());
  }
}

Result<ParsedParameters> ros_camera_info(const std::filesystem::path& file, const std::string& kind) {
  if (kind != "camera_intrinsics") return make_error("params.kind", "ros_camera_info provides camera_intrinsics");
  auto y = load_yaml(file);
  if (!y.ok()) return y.error();
  const auto& n = y.value();
  try {
    if (!n["camera_matrix"] || !n["distortion_coefficients"]) return make_error("params.format", "camera_matrix / distortion_coefficients expected");
    auto p = camera_from_kd(matrix_data(n["camera_matrix"]), matrix_data(n["distortion_coefficients"]), n["image_width"].as<int>(),
                            n["image_height"].as<int>(), n["distortion_model"] ? n["distortion_model"].as<std::string>() : "plumb_bob",
                            "ROS camera_info camera_matrix (K) and D");
    if (p.ok() && n["camera_name"]) p.value().selector = n["camera_name"].as<std::string>();
    if (p.ok()) p.value().frames["not_applicable"] = "rectification_matrix / projection_matrix (rectified images) are not part of this set";
    return p;
  } catch (const std::exception& e) {
    return make_error("params.format", std::string("invalid camera_info file: ") + e.what());
  }
}

Result<ParsedParameters> kalibr_imu(const std::filesystem::path& file, const std::string& kind, std::string sel) {
  if (kind != "imu_noise") return make_error("params.kind", "kalibr_imu provides imu_noise");
  auto y = load_yaml(file);
  if (!y.ok()) return y.error();
  YAML::Node n = y.value();
  if (!n["accelerometer_noise_density"]) {  // results file: imu0: {...}
    if (sel.empty()) sel = "imu0";
    n = n[sel];
    if (!n || !n["accelerometer_noise_density"]) return make_error("params.format", "no IMU noise parameters (top level or '" + sel + "')");
  }
  ParsedParameters p;
  p.selector = sel;
  try {
    Json k = Json::object();
    for (const char* key : {"accelerometer_noise_density", "accelerometer_random_walk", "gyroscope_noise_density", "gyroscope_random_walk"}) {
      if (!n[key]) return make_error("params.format", std::string(key) + " missing");
      k[key] = n[key].as<double>();
    }
    p.values = {{"model", "kalibr_imu_noise"}, {"kalibr", k}};
    if (n["update_rate"]) p.values["data"] = {{"sample_rate_hz", n["update_rate"].as<double>()}};
  } catch (const std::exception& e) {
    return make_error("params.format", std::string("invalid Kalibr IMU file: ") + e.what());
  }
  p.frames = {{"units", "noise density: rad/s/sqrt(Hz), m/s^2/sqrt(Hz); random walk: rad/s^2/sqrt(Hz), m/s^3/sqrt(Hz)"},
              {"note", "values as written in the file (Kalibr users often inflate them; no scaling applied)"}};
  return p;
}

Result<ParsedParameters> mscal_json(const std::filesystem::path& file, const std::string& kind) {
  std::ifstream in(file);
  if (!in) return make_error("params.io", "cannot read '" + file.string() + "'");
  const Json doc = Json::parse(in, nullptr, false);
  const std::string schema = doc.is_discarded() ? std::string() : doc.value("schema", "");
  if (schema != "mscal.calibration_export.v1" && schema != "mscal.calibration_export.v2" &&
      schema != "mscal.calibration_export.v3") {  // v2: + accuracy_acceptance; v3: status "candidate"
    return make_error("params.format", "not an mscal calibration export (schema mscal.calibration_export.v1, v2 or v3)");
  }
  if (doc.value("kind", "") != kind) {
    return make_error("params.kind", "the file holds a " + doc.value("kind", std::string("?")) + " result, not " + kind);
  }
  ParsedParameters p;
  p.values = doc["result"];
  p.frames = doc["result"].value("conventions", Json::object());
  p.frames["origin"] = "mscal export of run " + doc["provenance"].value("run_id", std::string("?")) + " (" +
                       doc.value("state", doc.value("status", std::string("?"))) + ")";
  if (doc.contains("caution")) p.frames["caution"] = doc["caution"];
  if (doc.contains("accuracy_acceptance")) p.frames["accuracy_acceptance"] = doc["accuracy_acceptance"];
  return p;
}


// DSO camera.txt (github.com/JakobEngel/dso, src/util/Undistort.cpp): line 1 the input camera,
// "[Model] fx fy cx cy p...", line 2 the input width and height; lines 3-4 the rectified output (not used).
// Relative form (as DSO's readFromFile): cx < 1 and cy < 1 -> fx*W, fy*H, cx*W - 0.5, cy*H - 0.5.
Result<ParsedParameters> dso_camera(const std::filesystem::path& file, const std::string& kind) {
  if (kind != "camera_intrinsics") return make_error("params.kind", "dso_camera provides camera_intrinsics");
  std::ifstream in(file);
  if (!in) return make_error("params.io", "cannot read '" + file.string() + "'");
  std::string l1, l2;
  std::getline(in, l1);
  std::getline(in, l2);
  std::istringstream s1(l1);
  std::string model;
  std::vector<double> v;
  std::string tok;
  bool first = true;
  while (s1 >> tok) {
    try {
      std::size_t used = 0;
      const double x = std::stod(tok, &used);
      if (used != tok.size()) return make_error("params.format", "DSO camera line 1: '" + tok + "' is not a number");
      v.push_back(x);
    } catch (const std::exception&) {
      if (!first) return make_error("params.format", "DSO camera line 1: '" + tok + "' is not a number");
      model = tok;
    }
    first = false;
  }
  if (model.empty()) {  // DSO's unprefixed forms
    if (v.size() == 8) model = "RadTan";
    else if (v.size() == 5) model = v[4] == 0.0 ? "Pinhole" : "FOV";
  }
  const std::size_t need = (model == "Pinhole" || model == "FOV") ? 5 : 8;
  if (model == "FOV") return make_error("params.format", "DSO FOV (ATAN) camera model is not supported (radtan, equidistant, pinhole)");
  if (model == "KannalaBrandt") {
    return make_error("params.format", "DSO KannalaBrandt is not supported (its parameterisation is not documented); write it as EquiDistant if it is the same");
  }
  if (model != "RadTan" && model != "EquiDistant" && model != "Pinhole") {
    return make_error("params.format", "DSO camera line 1: model '" + model + "' unknown (RadTan, EquiDistant, Pinhole)");
  }
  if (v.size() != need) return make_error("params.format", "DSO " + model + " needs " + std::to_string(need) + " numbers on line 1, found " + std::to_string(v.size()));
  int w = 0, h = 0;
  {
    std::istringstream s2(l2);
    if (!(s2 >> w >> h) || w <= 0 || h <= 0) return make_error("params.format", "DSO camera line 2: input width and height expected");
  }
  double fx = v[0], fy = v[1], cx = v[2], cy = v[3];
  std::string units = "pixels (absolute)";
  if (cx < 1 && cy < 1) {
    fx *= w, fy *= h, cx = cx * w - 0.5, cy = cy * h - 0.5;
    units = "relative to the image size in the file; converted as DSO does: fx*W, fy*H, cx*W - 0.5, cy*H - 0.5";
  } else if (cx < 1 || cy < 1) {
    return make_error("params.format", "DSO camera line 1: one of cx, cy is below 1 and the other not: neither relative nor absolute");
  }
  std::vector<double> dist(4, 0.0);
  if (model != "Pinhole") dist.assign(v.begin() + 4, v.end());
  ParsedParameters p;
  p.values = camera_values(model == "EquiDistant" ? "pinhole-equi" : "pinhole-radtan", w, h, fx, fy, cx, cy, dist);
  p.frames = {{"image", "DSO input (raw, distorted) image, " + std::to_string(w) + "x" + std::to_string(h) + " px (line 2)"},
              {"intrinsics", "DSO " + model + " fx fy cx cy" +
                                 (model == "RadTan" ? " k1 k2 r1 r2 (= OpenCV k1 k2 p1 p2)" : model == "EquiDistant" ? " k1 k2 k3 k4 (OpenCV fisheye)" : " (no distortion)") +
                                 "; " + units},
              {"not_applicable", "lines 3-4 (DSO's rectified output camera) are not part of this set"}};
  return p;
}

// Format of a file from its content (and, for the two KITTI R/T files, the kind asked for).
std::string detect_format(const std::filesystem::path& file, const std::string& kind) {
  std::ifstream in(file);
  std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
  auto has = [&](const char* s) { return text.find(s) != std::string::npos; };
  if (has("mscal.calibration_export")) return "mscal_json";
  {  // DSO camera.txt: a model keyword and numbers, or 5 / 8 bare numbers, then "W H"
    std::istringstream ls(text);
    std::string l1, l2;
    std::getline(ls, l1);
    std::getline(ls, l2);
    std::istringstream a(l1), b(l2);
    std::string head;
    a >> head;
    const bool keyword = head == "RadTan" || head == "EquiDistant" || head == "KannalaBrandt" || head == "FOV" || head == "Pinhole";
    int n = 0;
    double x = 0;
    if (!keyword) {
      std::istringstream a2(l1);
      while (a2 >> x) ++n;
    }
    int w = 0, h = 0;
    std::string rest;
    if ((keyword || ((n == 5 || n == 8) && l1.find(':') == std::string::npos)) && (b >> w >> h) && !(b >> rest)) return "dso_camera";
  }
  if (has("S_00:") || has("K_00:")) return "kitti_cam_to_cam";
  if (has("\nR:") || text.rfind("R:", 0) == 0) {
    if (kind == "lidar_imu") return "kitti_imu_to_velo";
    if (kind == "lidar_camera") return "kitti_velo_to_cam";
  }
  if (has("accelerometer_noise_density")) return "kalibr_imu";
  if (has("T_cam_imu") || has("camera_model:") || has("distortion_coeffs")) return "kalibr_camchain";
  if (has("camera_name") || has("rectification_matrix") || has("projection_matrix")) return "ros_camera_info";
  if (has("opencv-matrix") || has("%YAML:1.0") || has("camera_matrix") || has("\nK:")) return "opencv_yaml";
  return "";
}

}  // namespace

const std::vector<std::string>& parameter_formats() {
  static const std::vector<std::string> f = {"auto", "mscal_json", "kalibr_camchain", "kalibr_imu", "opencv_yaml",
                                             "ros_camera_info", "kitti_cam_to_cam", "kitti_velo_to_cam", "kitti_imu_to_velo",
                                             "dso_camera"};
  return f;
}

Result<ParsedParameters> parse_parameter_file(const std::string& format_in, const std::filesystem::path& file,
                                              const std::string& kind, const std::string& selector) {
  std::string format = format_in;
  if (format == "auto" || format.empty()) {
    format = detect_format(file, kind);
    if (format.empty()) return make_error("params.format", "cannot tell the format of '" + file.filename().string() + "'; choose it");
  }
  Result<ParsedParameters> p = make_error("params.format", "unknown format '" + format + "'");
  if (format == "mscal_json") p = mscal_json(file, kind);
  else if (format == "kalibr_camchain") p = kalibr_camchain(file, kind, selector);
  else if (format == "kalibr_imu") p = kalibr_imu(file, kind, selector);
  else if (format == "opencv_yaml") p = opencv_yaml(file, kind);
  else if (format == "ros_camera_info") p = ros_camera_info(file, kind);
  else if (format == "kitti_cam_to_cam") p = kitti_cam_to_cam(file, kind, selector);
  else if (format == "kitti_velo_to_cam") p = kitti_velo_to_cam(file, kind);
  else if (format == "kitti_imu_to_velo") p = kitti_imu_to_velo(file, kind);
  else if (format == "dso_camera") p = dso_camera(file, kind);
  if (p.ok()) p.value().format = format;
  return p;
}

}  // namespace mscal::engine::detail
