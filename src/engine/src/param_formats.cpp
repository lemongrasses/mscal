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

}  // namespace

Result<ParsedParameters> parse_parameter_file(const std::string& format, const std::filesystem::path& file,
                                              const std::string& kind, const std::string& selector) {
  if (format == "kitti_cam_to_cam") return kitti_cam_to_cam(file, kind, selector);
  if (format == "kitti_velo_to_cam") return kitti_velo_to_cam(file, kind);
  if (format == "kalibr_camchain") return kalibr_camchain(file, kind, selector);
  return make_error("params.format", "unknown format '" + format + "' (kitti_cam_to_cam, kitti_velo_to_cam, kalibr_camchain)");
}

}  // namespace mscal::engine::detail
