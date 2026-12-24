#pragma once

// A rig with a camera, an IMU and a LiDAR at places and with axes that nothing symmetric can stand in for. The three results are read off
// the rig, each by itself and each from where the sensors are, not from one another.

#include <array>
#include <cmath>
#include <filesystem>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "input_scene.hpp"

namespace mscal::testing {

using V3 = std::array<double, 3>;

// A sensor on the rig: its origin and its axes (each of length 1), all in the rig's axes.
struct OnRig {
  V3 origin{};
  std::array<V3, 3> axes{};
  double measure(std::size_t a, const V3& p) const {  // of a point of the rig, along the sensor's axis a
    return axes[a][0] * (p[0] - origin[0]) + axes[a][1] * (p[1] - origin[1]) + axes[a][2] * (p[2] - origin[2]);
  }
  V3 seen(const V3& p) const { return {measure(0, p), measure(1, p), measure(2, p)}; }
  V3 on_rig(const V3& own) const {
    V3 p = origin;
    for (std::size_t a = 0; a < 3; ++a) {
      for (std::size_t i = 0; i < 3; ++i) p[i] += own[a] * axes[a][i];
    }
    return p;
  }
  // Turned about its own origin, about its own axis a.
  OnRig turned(std::size_t a, double deg) const {
    OnRig s = *this;
    const double c = std::cos(deg * M_PI / 180), n = std::sin(deg * M_PI / 180);
    const std::size_t b = (a + 1) % 3, d = (a + 2) % 3;
    for (std::size_t i = 0; i < 3; ++i) s.axes[b][i] = c * axes[b][i] + n * axes[d][i], s.axes[d][i] = -n * axes[b][i] + c * axes[d][i];
    return s;
  }
  OnRig moved(const V3& by) const {
    OnRig s = *this;
    for (std::size_t i = 0; i < 3; ++i) s.origin[i] += by[i];
    return s;
  }
};

inline OnRig sensor_at(const V3& origin, double x_deg, double y_deg, double z_deg) {
  OnRig s;
  s.axes = {{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}};
  s = s.turned(2, z_deg).turned(1, y_deg).turned(0, x_deg);
  s.origin = origin;
  return s;
}

// p_of = R p_in + t, found from where `of` sees the origin and the ends of the axes of `in`.
inline model::Json held(const OnRig& of, const OnRig& in) {
  const V3 t = of.seen(in.origin);
  std::array<V3, 3> column{};
  for (std::size_t a = 0; a < 3; ++a) {
    V3 one{};
    one[a] = 1;
    const V3 end = of.seen(in.on_rig(one));
    for (std::size_t i = 0; i < 3; ++i) column[a][i] = end[i] - t[i];
  }
  model::Json rows = model::Json::array();
  for (std::size_t r = 0; r < 3; ++r) rows.push_back({column[0][r], column[1][r], column[2][r]});
  return {{"rotation", rows}, {"translation", {t[0], t[1], t[2]}}};
}

struct Rig {
  OnRig imu = sensor_at({0.3, -0.2, 0.1}, 20, -35, 70);
  OnRig camera = sensor_at({0.42, 0.11, 0.26}, -95, 12, -80);
  OnRig lidar = sensor_at({-0.15, 0.31, 0.57}, 5, 50, 140);
};

// One result of a kind, read off the rig.
inline model::Run rig_run(const std::string& kind, const Rig& rig) {
  model::Run r = pose_run(kind);
  r.finished_at = kind == "camera_imu" ? "2026-12-20T10:00:00Z" : kind == "lidar_imu" ? "2026-12-21T10:00:00Z" : "2026-12-22T10:00:00Z";
  if (kind == "camera_imu") {
    r.result["T_cam_imu"] = held(rig.camera, rig.imu), r.result["timeshift_cam_imu_s"] = 0.0125;
    r.diagnostics = {{"segments", {{"rotation_diff_deg", 0.31}, {"translation_diff_m", 0.0121}}}};
  } else if (kind == "lidar_imu") {
    r.result["T_lidar_imu"] = held(rig.lidar, rig.imu), r.result["timeshift_lidar_imu_s"] = -0.004;
    r.diagnostics = {{"segments", {{"rotation_diff_deg", 0.42}, {"translation_diff_m", 0.0183}}}};
  } else {
    r.result["T_cam_lidar"] = held(rig.camera, rig.lidar);
    r.diagnostics = {{"rotation_std_deg", 0.05}, {"translation_std_m", 0.0034}};
  }
  return r;
}

struct LoopScene {
  std::unique_ptr<engine::Engine> e;
  std::string cam, imu, lidar;
};
inline LoopScene loop_scene(const std::filesystem::path& ws) {
  LoopScene s;
  s.e = need(engine::Engine::create_workspace(ws, "rig", model::WorkspaceKind::Project));
  s.cam = need(s.e->add_sensor("cam0", model::SensorRole::Camera)).id, s.imu = need(s.e->add_sensor("imu0", model::SensorRole::Imu)).id;
  s.lidar = need(s.e->add_sensor("lidar0", model::SensorRole::Lidar)).id;
  return s;
}
// Adopts a result of a kind, of these sensors when given.
inline model::AdoptionEvent adopt_from(LoopScene& s, const std::string& kind, const Rig& rig = {}, std::vector<std::string> sensors = {}) {
  auto r = rig_run(kind, rig);
  r.sensors = !sensors.empty() ? sensors : kind == "camera_imu" ? std::vector{s.cam, s.imu} : kind == "lidar_imu" ? std::vector{s.lidar, s.imu} : std::vector{s.cam, s.lidar};
  return in_use(*s.e, r);
}
// Another text in a sealed record of the run, behind the program's back.
inline void change_record(LoopScene& s, const std::string& run_id, const std::string& from, const std::string& to) {
  namespace fs = std::filesystem;
  fs::path record;
  for (const auto& f : fs::recursive_directory_iterator(s.e->store().root())) {
    if (f.is_regular_file() && f.path().string().find(run_id) != std::string::npos && f.path().extension() == ".json") record = f.path();
  }
  std::ifstream in(record);
  std::string text((std::istreambuf_iterator<char>(in)), {});
  in.close();
  fs::permissions(record, fs::perms::owner_write, fs::perm_options::add);
  const auto at = text.find(from);
  ASSERT_NE(at, std::string::npos) << record;
  std::ofstream(record) << text.replace(at, from.size(), to);
}

}  // namespace mscal::testing
