#include "mscal/engine/sensor_pose.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

#include "mscal/engine/workflow.hpp"

namespace mscal::engine {
namespace {

using Vec3 = std::array<double, 3>;
constexpr double kDeg = 180.0 / M_PI;
const char* const kMinus = "−";  // not the hyphen, after which a line may break

std::string fmt(const char* f, double a, double b = 0) {
  char s[160];
  std::snprintf(s, sizeof(s), f, a, b);
  return s;
}

std::string capital(std::string s) {
  if (!s.empty()) s[0] = static_cast<char>(std::toupper(static_cast<unsigned char>(s[0])));
  return s;
}

// (R, t) as stored; nothing when it is not a rotation. t is absent when the result has no position.
struct Stored {
  std::array<Vec3, 3> R{};
  std::optional<Vec3> t;
};
std::optional<Stored> read(const Json& result, const char* key) {
  if (!result.is_object() || !result.contains(key) || !result[key].is_object()) return std::nullopt;
  const Json& T = result[key];
  const auto vec = [](const Json& j) -> std::optional<Vec3> {
    if (!j.is_array() || j.size() != 3) return std::nullopt;
    Vec3 v{};
    for (std::size_t i = 0; i < 3; ++i) {
      if (!j[i].is_number() || !std::isfinite(j[i].get<double>())) return std::nullopt;
      v[i] = j[i].get<double>();
    }
    return v;
  };
  const Json rows = T.value("rotation", Json());
  if (!rows.is_array() || rows.size() != 3) return std::nullopt;
  Stored s;
  for (std::size_t r = 0; r < 3; ++r) {
    const auto row = vec(rows[r]);
    if (!row) return std::nullopt;
    s.R[r] = *row;
  }
  const auto& R = s.R;
  const double det = R[0][0] * (R[1][1] * R[2][2] - R[1][2] * R[2][1]) - R[0][1] * (R[1][0] * R[2][2] - R[1][2] * R[2][0]) +
                     R[0][2] * (R[1][0] * R[2][1] - R[1][1] * R[2][0]);
  if (std::abs(det - 1) > 1e-3) return std::nullopt;  // a mirrored or scaled one would be drawn wrong, not refused
  for (std::size_t a = 0; a < 3; ++a) {
    for (std::size_t b = a; b < 3; ++b) {
      const double dot = R[a][0] * R[b][0] + R[a][1] * R[b][1] + R[a][2] * R[b][2];
      if (std::abs(dot - (a == b ? 1 : 0)) > 1e-3) return std::nullopt;
    }
  }
  s.t = vec(T.value("translation", Json()));
  return s;
}

const char* const kAxes[3] = {"x", "y", "z"};

struct Nearest {
  std::string axis, towards;  // `towards`: the IMU axis it leans to
  double off_deg = 0;
};
Nearest nearest(const Vec3& d) {
  std::array<std::size_t, 3> order{0, 1, 2};
  std::sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) { return std::abs(d[a]) > std::abs(d[b]); });
  const auto name = [&](std::size_t a) { return std::string(d[a] < 0 ? kMinus : "+") + kAxes[a]; };
  const double along = std::abs(d[order[0]]), across = std::hypot(d[order[1]], d[order[2]]);
  return {name(order[0]), name(order[1]), std::atan2(across, along) * kDeg};
}

// "along the IMU's +z (1.5° off)"; far from every axis: "35° off the IMU's +z, towards +x".
std::string along(const Vec3& d, const std::string& of) {
  const Nearest n = nearest(d);
  if (n.off_deg <= 10) return "along " + of + n.axis + fmt(" (%.1f° off)", n.off_deg);
  return fmt("%.0f° off ", n.off_deg) + of + n.axis + ", towards " + n.towards;
}

}  // namespace

std::string position_note(const std::string& kind, const model::Validation& validation, bool measured_only) {
  const char* const what = kind == "camera_imu"  ? "About the distance between camera and IMU: "
                           : kind == "lidar_imu" ? "About the distance between LiDAR and IMU: "
                                                 : nullptr;
  if (!what) return "";
  const auto c = std::find_if(validation.checks.begin(), validation.checks.end(), [](const auto& x) { return x.id == "lever_arm_support"; });
  if (c != validation.checks.end() && c->status == model::CheckStatus::Passed) return "";
  if (c != validation.checks.end() && c->status == model::CheckStatus::Failed) {
    return what + (c->reason.empty() ? std::string("gaps in the IMU data left little unbroken motion to find it with") : c->reason) + ".";
  }
  return measured_only ? "" : std::string(what) + "it was not recorded whether gaps in the IMU data left enough motion to find it with.";
}

std::string length_text(double metres) {
  return std::abs(metres) < 10 ? fmt("%.1f cm", 100 * metres) : fmt("%.1f m", metres);
}

std::string signed_length_text(double metres) {
  const std::string s = length_text(std::abs(metres));
  if (s == length_text(0)) return s;
  return (metres < 0 ? kMinus : "+") + s;
}

std::optional<SensorPose> sensor_pose(const model::Run& run, const model::Validation* validation, bool candidate) {
  // What each kind holds: p_sensor = R p_reference + t.
  struct Held {
    const char *kind, *key, *sensor, *reference;
  };
  static constexpr Held kHeld[] = {{"camera_imu", "T_cam_imu", "camera", "IMU"},
                                   {"camera_imu_rotation", "T_cam_imu", "camera", "IMU"},
                                   {"lidar_imu", "T_lidar_imu", "LiDAR", "IMU"},
                                   {"lidar_camera", "T_cam_lidar", "camera", "LiDAR"}};
  const auto held = std::find_if(std::begin(kHeld), std::end(kHeld), [&](const Held& h) { return run.kind == h.kind; });
  if (held == std::end(kHeld) || run.status != model::RunStatus::Succeeded) return std::nullopt;
  const auto stored = read(run.result, held->key);
  if (!stored) return std::nullopt;

  SensorPose p;
  p.sensor = held->sensor, p.reference = held->reference;
  const bool camera = p.sensor == "camera";
  // The turn-around: the sensor in the reference's axes. Column a of R^T is row a of R.
  const auto& R = stored->R;
  const char* const means[3] = {"right in the picture", "down in the picture", "viewing direction"};
  for (std::size_t a = 0; a < 3; ++a) {
    const Nearest n = nearest(R[a]);
    p.axes[a] = {kAxes[a], camera ? means[a] : "", R[a], n.axis, n.off_deg};
  }
  if (stored->t) {
    p.has_position = true;
    for (std::size_t i = 0; i < 3; ++i) p.offset_m[i] = -(R[0][i] * (*stored->t)[0] + R[1][i] * (*stored->t)[1] + R[2][i] * (*stored->t)[2]);
  }

  const bool passed = validation && validation->outcome == model::Outcome::Passed;
  p.standing = !validation ? PoseStanding::NotChecked : !passed ? PoseStanding::NotPassed : candidate ? PoseStanding::Candidate : PoseStanding::Passed;
  p.standing_text = !validation ? "Not checked yet: not a calibration" : !passed ? "Did not pass: not a calibration" : candidate ? capital(kCheckedNotAccepted) : "Passed its checks";
  if (passed) {  // the Required checks speak for both parts; what else is said about the position is the note
    if (p.has_position) p.note = position_note(run.kind, *validation);
    p.position_supported = p.has_position && p.note.empty(), p.turning_supported = true;
  }

  // In words.
  const std::string ref = "the " + p.reference, axes = ref + "'s ", it = "the " + p.sensor;
  std::string s;
  if (p.has_position) {
    std::vector<std::string> parts;
    for (std::size_t i = 0; i < 3; ++i) {
      const std::string l = length_text(std::abs(p.offset_m[i]));
      parts.push_back(l == length_text(0) ? l + " along " + kAxes[i] : l + " towards " + (p.offset_m[i] < 0 ? kMinus : "+") + kAxes[i]);
    }
    s = "in " + axes + "axes, " + it + " sits " + (passed && !p.position_supported ? "about " : "") + parts[0] + ", " + parts[1] + " and " + parts[2] +
        " from " + ref + ". ";
  } else {
    s = "where " + it + " sits is not known. ";
  }
  if (camera) {
    const Vec3 top{-R[1][0], -R[1][1], -R[1][2]};
    s += "It looks " + along(R[2], axes) + "; the top of its picture points " + along(top, axes) + ".";
  } else {
    s += "Its x axis points " + along(R[0], axes) + ", its z axis " + along(R[2], axes) + ".";
  }
  p.sentence = p.standing == PoseStanding::NotPassed   ? "By this result, which did not pass, " + s
               : p.standing == PoseStanding::NotChecked ? "Not checked yet: " + s
               : p.standing == PoseStanding::Candidate ? "As a candidate: " + s
                                                       : capital(s);
  if (p.has_position) {
    const auto& o = p.offset_m;
    p.numbers.push_back("Position of " + it + " in " + axes + "axes: x " + signed_length_text(o[0]) + ", y " + signed_length_text(o[1]) + ", z " +
                        signed_length_text(o[2]) + " (distance " + length_text(std::hypot(o[0], o[1], o[2])) + ")");
  } else {
    p.numbers.push_back("Position of " + it + " in " + axes + "axes: not known");
  }
  for (const auto& a : p.axes) {
    p.numbers.push_back(capital(p.sensor) + " " + a.name + (a.means.empty() ? "" : " (" + a.means + ")") + ": " + p.reference + " " + a.nearest +
                        fmt(", %.1f° off", a.off_deg));
  }
  return p;
}

std::optional<SensorPose> sensor_pose(Engine& engine, const model::Run& run, const model::Validation* validation) {
  const auto standing = result_standing(engine.registry(), run, validation);
  auto p = sensor_pose(run, validation, !standing.caution.empty());
  if (p && p->standing == PoseStanding::Candidate && !standing.method_known) p->standing_text = std::string("Candidate result: ") + kMethodNotKnown;
  if (!p || (p->standing != PoseStanding::Passed && p->standing != PoseStanding::Candidate)) return p;
  if (describe_run(engine, run).phase == StepPhase::Outdated) {
    p->standing = PoseStanding::OutOfDate;
    p->standing_text = "Out of date";
    p->position_supported = p->turning_supported = false;
    p->sentence = "Out of date. " + p->sentence;
    p->note.clear();
  }
  return p;
}

}  // namespace mscal::engine
