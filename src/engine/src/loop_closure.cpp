#include "mscal/engine/loop_closure.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <sstream>

#include "mscal/engine/sensor_pose.hpp"
#include "mscal/engine/workflow.hpp"
#include "stored_pose.hpp"

namespace mscal::engine {
namespace {

struct Kind {
  const char *id, *key, *name;
};
constexpr Kind kCameraImu{"camera_imu", "T_cam_imu", "camera + IMU"}, kLidarImu{"lidar_imu", "T_lidar_imu", "LiDAR + IMU"},
    kLidarCamera{"lidar_camera", "T_cam_lidar", "LiDAR + camera"};
constexpr const Kind* kKinds[] = {&kCameraImu, &kLidarImu, &kLidarCamera};

std::string fmt(const char* f, double a, double b = 0) {
  char s[160];
  std::snprintf(s, sizeof(s), f, a, b);
  return s;
}
std::string mm(double metres) { return std::abs(metres) < 1 ? fmt("%.1f mm", 1000 * metres) : length_text(metres); }

std::optional<double> number(const Json& j, const char* key) {
  if (!j.is_object() || !j.contains(key) || !j[key].is_number() || !std::isfinite(j[key].get<double>())) return std::nullopt;
  return j[key].get<double>();
}
Json part(const Json& j, const char* key) { return j.is_object() && j.contains(key) ? j[key] : Json(); }

// What the result says of its own spread. The two kinds with an IMU compare their halves; LiDAR + camera has a standard deviation only.
std::string own_figure(const model::Run& run) {
  std::optional<double> turn, distance;
  const bool halves = run.kind != kLidarCamera.id;
  if (halves) {
    const Json s = part(run.diagnostics, "segments");
    turn = number(s, "rotation_diff_deg"), distance = number(s, "translation_diff_m");
    if (turn && *turn >= 180) turn.reset();         // as it is written when a half gave nothing
    if (distance && *distance >= 1e6) distance.reset();
  } else {
    turn = number(run.diagnostics, "rotation_std_deg"), distance = number(run.diagnostics, "translation_std_m");
    if (distance && *distance >= 1e6) distance.reset();
  }
  if (!turn && !distance) return "says nothing of its own spread";
  const std::string both = (turn ? fmt("%.2f°", *turn) : "") + (turn && distance ? " and " : "") + (distance ? mm(*distance) : "");
  return halves ? "its two halves differ by " + both : "its standard deviation is " + both + ", which is optimistic";
}

LoopResult named(Engine& engine, const Kind& kind, const std::vector<std::string>& ids) {
  LoopResult r;
  r.kind = kind.id, r.name = kind.name, r.ids = ids;
  const auto workspace = engine.store().workspace();
  for (const auto& id : ids) {
    const auto it = std::find_if(workspace.sensors.begin(), workspace.sensors.end(), [&](const auto& x) { return x.id == id; });
    r.sensors.push_back(it == workspace.sensors.end() ? id : it->name);
  }
  return r;
}

// A slot whose record cannot be read still has its sensors in its key.
std::vector<std::string> sensors_of(const std::string& slot_key) {
  std::vector<std::string> ids;
  std::stringstream rest(slot_key.substr(slot_key.find(':') + 1));
  for (std::string id; std::getline(rest, id, ',');) ids.push_back(id);
  return ids;
}

std::string of_sensors(const LoopResult& r) { return r.sensors.size() == 2 ? r.name + " (" + r.sensors[0] + ", " + r.sensors[1] + ")" : r.kind; }

std::string place_text(const std::array<double, 3>& p) {
  return "x " + signed_length_text(p[0]) + ", y " + signed_length_text(p[1]) + ", z " + signed_length_text(p[2]);
}

// With the minus sign of every other text here.
std::string with_sign(const char* format, double v) { return (std::signbit(v) ? "−" : "+") + fmt(format, std::abs(v)); }

std::string parts_text(const std::array<double, 3>& from, const std::array<double, 3>& to) {
  std::string s;
  for (std::size_t i = 0; i < 3; ++i) s += std::string(i ? ", " : "") + "xyz"[i] + " " + with_sign("%.1f", 1000 * (to[i] - from[i])) + " mm";
  return s;
}

// Said of each result, in every state.
void add_results(LoopClosure& c, const std::vector<const LoopResult*>& slots) {
  for (const auto* s : slots) {
    const auto& r = *s;
    c.results.push_back(r);
    c.numbers.push_back(of_sensors(r) + ": " + r.standing + (r.computed.empty() ? "" : ", computed " + r.computed) +
                        (r.own_figure.empty() ? "" : "; " + r.own_figure));
  }
}

// The first of them that no gap may be worked out with.
std::string not_usable(const std::vector<const LoopResult*>& slots) {
  for (const auto* s : slots) {
    if (!s->usable) return "The " + s->name + " result cannot be used: " + s->standing + ".";
  }
  return "";
}

void add_times(LoopClosure& c, const LoopResult& ci, const LoopResult& li) {
  if (!ci.shift_s || !li.shift_s || !ci.usable || !li.usable) return;
  c.lidar_after_camera_s = *ci.shift_s - *li.shift_s;  // t_imu = t_cam + shift = t_lidar + shift
  c.numbers.push_back("Time, worked out and not checked: t_lidar = t_cam " + with_sign("%.1f", 1000 * *c.lidar_after_camera_s) +
                      " ms, if both recordings were timed in the same way. LiDAR + camera holds no time shift");
}

// The rows of R are the sensor's axes in the IMU's.
LoopSensor drawn(const char* name, const Mounting& sensor_from_imu) {
  LoopSensor s;
  s.name = name, s.place = place_of(sensor_from_imu), s.axes = sensor_from_imu.R;
  return s;
}

LoopClosure compared(const LoopResult& ci, const LoopResult& li, const LoopResult& lc) {
  LoopClosure c;
  const std::vector<const LoopResult*> slots{&ci, &li, &lc};
  if (const std::string why = not_usable(slots); !why.empty()) {
    c.state = LoopState::NotUsable, c.sentence = "The three results are not compared. " + why;
    add_results(c, slots);
    return c;
  }
  c.state = LoopState::Compared;
  c.gap = loop_gap(*ci.mounting, *lc.mounting, *li.mounting);
  const Mounting through = composed(*lc.mounting, *li.mounting);
  c.sensors = {drawn("LiDAR", *li.mounting), drawn("camera", *ci.mounting), drawn("camera", through)};
  c.sensors.back().through_lidar = true;
  const std::string apart = c.gap_text = fmt("%.2f°", c.gap->turn_deg) + " and " + mm(c.gap->distance_m);
  c.sentence = "The camera from its own result and the camera through the LiDAR are " + apart + " apart. " + kLoopMeaning;
  std::string old;
  for (const auto* s : slots) {
    if (s->out_of_date) old += (old.empty() ? "" : ", ") + s->name;
  }
  if (!old.empty()) c.sentence += " Out of date: " + old + ".";
  c.numbers.push_back("Gap: " + apart);
  c.numbers.push_back("Along the IMU's axes, from the camera of its own result to the one through the LiDAR: " + parts_text(c.gap->direct, c.gap->through_lidar));
  c.numbers.push_back("Camera in the IMU's axes, from camera + IMU: " + place_text(c.gap->direct));
  c.numbers.push_back("Camera in the IMU's axes, through the LiDAR: " + place_text(c.gap->through_lidar));
  add_results(c, slots);
  add_times(c, ci, li);
  c.limits = {"No limit is set for the gap, and it changes nothing about the three results.",
              "What each result says of its own spread is not its accuracy.",
              "An error in the camera's own calibration that both of its results share can partly cancel.",
              "Where the LiDAR's own origin is cannot be seen: it goes out of the comparison.",
              "The dates are those of the computing. If a sensor was moved between the recordings, the gap shows that too."};
  return c;
}

// Of the sensors, in the order each kind has them. camera + IMU: camera, IMU. LiDAR + IMU: LiDAR, IMU. LiDAR + camera: camera, LiDAR.
bool same_imu(const LoopResult& ci, const LoopResult& li) { return ci.ids[1] == li.ids[1]; }
bool same_camera(const LoopResult& ci, const LoopResult& lc) { return ci.ids[0] == lc.ids[0]; }
bool same_lidar(const LoopResult& li, const LoopResult& lc) { return li.ids[0] == lc.ids[1]; }

LoopClosure of_others(const std::vector<const LoopResult*>& results) {
  LoopClosure c;
  c.state = LoopState::OtherSensors;
  c.sentence = "These results are of different sensors and cannot be compared.";
  add_results(c, results);
  return c;
}

LoopClosure two(const LoopResult& a, const LoopResult& b, const Kind& missing, const std::vector<LoopResult>& others) {
  LoopClosure c;
  c.state = LoopState::TwoOfThree, c.missing_kind = missing.id;
  c.missing = std::string("No ") + missing.name + " result in use for these sensors";
  if (!others.empty()) {
    c.missing += "; the one in use is of others: " + of_sensors(others.front());
  }
  c.missing += ".";
  const std::vector<const LoopResult*> slots{&a, &b};
  if (const std::string bad = not_usable(slots); !bad.empty()) {
    c.sentence = "The three results cannot be compared. " + c.missing + " " + bad;
  } else {
    c.sentence = "Two of three. " + c.missing + " That mounting is worked out from the other two, not measured. With all three, they are compared here.";
    const Mounting &A = *a.mounting, &B = *b.mounting;  // in the order camera + IMU, LiDAR + IMU, LiDAR + camera
    c.worked_out = &missing == &kLidarCamera ? composed(A, turned_round(B)) : &missing == &kLidarImu ? composed(turned_round(B), A) : composed(B, A);
    const auto place = place_of(*c.worked_out);
    c.sensors = {drawn("LiDAR", &missing == &kLidarImu ? *c.worked_out : &missing == &kLidarCamera ? B : A), drawn("camera", &missing == &kCameraImu ? *c.worked_out : A)};
    c.sensors[0].worked_out = &missing == &kLidarImu, c.sensors[1].worked_out = &missing == &kCameraImu;
    const bool on_lidar = &missing == &kLidarCamera;
    c.numbers.push_back(std::string("Worked out from the other two, not measured: the ") + (&missing == &kLidarImu ? "LiDAR" : "camera") + " in the " +
                        (on_lidar ? "LiDAR" : "IMU") + "'s axes: " + place_text(place));
  }
  add_results(c, slots);
  if (&missing == &kLidarCamera) add_times(c, a, b);
  return c;
}

}  // namespace

Mounting composed(const Mounting& c_from_b, const Mounting& b_from_a) {
  Mounting m;
  for (std::size_t r = 0; r < 3; ++r) {
    m.t[r] = c_from_b.t[r];
    for (std::size_t k = 0; k < 3; ++k) {
      m.t[r] += c_from_b.R[r][k] * b_from_a.t[k];
      for (std::size_t c = 0; c < 3; ++c) m.R[r][c] += c_from_b.R[r][k] * b_from_a.R[k][c];
    }
  }
  return m;
}

Mounting turned_round(const Mounting& b_from_a) {
  Mounting m;
  for (std::size_t r = 0; r < 3; ++r) {
    for (std::size_t c = 0; c < 3; ++c) m.R[r][c] = b_from_a.R[c][r], m.t[r] -= b_from_a.R[c][r] * b_from_a.t[c];
  }
  return m;
}

std::array<double, 3> place_of(const Mounting& sensor_from_imu) { return turned_round(sensor_from_imu).t; }

LoopGap loop_gap(const Mounting& cam_imu, const Mounting& cam_lidar, const Mounting& lidar_imu) {
  const Mounting through = composed(cam_lidar, lidar_imu);
  LoopGap g;
  g.direct = place_of(cam_imu), g.through_lidar = place_of(through);
  g.distance_m = std::hypot(g.direct[0] - g.through_lidar[0], g.direct[1] - g.through_lidar[1], g.direct[2] - g.through_lidar[2]);
  const auto& R = composed(turned_round(cam_imu), through).R;
  // From both the sine and the cosine: the cosine alone loses small angles.
  const double sine = std::hypot(R[2][1] - R[1][2], R[0][2] - R[2][0], R[1][0] - R[0][1]) / 2, cosine = (R[0][0] + R[1][1] + R[2][2] - 1) / 2;
  g.turn_deg = std::atan2(sine, cosine) * 180.0 / M_PI;
  return g;
}

LoopResult loop_result(Engine& engine, const model::Run& run, const model::Validation* validation, const std::vector<SlotIssue>& issues) {
  const auto kind = std::find_if(std::begin(kKinds), std::end(kKinds), [&](const Kind* k) { return run.kind == k->id; });
  if (kind == std::end(kKinds) || run.sensors.size() != 2) {
    LoopResult r;
    r.kind = run.kind, r.usable = false, r.standing = "holds no mounting";
    return r;
  }
  LoopResult r = named(engine, **kind, run.sensors);
  r.run_id = run.id, r.computed = run.finished_at.substr(0, 10), r.own_figure = own_figure(run);
  if (const auto stored = stored_pose(run.result, (*kind)->key); stored && stored->t) r.mounting = Mounting{stored->R, *stored->t};
  if (*kind == &kCameraImu) r.shift_s = number(run.result, "timeshift_cam_imu_s");
  if (*kind == &kLidarImu) r.shift_s = number(run.result, "timeshift_lidar_imu_s");
  r.candidate = !result_standing(engine, run, validation).caution.empty();
  const auto has = [&](SlotIssue i) { return std::find(issues.begin(), issues.end(), i) != issues.end(); };
  if (has(SlotIssue::Unreadable)) r.usable = false, r.standing = "cannot be read";
  else if (has(SlotIssue::Changed)) r.usable = false, r.standing = "its record was changed after it was sealed";
  else if (!validation) r.usable = false, r.standing = "not checked yet";
  else if (has(SlotIssue::FailedReevaluation) || validation->outcome != model::Outcome::Passed || run.status != model::RunStatus::Succeeded) r.usable = false, r.standing = "did not pass";
  else if (has(SlotIssue::NotReevaluated)) r.usable = false, r.standing = "not checked with the limits that now apply";
  else if (!r.mounting) r.usable = false, r.standing = "holds no complete mounting";
  else r.out_of_date = !issues.empty(), r.standing = std::string(r.out_of_date ? "out of date" : "passed its checks") + (r.candidate ? ", a candidate" : "");
  return r;
}

LoopClosure loop_closure(const LoopResult& ci, const LoopResult& li, const LoopResult& lc) {
  const bool kinds = ci.kind == kCameraImu.id && li.kind == kLidarImu.id && lc.kind == kLidarCamera.id;
  if (!kinds || !same_imu(ci, li) || !same_camera(ci, lc) || !same_lidar(li, lc)) return of_others({&ci, &li, &lc});
  return compared(ci, li, lc);
}

std::vector<LoopClosure> loop_closures(Engine& engine, const std::vector<SlotStatus>& slots) {
  std::vector<LoopResult> ci, li, lc;
  for (const auto& s : slots) {
    for (const auto& [kind, into] : {std::pair<const Kind*, std::vector<LoopResult>*>{&kCameraImu, &ci}, {&kLidarImu, &li}, {&kLidarCamera, &lc}}) {
      if (s.slot_key.rfind(std::string(kind->id) + ":", 0) != 0) continue;
      const auto ids = sensors_of(s.slot_key);
      if (ids.size() != 2) continue;
      const bool unreadable = std::find(s.issues.begin(), s.issues.end(), SlotIssue::Unreadable) != s.issues.end();
      auto r = unreadable ? named(engine, *kind, ids) : loop_result(engine, s.run, &s.validation, s.issues);
      if (unreadable) r.run_id = s.active.run_id, r.usable = false, r.standing = "cannot be read";
      into->push_back(std::move(r));
    }
  }
  if (!ci.empty() + !li.empty() + !lc.empty() < 2) return {};
  std::vector<LoopClosure> out;
  const auto third = [](const std::vector<LoopResult>& all, const auto& fits) { return std::any_of(all.begin(), all.end(), fits); };
  for (const auto& c : ci) {
    for (const auto& l : li) {
      if (!same_imu(c, l)) continue;
      bool found = false;
      for (const auto& x : lc) {
        if (same_camera(c, x) && same_lidar(l, x)) out.push_back(compared(c, l, x)), found = true;
      }
      if (!found) out.push_back(two(c, l, kLidarCamera, lc));
    }
  }
  for (const auto& x : lc) {
    for (const auto& c : ci) {
      if (same_camera(c, x) && !third(li, [&](const LoopResult& l) { return same_imu(c, l) && same_lidar(l, x); })) out.push_back(two(c, x, kLidarImu, li));
    }
    for (const auto& l : li) {
      if (same_lidar(l, x) && !third(ci, [&](const LoopResult& c) { return same_imu(c, l) && same_camera(c, x); })) out.push_back(two(l, x, kCameraImu, ci));
    }
  }
  if (out.empty()) {
    std::vector<const LoopResult*> all;
    for (const auto* v : {&ci, &li, &lc}) {
      for (const auto& r : *v) all.push_back(&r);
    }
    out.push_back(of_others(all));
  }
  return out;
}

}  // namespace mscal::engine
