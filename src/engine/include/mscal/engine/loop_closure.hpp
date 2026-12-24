#pragma once

// Whether the three results that hold a mounting agree with each other: camera + IMU, LiDAR + IMU and LiDAR + camera go round in a loop.
// A cross-check and nothing more: worked out when it is shown, stored nowhere, with no limit, and it changes the standing of no result.
//
// Frames, as in sensor_pose.hpp: p_cam = T_cam_imu p_imu, p_lidar = T_lidar_imu p_imu, p_cam = T_cam_lidar p_lidar. So
//   T_cam_imu  should equal  T_cam_lidar ∘ T_lidar_imu.
// The turn is the angle between the two. The distance is that between the camera's two places in the IMU's axes, -R^T t of each: with
// another turn the difference of the two t is another number, and this one is what can be drawn.
//
// What it cannot see: which of the three is off; an error in the camera's own calibration as far as both of its results share it; and where
// the LiDAR's own origin is, which goes out of the product.
//
// The times do not close: LiDAR + camera is solved in a scene that stands still and holds no time shift.

#include <array>
#include <optional>
#include <string>
#include <vector>

#include "mscal/engine/engine.hpp"

namespace mscal::engine {

// p_to = R p_from + t, metres.
struct Mounting {
  std::array<std::array<double, 3>, 3> R{};
  std::array<double, 3> t{};
};
Mounting composed(const Mounting& c_from_b, const Mounting& b_from_a);  // c_from_a
Mounting turned_round(const Mounting& b_from_a);                        // a_from_b
std::array<double, 3> place_of(const Mounting& sensor_from_imu);        // the sensor's origin in the IMU's axes

struct LoopGap {
  double turn_deg = 0, distance_m = 0;
  std::array<double, 3> direct{}, through_lidar{};  // the camera's two places in the IMU's axes
};
LoopGap loop_gap(const Mounting& cam_imu, const Mounting& cam_lidar, const Mounting& lidar_imu);

// One of the three.
struct LoopResult {
  std::string kind, name;                // "camera_imu", "camera + IMU"
  std::string run_id;
  std::vector<std::string> ids, sensors;  // of its two sensors, in the order of the kind; their names
  std::string computed;                  // the day the run ended, UTC: when it was recorded is not stored
  bool usable = true;                    // false: no gap is worked out with it
  bool out_of_date = false, candidate = false;
  std::string standing;                  // in words
  std::string own_figure;                // what it says of its own spread; that is not its accuracy
  std::optional<Mounting> mounting;      // as stored
  std::optional<double> shift_s;         // t_imu = t_sensor + this; LiDAR + camera has none
};
// `issues`: what stands against it, of its slot when it is adopted, else Engine::run_issues(). `validation` null: not checked yet.
LoopResult loop_result(Engine& engine, const model::Run& run, const model::Validation* validation, const std::vector<SlotIssue>& issues);

enum class LoopState {
  Compared,      // all three: the gap is there
  NotUsable,     // all three, but one of them did not pass or cannot be read: no gap
  TwoOfThree,    // the third is worked out from the other two
  OtherSensors,  // results that do not belong to one camera, one IMU and one LiDAR
};

// A sensor as it is drawn, in the IMU's axes.
struct LoopSensor {
  std::string name;                                 // "camera" | "LiDAR"
  bool through_lidar = false;                       // the camera as the other two results place it
  bool worked_out = false;                          // no result holds it and the IMU together
  std::array<double, 3> place{};
  std::array<std::array<double, 3>, 3> axes{};      // its own x, y, z, each of length 1
};

struct LoopClosure {
  LoopState state = LoopState::OtherSensors;
  std::vector<LoopResult> results;
  std::optional<LoopGap> gap;             // Compared
  std::string gap_text;                   // "0.42° and 12.3 mm"
  std::vector<LoopSensor> sensors;        // Compared: the LiDAR, the camera, the camera through the LiDAR; TwoOfThree: the LiDAR, the camera
  std::string missing_kind;               // TwoOfThree
  std::string missing;                    // TwoOfThree, in words: "No LiDAR + camera result in use for these sensors."
  std::optional<Mounting> worked_out;     // TwoOfThree: the missing one, not measured; none when one of the two is not usable
  std::optional<double> lidar_after_camera_s;  // t_lidar = t_cam + this, from the two results with a time shift; no check
  std::string sentence;                   // the whole in words
  std::vector<std::string> numbers, limits;    // exact figures; what it cannot see
};

// The three, whichever they are; OtherSensors when they do not belong together.
LoopClosure loop_closure(const LoopResult& camera_imu, const LoopResult& lidar_imu, const LoopResult& lidar_camera);
// The adopted ones, one for each camera, IMU and LiDAR that belong together. Empty when fewer than two of the three kinds are in use.
// `slots`: Engine::active_slots(), which the caller has.
std::vector<LoopClosure> loop_closures(Engine& engine, const std::vector<SlotStatus>& slots);

// The same for every size of the gap: there is no limit that would make one small or large.
inline constexpr const char* kLoopMeaning =
    "The smaller the gap, the better the three agree. If it is large, at least one of them is off; this cannot say which.";

}  // namespace mscal::engine
