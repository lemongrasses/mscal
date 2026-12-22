#pragma once

// Where one sensor sits and how it is turned relative to the other, for display: the page draws it, the terminal prints
// it, both from this one structure (docs/direction.md, rule 6). Nothing here is stored and nothing decides anything.
//
// Frames:
// The result holds T_cam_imu / T_lidar_imu: p_sensor = R p_imu + t.
// The drawing uses the sensor in the IMU's axes: position -R^T t, axes the columns of R^T, computed once in the engine.
// LiDAR + camera is the same with the LiDAR in the IMU's place: T_cam_lidar, p_camera = R p_lidar + t, and the drawing has
// the camera in the LiDAR's axes. "The reference" below is the IMU or that LiDAR.
// "Once" is sensor_pose(); neither the page nor the terminal turns anything around.
//
// The reference's axes are the only directions known. How they lie on the rig or the vehicle is not, so nothing is called
// "front" or "up".

#include <array>
#include <optional>
#include <string>
#include <vector>

#include "mscal/engine/engine.hpp"
#include "mscal/model/records.hpp"

namespace mscal::engine {

// What the checks say against the position of a result that may have passed: lever_arm_support, when it is below its limit
// or was not recorded. The one source of the words on the page, of those in the terminal and of the dashed line. "" when
// there is nothing to say. `measured_only`: not when it was not recorded.
std::string position_note(const std::string& kind, const model::Validation& validation, bool measured_only = false);

enum class PoseStanding { Passed, Candidate, NotPassed, OutOfDate, NotChecked };

struct PoseAxis {
  std::string name;                    // "x", "y", "z": the sensor's own axis
  std::string means;                   // what the data defines it as ("right in the picture"); "" when nothing
  std::array<double, 3> direction{};   // in the reference's axes, length 1
  std::string nearest;                 // the reference's axis it is nearest to, with its sign: "+z"
  double off_deg = 0;                  // the angle between the two
};

struct SensorPose {
  std::string sensor, reference;       // "camera" | "LiDAR"; "IMU" | "LiDAR"
  bool has_position = false;           // false: the result has none, and offset_m means nothing
  std::array<double, 3> offset_m{};    // the sensor's origin in the reference's axes
  std::array<PoseAxis, 3> axes;
  PoseStanding standing = PoseStanding::NotPassed;
  std::string standing_text;           // in words, for the picture
  // Whether the checks support this part. One that is not is drawn dashed, with the note; both are false when the result
  // did not pass.
  bool position_supported = false, turning_supported = false;
  std::string note;                    // position_note() when that is why the position is dashed; "" otherwise
  std::string sentence;                // the whole in words
  std::vector<std::string> numbers;    // position and axes, exact
};

// Every kind that holds an extrinsic; nothing for another kind or a run without a usable rotation. `candidate`: the
// algorithm's accuracy is not formally accepted (AlgorithmInfo::caution). `validation` null: not checked yet.
std::optional<SensorPose> sensor_pose(const model::Run& run, const model::Validation* validation, bool candidate);
// These also say when a result that passed is out of date.
std::optional<SensorPose> sensor_pose(Engine& engine, const model::Run& run, const model::Validation* validation);
std::optional<SensorPose> sensor_pose(Engine& engine, const SlotStatus& slot);

// The three views of the drawing, each along one of the reference's axes. Seen from the side named, `right` points right and
// `up` points up; none of them is mirrored (right x up points to the viewer).
struct PoseSide {
  int right, up;
  int toward;     // the axis along which one looks ...
  int sign;       // ... and from which end: +1 its tip points at the viewer
  const char* seen_from;
};
inline constexpr std::array<PoseSide, 3> kPoseSides{{{0, 1, 2, +1, "+z"}, {0, 2, 1, -1, "−y"}, {1, 2, 0, +1, "+x"}}};

std::string length_text(double metres);         // "6.5 cm"; from 10 m on in metres
std::string signed_length_text(double metres);  // "+6.5 cm", "−6.5 cm"; "0.0 cm" has none

}  // namespace mscal::engine
