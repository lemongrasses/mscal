#pragma once

// Is the board bent (KI-23)? Its shape is solved from the corners a run has stored, together with the camera and the poses.
// Rule, controls and limit: docs/evidence/benchmark_plan.md, amendments 9e and 9f. Internal header.

#include <optional>
#include <string>
#include <vector>

#include "camera_intrinsics.hpp"

namespace mscal::algorithms::camera_intrinsics {

constexpr const char* kBoardShapeCheck = "board_shape";
constexpr double kBentBoardMm = 3.0;            // what the method can tell from flat on public boards; less can harm a result too
constexpr double kBetweenRecordingsMm = 0.5;    // how much one board differs between recordings beyond a solve's own uncertainty

// How far the ends lie behind the board's middle [mm], along its rows and along its columns; plus: the middle stands out towards
// the camera. `_u`: uncertainty, with kBetweenRecordingsMm in it. The twist is solved and not judged.
struct BoardShape {
  enum class State { Bent, Quiet, CannotTell, NotChecked };
  State state = State::NotChecked;
  double rows_mm = 0, rows_u_mm = 0, columns_mm = 0, columns_u_mm = 0, twist_mm = 0;
  double rows_own_u_mm = 0, columns_own_u_mm = 0;  // without kBetweenRecordingsMm
  bool k3_solved = false;                          // solved here though the run's camera has none
  std::string sentence;                            // for the state, to be read by itself
  bool has_values() const { return state != State::NotChecked; }
  std::string numbers() const;                     // empty without values
  Json to_json() const;
};

// The state the values and their uncertainties give at a limit, and its sentence.
void judge(BoardShape& shape, double limit_mm = kBentBoardMm);

// `views`: the calibration views of the run. Nothing of the run is changed.
BoardShape board_shape(const CameraModel& camera, const std::vector<View>& views, const std::optional<targets::TargetConfig>& target);

}  // namespace mscal::algorithms::camera_intrinsics
