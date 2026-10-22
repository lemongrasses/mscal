#pragma once

// Capture session for camera intrinsics (ADR-0006): step through an image stream (replay of a
// dataset now; live sources later), detect the target, compute each frame's board parameters and the
// coverage of the accepted frames, and turn the accepted frames into task settings. The GUI capture
// window draws what this reports; the CLI can report the same numbers.
//
// Board parameters and coverage follow ROS camera_calibration (calibrator.py): X, Y = board centre
// with the image shrunk by half the board size, Size = sqrt(board area / image area), Skew = deviation
// of the board's corner angle from 90 deg (all in [0, 1]); a frame is good when the L1 distance of its
// parameters to every accepted frame exceeds 0.2; progress per parameter = covered range / (0.7, 0.7,
// 0.4, 0.5), with the lower ends of Size and Skew taken as 0.

#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "mscal/core/result.hpp"
#include "mscal/model/records.hpp"

namespace mscal::engine {

class Engine;

struct BoardParams {
  double x = 0, y = 0, size = 0, skew = 0;
};

struct CaptureFrame {
  std::size_t index = 0;
  std::int64_t timestamp_ns = 0;
  std::string path;           // absolute
  std::string relative_path;  // relative to the dataset root (the task's `frames` setting)
  bool detected = false;      // a usable board (>= min_corners corners)
  std::vector<std::array<float, 2>> corners;  // image points [px]
  std::array<std::array<float, 2>, 4> outline{};  // outer corners: up-left, up-right, down-right, down-left
  BoardParams params;
  double novelty = 0;         // L1 distance of params to the nearest accepted frame (1e9 when none)
  bool accepted = false;
};

struct CaptureCoverage {
  double x = 0, y = 0, size = 0, skew = 0;  // progress in [0, 1]
  std::size_t accepted = 0;
  bool good_enough = false;  // every bar full, or >= 40 frames (ROS rule)
};

struct CaptureOptions {
  double min_novelty = 0.2;
  int min_corners = 12;
};

class CaptureSession {
 public:
  // Replay of `stream` of a dataset (empty stream: the first image stream); `target` as in the
  // camera_intrinsics task setting (single board; AprilGrid border resolved as the algorithm does).
  static Result<std::unique_ptr<CaptureSession>> open(Engine& engine, const std::string& dataset_id,
                                                      const std::string& stream, const model::Json& target,
                                                      CaptureOptions options = {});
  ~CaptureSession();

  std::size_t frame_count() const;
  int width() const;
  int height() const;
  const std::string& dataset_id() const;
  const std::string& stream() const;
  const model::Json& resolved_target() const;

  // Detects frame `index` (cached) and fills its parameters and novelty against the accepted set.
  Result<CaptureFrame> frame(std::size_t index);
  // Accepts frame `index` if it is detected and novel enough (the ROS rule); returns whether it was.
  Result<bool> offer(std::size_t index);
  // Manual decisions (accept needs a detected frame).
  Status accept(std::size_t index);
  void reject(std::size_t index);

  CaptureCoverage coverage() const;
  std::vector<std::size_t> accepted() const;
  // camera_intrinsics settings for a task over the accepted frames: target, frames (relative paths),
  // max_views >= the number of frames; other keys taken from `base`.
  model::Json task_settings(const model::Json& base = model::Json::object()) const;

 private:
  struct Impl;
  explicit CaptureSession(std::unique_ptr<Impl> impl);
  std::unique_ptr<Impl> impl_;
};

}  // namespace mscal::engine
