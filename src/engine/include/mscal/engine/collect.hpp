#pragma once

// Collect: record from a device and say, while it records, whether the data is enough (ADR-0008). The simple
// page of the GUI and `mscal collect` are front ends of this; neither decides anything itself.
//
//   device -> Collector -> Recorder (an ordinary dataset folder)
//                       -> live capture session -> judge_*() -> CollectStatus (bars, ENOUGH / NOT ENOUGH, what to do)
//   stop()  -> the recording is closed, imported, and judged again from its files by the same judge_*().
//
// Only the verdict on the recording (state Ready) lets a task be made; the live one guides the user. "Enough" means
// the recording meets these indicators, derived from the checks the validator applies later. It is not a calibration
// result: the validation of the run decides.
//
// Camera intrinsics: only frames that show the board in a new place, held still, are written, so the recording is
// small and the run uses exactly the frames that were judged. Camera-IMU: every frame and IMU sample is written;
// the target is searched in the newest frame whenever the search is free, and in an even subset afterwards.

#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "mscal/core/result.hpp"
#include "mscal/devices/device.hpp"
#include "mscal/engine/camera_imu_capture.hpp"
#include "mscal/engine/capture.hpp"
#include "mscal/engine/engine.hpp"

namespace mscal::engine {

enum class CollectKind { CameraIntrinsics, CameraImu };
const char* to_string(CollectKind k);  // the calibration kind: "camera_intrinsics" | "camera_imu"

// One thing the recording needs, as shown: how far it is and whether it is met.
struct CollectBar {
  std::string id, label, text;
  double progress = 0;  // [0, 1]
  bool ok = false;
  bool required = true;  // false: makes the result better, but does not decide
};

struct CollectVerdict {
  bool enough = false;
  std::vector<CollectBar> bars;
  std::string next;                // the one thing to do now, in plain words
  std::vector<std::string> notes;  // what will limit the result even when the bars are full
};

// Enough: what the validation checks later and the pictures can already tell: tilt (pose_diversity), corners
// (radial_coverage), covered area (coverage_fraction), fit (rms_px), number of views. The position bars of ROS
// camera_calibration guide the user and do not decide: a recording can pass without filling them.
struct IntrinsicsLimits {
  double tilt_deg = 5.0, rms_px = 1.0, covered = 0.4;  // the checks' defaults; limits_of() reads them from the validator
};
IntrinsicsLimits limits_of(const Engine& engine);
CollectVerdict judge_intrinsics(const CaptureCoverage& coverage, const RadialReach& reach, const TrialFit& trial,
                                const IntrinsicsLimits& limits = {});
// `duration_s`: length of the recording so far.
CollectVerdict judge_camera_imu(const CameraImuCaptureStatus& status, double duration_s);
// What to change in the recording when this check of the validation fails, in plain words ("" when unknown).
std::string collect_advice(const std::string& check_id);
// The same for a result's check; a skipped one gives its own reason: nothing was measured, so nothing to collect better.
std::string collect_advice(const model::CheckResult& check);

// The workspace's sensor of this role; "" when there is none. An error when there are several: a page for one camera
// and one IMU must not choose between them silently.
Result<std::string> find_collect_sensor(Engine& engine, model::SensorRole role);
// The same, added ("camera", "imu") when there is none.
Result<std::string> collect_sensor(Engine& engine, model::SensorRole role);

// The live source: topics of ROS 2 drivers that already run (devices/ros2_device.hpp). The defaults are the
// rig's; the domain and localhost settings apply when mscal's environment does not set them.
struct RosSource {
  std::string camera_topic = "/basler/image_raw";
  std::string imu_topic = "/openrtk330/imu/data_raw";
  int domain_id = 10;
  bool localhost_only = true;
};
// The hardware gates for it (devices/gates.hpp), read now, and the file that opens the second one, which only the
// owner creates.
struct LiveGate {
  bool in_build = false, enabled = false;
  fs::path policy_file;
  bool open() const { return in_build && enabled; }
};
LiveGate live_gate();
// Refused while a gate is closed. The camera alone for the intrinsics.
Result<std::unique_ptr<devices::Device>> live_source(const RosSource& source, CollectKind kind);
// A recorded dataset played in real time, with the streams this calibration needs.
Result<std::unique_ptr<devices::Device>> replay_source(const fs::path& dataset, CollectKind kind);

struct CollectRequest {
  CollectKind kind = CollectKind::CameraIntrinsics;
  Json target;                // as the task setting
  std::string camera_sensor;  // workspace sensors the streams are bound to
  std::string imu_sensor;     // camera-IMU only
  fs::path out_dir;           // new folder; empty: <workspace>/recordings/<time>_<kind>
  double max_duration_s = 600;  // the recording is closed after this long
  std::uint64_t min_free_bytes = 2ull << 30;
  // Intrinsics: a frame is taken only when the board moves slower than this across the image [image widths / s]
  // (motion blur moves the corners). 0 = no limit.
  double max_board_speed = 0.15;
};

enum class CollectState { Connecting, Recording, Checking, Ready, Failed };

struct CollectStatus {
  CollectState state = CollectState::Connecting;
  double elapsed_s = 0;         // recording time
  std::size_t camera_frames = 0, imu_samples = 0;  // received
  std::size_t camera_lost = 0, imu_lost = 0;       // lost before mscal received them, where the source counts them
  std::size_t imu_unusable = 0;                    // IMU samples with a value that is not a number
  std::size_t analysed = 0;     // frames searched for the target
  std::size_t with_target = 0;
  std::size_t taken = 0;        // intrinsics: frames kept for the calibration
  double camera_hz = 0, imu_hz = 0;
  bool moving_too_fast = false;  // intrinsics: the last frame with the board was skipped for that
  CollectVerdict verdict;       // live until state Ready, then that of the recording
  std::vector<std::string> warnings;  // about the data itself (clock, drops, missing streams)
  double check_progress = 0;    // state Checking
  std::string dataset_id;       // state Ready
  fs::path folder;
  std::string error;            // state Failed
  bool kept = false;            // state Failed: `folder` holds what was recorded until then; it is not imported
};

// A frame as the live view shows it.
struct CollectPreview {
  std::size_t serial = 0;  // 0: none yet
  int width = 0, height = 0;
  double scale = 1;        // preview pixels per image pixel
  std::vector<std::uint8_t> gray;  // width x height
  std::vector<std::array<float, 2>> corners;  // preview pixels
  bool detected = false, taken = false;
};

class Collector {
 public:
  // Returns at once; connecting, recording and checking run on the collector's thread. `engine` must outlive it.
  static Result<std::unique_ptr<Collector>> start(Engine& engine, std::unique_ptr<devices::Device> device, CollectRequest request);
  ~Collector();  // stops; a recording that was not finished stays on the disk, not imported

  // Ends the recording; the check of the recording follows (state Checking, then Ready or Failed).
  void stop();
  CollectStatus status() const;
  // The newest analysed frame, when it is newer than `after`.
  bool preview(CollectPreview& out, std::size_t after) const;
  // State Ready: the task over this recording (Engine::create_task).
  Result<TaskSpec> task() const;
  const CollectRequest& request() const;

 private:
  struct Impl;
  explicit Collector(std::unique_ptr<Impl> impl);
  std::unique_ptr<Impl> impl_;
};

}  // namespace mscal::engine
