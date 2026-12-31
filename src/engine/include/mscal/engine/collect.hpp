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
// Every picture and IMU sample is written. While it records, the target is searched in the newest frame whenever the
// search is free; that guides the user and decides nothing. After stop(), camera intrinsics: the pictures are chosen
// from the recording (CaptureSession::choose: the board in a new place, held still), the verdict is about those, and
// the task uses exactly those and says why not the others. Camera-IMU: the target is searched in an even subset.

#include <array>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "mscal/core/result.hpp"
#include "mscal/devices/device.hpp"
#include "mscal/engine/camera_imu_capture.hpp"
#include "mscal/engine/capture.hpp"
#include "mscal/engine/engine.hpp"
#include "mscal/engine/instruction.hpp"
#include "mscal/engine/lidar_imu_capture.hpp"

namespace mscal::engine {

enum class CollectKind { CameraIntrinsics, CameraImu, LidarImu };
const char* to_string(CollectKind k);  // the calibration kind: "camera_intrinsics" | "camera_imu" | "lidar_imu"
// What a kind records. Switches without a default: a new kind is a compile error (-Wswitch) wherever it is not handled.
constexpr bool uses_camera(CollectKind k) {
  switch (k) {
    case CollectKind::CameraIntrinsics:
    case CollectKind::CameraImu: return true;
    case CollectKind::LidarImu: return false;
  }
  return false;
}
constexpr bool uses_imu(CollectKind k) {
  switch (k) {
    case CollectKind::CameraIntrinsics: return false;
    case CollectKind::CameraImu:
    case CollectKind::LidarImu: return true;
  }
  return false;
}
constexpr bool uses_lidar(CollectKind k) {
  switch (k) {
    case CollectKind::CameraIntrinsics:
    case CollectKind::CameraImu: return false;
    case CollectKind::LidarImu: return true;
  }
  return false;
}

// One thing the recording needs, as shown: how far it is and whether it is met.
struct CollectBar {
  std::string id, label, text;
  double progress = 0;  // [0, 1]
  bool ok = false;
  bool required = true;  // false: makes the result better, but does not decide
  double limit_at = 1;   // where the limit is on the bar: 1 = full is the goal; less = an error, which must stay left of it
  std::string same_as;   // of a result: the bar of the recording that measures the same thing; shown once, this one
};

// Camera: where the pictures show the board, to be drawn (docs/direction.md). The numbers are those the bars are judged
// by; who draws it works out no limit. In image pixels.
struct CollectMap {
  int width = 0, height = 0;  // 0: nothing to draw
  double centre_x = 0, centre_y = 0;
  double reached_px = 0;  // two pictures reach this far from the centre (bar "reach"; three with a margin, and from two visits) ...
  double needed_px = 0;   // ... and have to reach this far; not the image corner: the check allows one cell less
  int columns = 0, rows = 0;  // the cells of bar "area", row by row
  std::vector<RadialReach::Cell> cells;
  std::optional<std::array<double, 2>> go_to;  // the place `next` speaks of; none when it speaks of something else
  // Of a result only: the area of use. Between reached_px and here the lens model continues without pictures ("less
  // sure"); beyond it nothing was checked. needed_px is 0 then, unless the pictures did not reach far enough.
  double area_px = 0;
};

// Camera + IMU: how much of the turning each of the IMU's own axes has, to be drawn. The same shares as the bars "rate_x"
// to "rate_z" and "weakest". The axes are the IMU's; how they lie on the rig is not known to mscal.
struct CollectTurns {
  std::array<double, 3> share{};  // turning about x, y, z against what is needed, [0, 1]
  std::array<bool, 3> ok{};
  double apart = 0;     // the weakest direction, turned about on its own (bar "weakest"), [0, 1]
  bool apart_ok = false;
  int next = -1;        // the axis `next` asks for; -1: none
  bool one_at_a_time = false;  // `next` asks to turn about one axis at a time
  std::array<RigTurn, 3> turn{};  // what a turn about x, y, z is on the rig, when that is known (camera + IMU, collecting)
};

struct CollectVerdict {
  bool enough = false;
  std::vector<CollectBar> bars;
  CollectMap map;
  std::optional<CollectTurns> turns;  // camera + IMU and LiDAR + IMU
  std::string next;                // the one thing to do now, in plain words: sentence(ask) ...
  Instruction ask;                 // ... of this. Ask::Other: `next` has words of its own
  std::optional<int> corner;       // intrinsics: `next` asks for this one, as RadialReach::quarter_px counts them
  std::vector<std::string> notes;  // what will limit the result even when the bars are full
  Missing short_of = Missing::Nothing;  // what one of the notes is about, when there is a name for it. It decides nothing
  bool too_short = false;          // camera + IMU: recorded for less than the time asked for (bar "time")
};

// Enough: what the validation checks later and the pictures can already tell: tilt (pose_diversity), corners
// (radial_coverage), covered area (coverage_fraction), fit (rms_px), number of views. The position bars of ROS
// camera_calibration guide the user and do not decide: a recording can pass without filling them.
struct IntrinsicsLimits {
  double tilt_deg = 5.0, rms_px = 1.0, covered = 0.4;  // the checks' defaults; limits_of() reads them from the validator
};
IntrinsicsLimits limits_of(const Engine& engine);
// How far beyond the limits. The recording as a whole is judged by the limits themselves. While collecting, more is
// asked for: after Stop other pictures are chosen and other ones held out, and the principal point, which the reach is
// measured from, still moves by some pixels with every trial fit. Sizes: docs/adr/0008, "Steady while collecting".
struct IntrinsicsMargin {
  std::size_t pictures = 0;
  double tilt = 1, covered = 1, rms = 1;  // times the limit
  double reach_cells = 0;                 // this part of the tolerated grid cell is not used up
  bool spare_picture = false;             // the reach holds without any one of the pictures
  std::size_t visits = 0;                 // the pictures it is made of come from this many visits to the corners
};
inline constexpr IntrinsicsMargin kLiveMargin{5, 1.2, 1.1, 0.95, 0.05, true, 2};
CollectVerdict judge_intrinsics(const CaptureCoverage& coverage, const RadialReach& reach, const TrialFit& trial,
                                const IntrinsicsLimits& limits = {}, const IntrinsicsMargin& margin = {});
// While collecting: ENOUGH is said once kLiveMargin is met, also by the pictures that are in the trial fit already
// (`fitted`: radial_reach(&trial, true)), and with the board's print settled. Said once (`said`), it stays as long as the
// limits themselves are met: a limit that moved a little takes nothing back, a fit that got worse does.
CollectVerdict judge_intrinsics_live(const CaptureCoverage& coverage, const RadialReach& reach, const RadialReach& fitted,
                                     const TrialFit& trial, const IntrinsicsLimits& limits, bool board_settled, bool said);
// A picture held still but not taken, as it is too like one taken before, in the very corner that is asked for: `next` says what to
// change instead of asking for that corner again. Far enough out: another tilt; less than one grid cell short of it: also how much
// further. True when it did.
bool ask_for_another_pose(CollectVerdict& verdict, const CaptureFrame& refused);
// `duration_s`: length of the recording so far.
// `said_enough`: it said ENOUGH before. While a clock is unsure it stays with that, but does not say it for the first time.
CollectVerdict judge_camera_imu(const CameraImuCaptureStatus& status, double duration_s, bool said_enough = false);
// While collecting camera + IMU: when a stream's clock turns out to be of no use, all of it is timed by arrival from then on. If that takes
// ENOUGH back, the reason is asked about instead of what the numbers alone would say ("not the same motion"), until ENOUGH is there again.
class ClockWatch {
 public:
  // After each verdict. `said_enough`: before this one.
  void watch(const CameraImuCaptureStatus& status, bool said_enough, CollectVerdict& verdict);

 private:
  bool camera_ran_ = false, imu_ran_ = false;
  Ask why_ = Ask::Other;
};
// LiDAR + IMU (candidate only, KI-4): the indicators and limits of LidarImuCaptureSession, which are those of the run's
// checks. Whether the LiDAR follows the scans shows only in the run, and the note says so.
CollectVerdict judge_lidar_imu(const LidarImuCaptureStatus& status);
// What to do about a check of the validation that did not pass, in one plain sentence (check_advice; "" when unknown). A
// skipped one gives its own reason: nothing was measured, so nothing to collect better.
// `too_short`: as CollectVerdict::too_short.
std::string collect_advice(CollectKind kind, const model::CheckResult& check, bool too_short = false);

// A validated result as the page shows it.
struct CollectResult {
  bool passed = false;
  std::vector<CollectBar> bars;      // what did not pass, and the few numbers that say how good it is
  std::vector<std::string> advice;   // what to do about what did not pass, each thing once; empty when it passed
  std::vector<std::string> notes;    // collect_result_notes()
  std::vector<std::string> details;  // the exact words of the checks that did not pass
  CollectMap map;                    // camera only
  Missing missing = Missing::Nothing;  // what the first of `advice` is about, when there is a name for it
  Missing also = Missing::Nothing;     // and the second
};
CollectResult collect_result(CollectKind kind, const model::Run& run, const model::Validation& validation, bool too_short = false);

// What else to know about a result, none of it deciding: pictures chosen by hand, and for camera-IMU how little unbroken
// motion the lever arm had (lever_arm_support, when it is below its limit); for LiDAR-IMU also that the LiDAR's turning and
// the gyro's disagree, and by how much (gyro_*).
std::vector<std::string> collect_result_notes(CollectKind kind, const model::Run& run, const model::Validation& validation);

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
// The camera itself, read through its SDK without ROS (devices/native_camera.hpp): the one that the owner's camera.json names, `serial`
// empty or the same. The camera alone: there is no IMU read directly. For the command line; the page has no such source.
Result<std::unique_ptr<devices::Device>> direct_camera_source(const std::string& serial, CollectKind kind);
// A recorded dataset played in real time, with the streams this calibration needs. A recording by mscal comes with the stamps and
// the delays it was made with.
Result<std::unique_ptr<devices::Device>> replay_source(const fs::path& dataset, CollectKind kind);

struct CollectRequest {
  CollectKind kind = CollectKind::CameraIntrinsics;
  Json target;                // as the task setting
  std::string camera_sensor;  // workspace sensors the streams are bound to
  std::string imu_sensor;     // camera-IMU and LiDAR-IMU
  std::string lidar_sensor;   // LiDAR-IMU only
  fs::path out_dir;           // new folder; empty: <workspace>/recordings/<time>_<kind>
  double max_duration_s = 600;  // the recording is closed after this long
  std::uint64_t min_free_bytes = 2ull << 30;
  std::function<std::uint64_t(const fs::path&)> free_space;  // for tests; empty: the file system is asked
  // Intrinsics: a frame is taken only when the board moves slower than this across the image [image widths / s]
  // (motion blur moves the corners). 0 = no limit.
  double max_board_speed = 0.15;
};

// A collection in <workspace>/recordings that was never judged: cut off while it recorded (the program or the computer
// stopped), or closed before its check. Only reads; newest first.
struct UnfinishedCollection {
  fs::path folder;
  CollectKind kind = CollectKind::CameraIntrinsics;
  bool cut_off = false;
  std::string when;  // "2026-12-17 16:30"
};
std::vector<UnfinishedCollection> unfinished_collections(Engine& engine);
// It is not listed again. The files stay.
Status leave_collection(Engine& engine, const fs::path& folder);

enum class CollectState { Connecting, Recording, Checking, Ready, Failed };

struct CollectStatus {
  CollectState state = CollectState::Connecting;
  double elapsed_s = 0;         // recording time
  std::size_t camera_frames = 0, imu_samples = 0, lidar_scans = 0;  // received
  // Lost before mscal received them: as the source counts them; pictures and scans also as the device's own stamps tell (KI-54), whichever is more.
  std::size_t camera_lost = 0, imu_lost = 0, lidar_lost = 0;
  // Pictures are being lost now: so many of the last ones, by the camera's own stamps. Told, as a warning too, while it records; 0 of 0: it is not so.
  struct Losing {
    std::size_t missing = 0, of = 0;
  } losing;
  std::size_t imu_unusable = 0;                    // IMU samples with a value that is not a number
  std::size_t analysed = 0;     // frames searched for the target
  std::size_t with_target = 0;
  BoardLately board;            // state Recording: of the pictures looked at lately. With an AprilGrid, step 1 wants parts of the board too
  std::optional<double> room_deg, away_m;  // camera + IMU, state Recording: as in CameraImuCaptureStatus, and too_near. For a sign; `verdict` does not know them
  bool too_near = false;
  // Intrinsics: frames for the calibration. While it records, what the live view would take; then, what was chosen
  // from the recording.
  std::size_t taken = 0;
  TrialFit::How trial = TrialFit::How::None;  // intrinsics: how the trial fit behind `verdict` was solved. Not shown, not stored
  double camera_hz = 0, imu_hz = 0, lidar_hz = 0;
  bool moving_too_fast = false;  // intrinsics: the last frame with the board was skipped for that
  bool too_similar = false;      // intrinsics: in the corner asked for, but one like it is taken already (ask_for_another_pose)
  CollectVerdict verdict;       // live until state Ready, then that of the recording
  std::vector<std::string> camera_settings;  // a camera read directly: how it is set, devices::camera_settings_lines
  Json device_report;                        // the same, after the recording: devices::device_report_lines
  std::vector<std::string> timed;     // camera + IMU: what times each stream, "Camera: timed by its own clock"; empty: nothing to choose
  std::vector<std::string> warnings;  // about the data itself (clock, drops, missing streams)
  double disk_left_s = -1;      // state Recording: until the disk is full, at the pace so far; -1: not known
  double check_progress = 0;    // state Checking
  std::string dataset_id;       // state Ready
  fs::path folder;
  std::string error;            // state Failed
  bool kept = false;            // state Failed: `folder` holds what was recorded until then; no task uses it
};

// A frame as the live view shows it.
struct CollectPreview {
  std::size_t serial = 0;  // 0: none yet
  int width = 0, height = 0;
  double scale = 1;        // preview pixels per image pixel
  std::vector<std::uint8_t> gray;  // width x height
  std::vector<std::array<float, 2>> corners;  // preview pixels
  bool detected = false, taken = false;
  BoardInPicture board;
};

class Collector {
 public:
  // Returns at once; connecting, recording and checking run on the collector's thread. `engine` must outlive it.
  static Result<std::unique_ptr<Collector>> start(Engine& engine, std::unique_ptr<devices::Device> device, CollectRequest request);
  // Judges a recording that is on the disk already (`request.out_dir`), as after stop(). One that was cut off is
  // recovered first, which changes its files: incomplete rows are dropped (devices::recover_recording); a warning of
  // the status says how many.
  static Result<std::unique_ptr<Collector>> judge(Engine& engine, CollectRequest request);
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
  static Result<std::unique_ptr<Collector>> make(Engine& engine, std::unique_ptr<devices::Device> device, CollectRequest request);
  explicit Collector(std::unique_ptr<Impl> impl);
  std::unique_ptr<Impl> impl_;
};

}  // namespace mscal::engine
