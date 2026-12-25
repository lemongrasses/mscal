#pragma once

// Capture session for camera-IMU (ADR-0006 principles, ADR-0007 §6): what a camera + IMU recording
// offers, shown while it is replayed. The camera frames go through the camera capture session (target
// detection as in the intrinsics capture window); the mean angular rate over one frame interval around
// each frame with the target in view (the run averages the gyro between consecutive poses) feeds the
// rotation excitation the camera_imu validator checks: the square roots of the eigenvalues of the
// angular-rate second moment, the smallest against the rotational_excitation threshold (the task's
// acceptance settings when a task is given, else the default). Per-axis rates say which way to rotate
// more. A full indicator means "this aspect meets its check", not that the calibration passed.
//
// Area of use (benchmark_plan.md addendum 3): as the run, a frame counts only when at least 12 of its corners
// lie within the validated area of use of the camera's Active intrinsics (narrowed by the task's
// intrinsics_area_px); with external intrinsics or none adopted the area is "declared" or "none" and the
// camera-IMU result cannot be formally validated, which the hints say.

#include <array>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "mscal/core/result.hpp"
#include "mscal/data/dataset_reader.hpp"
#include "mscal/engine/capture.hpp"
#include "mscal/engine/instruction.hpp"
#include "mscal/model/records.hpp"

namespace mscal::engine {

class Engine;

struct CameraImuCaptureStatus {
  std::size_t frames_seen = 0;      // frames looked at so far
  std::size_t frames_detected = 0;  // of which with the target
  std::array<double, 3> rate_rms{};  // RMS angular rate per IMU axis while the target is in view [rad/s]
  std::array<double, 3> excitation{};  // sqrt eigenvalues of E[w w^T], smallest first [rad/s]
  double required_rad_s = 0.2;      // rotational_excitation threshold
  // With the camera's intrinsics the two above are what the run would measure from the pairs of neighbouring pictures
  // looked at: turning that the board's pose follows, without the gyro's bias. Equal to the run's when every picture was
  // looked at. Without intrinsics there are no poses: then all turning around the pictures with the target.
  bool as_the_run = false;
  std::size_t pairs_looked_at = 0, pairs_kept = 0;
  // While collecting, a sample of the pairs can say more than all of them: the numbers are then given less their uncertainty.
  bool resting = false;          // while collecting: the rig has not turned for 2 s. The turning is a mean, so rest lowers it
  bool fast_turns_lost = false;  // a third or more of the pictures in fast turning do not show the board
  BoardLately board;             // while collecting: how often the picture's edge cut the board. It changes what is advised, nothing else
  // While collecting (CircleRoom): how far the view can turn with the whole board in the picture [deg], about how far away the board is by that [m], and that it is too
  // near for the guide's circle. For a sign: nothing is judged or advised by it. Not known without the camera's intrinsics.
  std::optional<double> room_deg, away_m;
  bool too_near = false;
  static constexpr std::size_t kMinPairs = 50;  // the run needs as many
  // A sample of the pairs that says so little needs no look at the others; above it, only all of them can say "not enough".
  bool far_too_little() const { return excitation[0] < required_rad_s / 2.5; }
  // After Stop, from such a sample: whether the other pictures can still make it ENOUGH. Without intrinsics that are in force they cannot.
  bool others_can_decide() const { return as_the_run && !intrinsics_stale && !far_too_little(); }
  // How well the turning speeds of camera and IMU go together (the run's correlation_peak; -1: not known). Judged only once the turning is
  // enough: with little of it the number says nothing. While collecting the times are those of arrival, and the number comes out lower than the
  // run's, so only what cannot belong together is refused then (KI-19, docs/evidence/camera_imu_live.md).
  double correlation = -1, required_correlation = 0.9;
  bool collecting = false;
  static constexpr double kBelongTogether = 0.5, kAgreeWell = 0.8;
  double least_correlation() const { return collecting && required_correlation > kBelongTogether ? kBelongTogether : required_correlation; }
  bool turned_enough() const { return as_the_run && pairs_looked_at >= kMinPairs && excitation[0] >= required_rad_s; }
  bool motions_differ() const { return turned_enough() && correlation < least_correlation(); }
  // A stream whose clock failed is timed by arrival now and after Stop, so the number is of the same kind as the check's: then all below its
  // limit is said. Otherwise it comes out lower than the check's, and only what is well below.
  bool clock_failed() const { return camera_clock.failed || imu_clock.failed; }
  bool agree_only_partly() const {
    return collecting && turned_enough() && !motions_differ() && correlation < required_correlation && (clock_failed() || correlation < kAgreeWell);
  }
  // While collecting: which turn each IMU axis is, only when how the IMU lies against the camera is sure enough (kSureDeg) and the
  // camera is upright; Unknown otherwise. It names a turn and decides nothing.
  std::array<RigTurn, 3> turn{};
  double turn_error_deg = -1;    // of that rotation, from leaving out an eighth of the pairs at a time; -1: no estimate
  double accel_dynamic_rms = 0;     // RMS of |a| - median |a| while in view [m/s^2] (translation, information)
  double overlap_s = 0;             // time span where camera frames and IMU samples overlap
  bool clocks_known = true;         // the IMU format carries absolute times
  // What times each stream, as counted last. `..._unsure`: while collecting its clock seems to have jumped, and a few seconds
  // more tell whether it did (data::LiveStreamTimes): until then the numbers may still rest on a clock that is of no use.
  data::StreamClock camera_clock, imu_clock;
  bool camera_unsure = false, imu_unsure = false;
  bool enough = false;              // weakest direction and IMU gaps meet what the run asks, target in view in >= 20 frames
  // As the imu_support check counts, with the frame interval around each frame in view as the pair: an estimate, because
  // the run pairs consecutive posed frames and knows the time shift. Motion across an IMU gap counts towards no rate.
  std::size_t imu_pairs = 0, imu_pairs_with_gap = 0;
  double imu_support = 0;           // share of the pairs without a gap; 0 before the first
  double required_support = 0.5;    // imu_support threshold
  // The lever arm needs IMU data without a gap over two of its windows (1 s) in a row, so short gaps that come often can
  // leave it nothing although most pairs are whole: the same count over the stretch that ends at each frame in view.
  std::size_t imu_stretches = 0, imu_stretches_with_gap = 0;
  bool stretches_enough = true;     // no gap at all, or >= 20 stretches without one (the run needs 20)
  std::vector<std::string> hints;
  std::vector<Instruction> asks;  // of each hint, what it asks for; Ask::Other: words only
  // Area of use of the intrinsics the run will bind ("validated", "validated, narrowed by the task",
  // "declared", "none"); frames_in_area: frames with the target keeping >= 12 corners inside it (the frames the
  // run poses); with source "none" every frame with the target.
  std::string area_source = "none";
  double area_radius_px = 0;
  std::array<double, 2> area_centre_px{};  // principal point of the intrinsics the run will bind (else the image centre)
  bool intrinsics_stale = false;  // the Active intrinsics are no longer valid (their reasons in the status)
  bool intrinsics_adopted = false;  // an Active camera_intrinsics result exists for the camera
  bool intrinsics_external = false;  // the task binds external intrinsics
  std::size_t frames_in_area = 0;
  std::size_t corners_in_area = 0, corners_beyond = 0;
};

// For motions_differ(): what is asked for then. A clock that failed is named instead of how the rig was turned.
Instruction differing_motions(const CameraImuCaptureStatus& s);

struct CameraImuReviewOptions {
  // As the camera_imu task will have them; a given task's values are used when these are left empty / 0.
  std::map<std::string, std::string> input_sources;  // input name -> external parameter set id
  double intrinsics_area_px = 0;
};

// Which of `frames` pictures to look at for a sample of one in `every`: two neighbours at a time, because the turning is counted between
// neighbours, and the twos at uneven distances. At even ones a rig that swings in step with them seems to stand still.
std::vector<std::size_t> neighbouring_pairs(std::size_t frames, std::size_t every);

class CameraImuCaptureSession {
 public:
  // `camera_stream` / `imu_stream` of one dataset; `target` as in the camera_imu task setting.
  static Result<std::unique_ptr<CameraImuCaptureSession>> open(Engine& engine, const std::string& dataset_id,
                                                               const std::string& camera_stream, const std::string& imu_stream,
                                                               const model::Json& target, const model::Task* task = nullptr,
                                                               const CameraImuReviewOptions& options = {});
  // A session without a dataset (ADR-0008): camera frames and IMU samples are pushed as a live source delivers them,
  // timed as the run will time the recording, and status() is computed by the same code as for a recording. `camera_sensor`:
  // the workspace sensor whose Active intrinsics give the area of use. Not thread-safe: push and status from one
  // thread (or under one lock).
  static Result<std::unique_ptr<CameraImuCaptureSession>> live(Engine& engine, const std::string& camera_sensor,
                                                               const model::Json& target, const model::Task* task = nullptr,
                                                               const CameraImuReviewOptions& options = {});
  void push_imu(const devices::ImuSample& sample);
  // Every picture the camera delivers, in order and before a later one is pushed, also those that are not pushed: which time a
  // stream goes by is told from all of its samples (data::LiveStreamTimes). push_frame() does it for its own picture.
  void frame_arrived(const devices::Stamp& stamp);
  // The streams' own times are ROS header stamps. Before the first sample.
  void set_ros_stamps();
  // How many pictures the camera delivered, with those that are not pushed (0: not known, as if few had been looked at).
  void set_frames_arrived(std::size_t n);
  // The interval between the camera's frames [s], also when only some of them are pushed (default 0.05).
  void set_frame_interval(double seconds);
  Result<CaptureFrame> push_frame(const devices::ImageSample& image, const std::string& stated = "");
  ~CameraImuCaptureSession();

  CaptureSession& camera();
  std::size_t frame_count() const;
  // Detects frame `index` (cached) and adds the IMU samples around it when the target is in view.
  Result<CaptureFrame> frame(std::size_t index);
  // Indicators over the frames looked at so far.
  // `count_again` false: what goes by time (the turning, the IMU's gaps, fast turns) as it was counted last. While collecting a count
  // goes over all samples again.
  CameraImuCaptureStatus status(bool count_again = true) const;
  // camera_imu task settings: the resolved target; other keys from `base`.
  model::Json task_settings(const model::Json& base = model::Json::object()) const;

 private:
  struct Impl;
  explicit CameraImuCaptureSession(std::unique_ptr<Impl> impl);
  std::unique_ptr<Impl> impl_;
};

}  // namespace mscal::engine
