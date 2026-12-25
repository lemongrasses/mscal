#pragma once

// Capture session for camera intrinsics (ADR-0006): step through an image stream (a recorded dataset, or
// frames pushed as a live source delivers them, ADR-0008), detect the target, compute each frame's board parameters and the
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
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "mscal/core/result.hpp"
#include "mscal/devices/device.hpp"
#include "mscal/engine/instruction.hpp"
#include "mscal/model/records.hpp"

namespace mscal::engine {

class Engine;
struct TaskSpec;

struct BoardParams {
  double x = 0, y = 0, size = 0, skew = 0;
};

// How much of the board a picture shows, for whoever points the camera. It decides nothing: no check, limit or verdict reads it.
struct BoardInPicture {
  // Of an AprilGrid: a line for a sign, not a limit for a check, which would need its own test. In three recordings of the rig (one board of 144
  // corners, one lens) its attitude was off by over 1 deg in 26 to 39 % of the pictures with 48 to 95 corners, in 0 to 1 % of those with 96 to 143.
  static constexpr double kGridNeeds = 2.0 / 3;

  double found = 0;    // share of the board's corners read in this picture, 0 to 1; 0 when what was read is no use (CaptureFrame::detected)
  double in_view = 0;  // share of them that lies inside the picture, read or not; 0: no board seen
  double needed = 1;   // share that is enough. 1: a checkerboard, found whole or not at all
  // The sides of the whole board, with what lies beyond an edge, as shares of the picture's width and height. 0: not known.
  double wide = 0, high = 0;
  // The board goes on beyond this edge of the picture: left, right, top, bottom. In a picture without it: the edges it went over less than
  // a second before.
  std::array<bool, 4> beyond{};

  bool over_an_edge() const { return beyond[0] || beyond[1] || beyond[2] || beyond[3]; }
  // Too little of it because of where the camera points; not when the rest is in the picture and was not read.
  bool cut() const { return found < needed && in_view < needed && over_an_edge(); }
};

// The same over the last ten seconds of the pictures pushed, by their own times (CaptureFrame::timestamp_ns), not the clock on the wall.
struct BoardLately {
  std::size_t pictures = 0;  // that showed the board or a part of it, or had just lost it over an edge
  std::size_t cut = 0;       // of those: BoardInPicture::cut()
  bool often = false;        // cut in over a quarter of at least ten; it stays so until that is under a tenth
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
  // Why it is accepted or not, as the task keeps it (settings["selection"]): "used", "rejected", "no_board" or
  // "not_searched" (nobody decided), and "duplicate", "moving", "by_hand" or "".
  std::string status = "not_searched", reason;
  // open_task(): what the newest finished run of that task did with it: "solved", "held_out" (kept aside to check the
  // result), "dropped" (an outlier), or "" (not in it, or no run). Being used does not mean that it is in the result.
  std::string in_run;
  BoardInPicture board;  // as push() returns it; empty in frame()
};

// How choose() picks the frames of a recording.
struct ChooseRule {
  std::size_t max_considered = 600;  // evenly spread over the recording: every n-th frame ...
  double max_interval_s = 0.5;       // ... but in a long recording no further apart than this: a board is held for a moment
  // Image widths per second, against the recorded frame just before; 0: not asked, nor when no frame is near in time.
  double max_board_speed = 0.15;
};

// One share done, 0 to below 1, from what choose() reports. How many rounds it takes is not known beforehand: the first
// fills 80 %, each further one half of what is left, so that it neither stands at the end nor goes back.
class ChooseProgress {
 public:
  double at(std::size_t done, std::size_t total);

 private:
  std::size_t before_ = 0, total_ = 0;  // frames of the earlier rounds, and with this one's
  double from_ = 0, to_ = 0, shown_ = 0;
};

struct CaptureCoverage {
  double x = 0, y = 0, size = 0, skew = 0;  // progress in [0, 1]
  double x_min = 0, x_max = 0, y_min = 0, y_max = 0;  // range of the board position over the accepted frames
  std::size_t accepted = 0;
  bool good_enough = false;  // every bar full, or >= 40 frames (ROS rule)
};

// Radial reach of the accepted frames (KI-7, validator 1.2 `radial_coverage`): how far from the principal
// point the data reaches against the area of use the intrinsics will be validated for. An estimate before
// calibration: radii are measured from the image centre, or the principal point of a trial fit when one is given
// (the validator uses the solved one; a few pixels can decide), and the lit image radius from the frames seen so
// far (the validator: up to 60 calibration images).
struct RadialReach {
  enum class State {
    NoData,     // fewer than two accepted frames from separate holds of the board
    Reached,    // the data reaches the area of use: no extrapolation
    Tolerated,  // within one grid cell of it: radial_coverage passes, the band beyond the data is extrapolated
    Short       // more than one cell short: radial_coverage would fail
  };
  State state = State::NoData;
  double centre_x = 0, centre_y = 0;  // image centre (principal point estimate)
  double supported_px = 0;            // reached by the corners of accepted calibration frames from two separate holds of the board
                                      // (the frames the run will hold out for validation, and those the trial
                                      // fit dropped as outliers, not counted)
  double spare_px = 0;                // reached by three: what is left when any one of them is lost
  double cell_px = 0;                 // one coverage-grid cell (the tolerated band)
  double area_px = 0;                 // area of use: declared, else the lit image radius
  bool declared = false;
  double valid_image_px = 0;          // lit image radius of the frames seen
  double corner_px = 0;               // image-corner radius
  double extrapolated_px = 0;         // max(0, area - supported): band where the distortion is extrapolated
  double extrapolation_ratio = 0;     // area / supported (Advisory check, <= 1.5); 0 without data
  // Furthest corner from the centre in each quarter of the image: up-left, up-right, down-right, down-left.
  std::array<double, 4> quarter_px{};
  // Separate visits to each corner of the picture with a picture taken there as far out as radial_coverage needs (the area less one
  // cell; in a corner of the image nearer than that, one cell less than the corner), those held out counted too. A visit ends when
  // the board has not been seen that far out there for 2 s. Zero with `fitted_only`: not counted.
  std::array<std::size_t, 4> visits{};
  std::array<std::int64_t, 4> last_visit_ns{};  // the last such picture taken; 0: none
  // Separate visits, to one corner or to different ones, that the calibration pictures as far out as radial_coverage needs come from:
  // pictures with a visit to a corner in common are one. Also with `fitted_only`.
  std::size_t support_visits = 0;
  double covered = 0;  // coverage_fraction: share of the lit image's grid cells with a corner in them
  int width = 0, height = 0;  // image size; 0 before the first frame
  // Those cells, row by row: whether one counts (its centre is lit) and whether a corner was in it.
  struct Cell {
    bool counted = false, covered = false;
  };
  int columns = 0, rows = 0;
  std::vector<Cell> cells;
};
const char* to_string(RadialReach::State s);

// A trial calibration of the accepted frames, for what cannot be told from the images alone. Solved as the run
// solves them (default camera model, every n-th frame held out, outlier views dropped once); not a result.
struct TrialFit {
  std::size_t views = 0;   // 0: fewer than 8 views, nothing solved
  bool solved = false;
  double tilt_deg = 0;     // the pose_diversity measure: tilt spread in the weakest direction
  double rms_px = 0;
  double cx = 0, cy = 0;   // principal point
  std::vector<std::size_t> used, dropped;  // its frames, and those it left out as outliers, as the run will
  // How it was solved. FullAfter...: the fast fit was not solved, or its error was above the limit given, so it was done again in full.
  enum class How { None, Full, Fast, FullAfterNotSolved, FullAfterError };
  How how = How::None;     // None: fewer than 8 views
};
// Whether a fast trial fit counts (How::Fast), or why it has to be done again in full. An error that is not a number does not count.
TrialFit::How judge_fast_fit(const TrialFit& fast, double up_to_px);

struct CaptureOptions {
  double min_novelty = 0.2;
  int min_corners = 12;
  double declared_area_px = 0;  // area of use declared for the task (radial_coverage threshold); 0 = lit image
  // live(), while the print of an AprilGrid is not stated: the accepted pictures kept to be searched again if the answer
  // changes. The oldest go first; without its picture a frame is then not accepted any more.
  std::size_t kept_bytes = 128u << 20;
  // Collect the lit image area, which radial_reach() needs. Off for camera-IMU: nothing asks for it there, and it takes a part
  // of every picture's time.
  bool lit_area = true;
};

// How many threads search a recording's pictures (preload()) on a computer with `cores` (0: not known): all but two, as a rig's drivers and
// the page run beside it, and at most 8.
unsigned search_threads(unsigned cores);

// What was decided by hand in a task's or run's settings["selection"], in words ("2 left out, 1 added"); "" when nothing.
std::string chosen_by_hand(const model::Json& settings);

class CaptureSession {
 public:
  // Replay of `stream` of a dataset (empty stream: the first image stream); `target` as in the
  // camera_intrinsics task setting (single board; AprilGrid border resolved as the algorithm does).
  static Result<std::unique_ptr<CaptureSession>> open(Engine& engine, const std::string& dataset_id,
                                                      const std::string& stream, const model::Json& target,
                                                      CaptureOptions options = {});
  // A session without a dataset: its frames are those passed to push(), in order. Everything below (novelty,
  // acceptance, coverage, reach) is the same code as for a recording. An AprilGrid whose border width is not
  // stated is probed on the pushed frames until one shows the target; see board_settled().
  static Result<std::unique_ptr<CaptureSession>> live(const model::Json& target, CaptureOptions options = {});
  // The selection of a camera_intrinsics task, to look at or to change: its recording with its frames accepted and the
  // statuses it keeps. The task is only read; task_settings() is for a new one, which names this one (`based_on`).
  // What the task's `frames` says counts, also against its `selection`. `on_done` as for preload().
  static Result<std::unique_ptr<CaptureSession>> open_task(Engine& engine, const std::string& task_id,
                                                           const std::function<bool(std::size_t)>& on_done = {});
  // Detects the target in `image` (raw pixels, or an encoded file with the pixel format `stated` by its stream)
  // and adds it as the next frame. The pixels are not kept.
  Result<CaptureFrame> push(const devices::ImageSample& image, const std::string& stated = "");
  BoardLately board_lately() const;  // of what push() returned; empty for a recording
  ~CaptureSession();

  // Whether the board moved less than `max_speed` (image widths per second) from `before` to `now`; 0: not asked.
  static bool held_still(const CaptureFrame& before, const CaptureFrame& now, double max_speed, int width);

  std::size_t frame_count() const;
  int width() const;
  int height() const;
  const std::string& dataset_id() const;
  const std::string& stream() const;
  const model::Json& resolved_target() const;
  // Ask::OtherBoard with its numbers, when several pictures show a whole checkerboard of another count than the target's (KI-51): instead of
  // asking for a board that is in view already. A few finds of the target's do not hide it (targets::SeenBoards::other). Nothing for an AprilGrid.
  std::optional<Instruction> other_board() const;
  // Which corners of the target frame `index` shows, as its `corners`; empty when the target was not found.
  std::vector<int> corner_ids(std::size_t index) const;

  // Detects frame `index` (cached) and fills its parameters and novelty against the accepted set.
  Result<CaptureFrame> frame(std::size_t index);
  // Reads and searches these frames of the recording on several threads; frame() then returns them at once.
  // `on_done(n)`: n of them are done; returning false stops.
  Status preload(const std::vector<std::size_t>& indices, const std::function<bool(std::size_t)>& on_done = {});
  // Accepts frame `index` if it is detected and novel enough (the ROS rule); returns whether it was.
  Result<bool> offer(std::size_t index);
  // Chooses the frames of a recording, replacing what was accepted: in order of time, each considered frame that shows
  // the board, is new (min_novelty) and in which the board is held still. It depends on the recording and the rule
  // only, never on the computer's speed or the number of threads. Outliers are left to the run, which drops them
  // itself. `on_done(done, total)`: frames searched; returning false stops. The neighbours of frames taken are searched in
  // further rounds, and `total` grows with each: see ChooseProgress.
  Status choose(const ChooseRule& rule, const std::function<bool(std::size_t, std::size_t)>& on_done = {});
  // Manual decisions (accept needs a detected frame). offer() does not take back a frame rejected by hand.
  Status accept(std::size_t index);
  void reject(std::size_t index);

  CaptureCoverage coverage() const;
  // `fitted_only`: of the frames the trial fit used, without those accepted after it began.
  RadialReach radial_reach(const TrialFit* trial = nullptr, bool fitted_only = false) const;
  // live(): how an AprilGrid is printed is guessed from the first picture that shows it, then decided by pictures from the
  // whole collection, as a recording's is. False while they are few. When the answer changes (resolved_target()), the
  // accepted frames are searched again, and those without the board are not accepted any more.
  bool board_settled() const;
  // The trial calibration of the frames accepted now. The job holds copies: it may run on another thread while
  // the session goes on (it takes from a fraction of a second to a few seconds).
  // `fast_up_to_px`: solve it the fast way (KI-16), and in full after all when that fails or its error is above this. Only for the
  // trial that is repeated while collecting: whatever decides afterwards takes the full one.
  std::function<TrialFit()> trial_job(std::optional<double> fast_up_to_px = {}) const;
  // Area of use the task will declare (radial_coverage threshold, px); 0 = the lit image radius.
  void set_declared_area(double radius_px);
  std::vector<std::size_t> accepted() const;
  const std::string& based_on() const;  // the task open_task() read; "" otherwise
  std::size_t lost_on_opening() const;  // its frames in which no board is found now: not accepted any more
  std::map<std::string, std::size_t> run_use() const;  // frames per CaptureFrame::in_run; empty: no run
  std::vector<std::size_t> decided() const;  // frames with a status, in order of time
  // open_task(): that task with this selection, to be created: the same sensors, data, inputs and validation data.
  Result<TaskSpec> changed_task(Engine& engine, const model::Json& base = model::Json::object()) const;
  // camera_intrinsics settings for a task over the accepted frames: target, frames (relative paths),
  // max_views >= the number of frames, and selection: the status of every frame somebody decided on, by which rule and
  // whether by hand (ADR-0008; not read by the algorithm). Other keys from `base`, and from the opened task.
  model::Json task_settings(const model::Json& base = model::Json::object()) const;
  // Acceptance thresholds for that task: those of the opened task, radial_coverage = the declared area of use, if any.
  model::Json task_thresholds(const model::Json& base = model::Json::object()) const;

 private:
  void count_visits(RadialReach& r, const std::vector<std::size_t>& dropped, const std::vector<std::size_t>& support) const;
  struct Impl;
  explicit CaptureSession(std::unique_ptr<Impl> impl);
  std::unique_ptr<Impl> impl_;
};

}  // namespace mscal::engine
