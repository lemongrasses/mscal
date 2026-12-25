#pragma once

// Target-based camera intrinsics (pinhole-radtan, pinhole-equi) on OpenCV.
// Internal header: exposed to tests, not to engine/apps.

#include <array>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <opencv2/core.hpp>

#include "mscal/algorithms/algorithm.hpp"
#include "mscal/data/dataset_reader.hpp"
#include "mscal/targets/target.hpp"

namespace mscal::algorithms::camera_intrinsics {

constexpr const char* kAlgorithmId = "camera_intrinsics.opencv";
// 1.4: AprilGrid tags at the edge of the picture can be left out, a setting, off by default (KI-35).
// 1.3: AprilGrid corners without the half pixel they were off by (KI-18). 1.2: how an AprilGrid is printed is decided by how well its
// corners fit a flat board (KI-17).
// 1.4.1 (KI-51): a picture in which a checkerboard cannot be whole is told by a quick look and not searched further. Boards found before are
// found the same, to the last bit; one exception is known, a find that was no board, at half size only, which no run uses.
constexpr const char* kAlgorithmVersion = "1.4.1";
constexpr const char* kValidatorId = "camera_intrinsics.reprojection";
// 1.1: independent frames, pose diversity, distortion range. 1.2 (KI-7): area of use (valid image radius),
// radial coverage, distortion monotonic over the area of use. 1.3 (KI-15): the reach counts one hold of the board once.
// 1.4 (KI-18): the pictures of an independent recording are searched without the half pixel of AprilGrid corners.
// 1.5 (KI-23): Advisory board_shape, whether the board seems bent.
// 1.6 (KI-35): in the pictures of an independent recording, AprilGrid tags at the edge are left out when the run left them out (a setting,
// off by default).
constexpr const char* kValidatorVersion = "1.6.0";

// Camera model as stored in Run results.
//   pinhole-radtan: dist = [k1, k2, p1, p2]          (Kalibr "radtan", OpenCV with k3 = 0)
//                   or [k1, k2, p1, p2, k3]          (OpenCV 5-coefficient form, estimate_k3)
//   pinhole-equi:   dist = [k1, k2, k3, k4]          (Kalibr "equidistant" == OpenCV fisheye)
struct CameraModel {
  std::string model;
  int width = 0;
  int height = 0;
  double fx = 0, fy = 0, cx = 0, cy = 0;
  std::vector<double> dist;

  bool is_fisheye() const { return model == "pinhole-equi"; }
  cv::Matx33d K() const { return {fx, 0, cx, 0, fy, cy, 0, 0, 1}; }
  // OpenCV distortion vector (k1, k2, p1, p2, k3) for the radtan model.
  std::vector<double> opencv_radtan() const {
    return {dist[0], dist[1], dist[2], dist[3], dist.size() > 4 ? dist[4] : 0.0};
  }
  Json to_json() const;
  static Result<CameraModel> from_json(const Json& j);
};

// Whether a record's version is older than major.minor (false when it cannot be read).
bool before(const std::string& version, int major, int minor);
// Whether this is a camera calibration from AprilGrid corners that were up to half a pixel off (KI-18, before 1.3).
bool from_shifted_corners(const model::Run& run);

// One target observation used by the solver/validator.
struct View {
  int frame_index = 0;
  std::int64_t timestamp_ns = 0;
  std::string image;  // path relative to the dataset root
  std::vector<int> ids;
  std::vector<cv::Point2f> image_points;
  std::vector<cv::Point3f> object_points;
  // Pose from the solver (calibration views only).
  cv::Vec3d rvec{0, 0, 0}, tvec{0, 0, 0};
  bool has_pose = false;
};

Json views_to_json(const std::vector<View>& views);
Result<std::vector<View>> views_from_json(const Json& j);

std::vector<cv::Point2f> project(const CameraModel& cam, const std::vector<cv::Point3f>& obj,
                                 const cv::Vec3d& rvec, const cv::Vec3d& tvec);
// Pose of a view with intrinsics held fixed. False also where the corners do not fix one: all on one line, which leaves the
// turn about that line open (KI-41).
bool solve_pose(const CameraModel& cam, View& view);
// For a run's message: how many views (`one`, `many`: "picture", "pictures") were left out as solve_pose found no pose; "" for 0.
std::string no_pose_note(std::size_t count, const std::string& one, const std::string& many);
// RMS over all points of the views (uses each view's pose).
double rms_error(const CameraModel& cam, const std::vector<View>& views, std::vector<double>* per_view);

struct SolveResult {
  bool ok = false;
  std::string message;
  CameraModel camera;
  double rms = 0;
  std::vector<double> per_view_rms;
  std::vector<int> dropped_views;  // indices into the input that the solver rejected
  Json std_devs;                   // parameter standard deviations, if the solver provides them
};

// Full: as every result is solved. Fast (pinhole-radtan only, the fisheye model does not know it): the equations by LU instead of
// SVD, and no std_devs; many times quicker with many views. On equations it cannot solve, LU stops early without saying so: `rms` is
// then still that of the camera returned, but the camera may not be the best one. For a trial while collecting, never for a result (KI-16).
enum class Effort { Full, Fast };
// Solves intrinsics (and per-view poses, written back into `views`).
SolveResult solve(const std::string& model, cv::Size image_size, std::vector<View>& views,
                  bool estimate_k3 = false, Effort effort = Effort::Full);

// Fraction of an 8x6 grid of image cells containing at least one observed corner.
double coverage_fraction(const std::vector<View>& views, cv::Size image_size);

// Validation measures (validator 1.1, KI-5).
// Distinct images among the views (several boards in one image are one frame).
std::size_t distinct_frames(const std::vector<View>& views);
double median(std::vector<double> v);  // of the finite values; NaN without any
// The outlier rule between the two solutions of a run, also for a trial fit that is to foresee the run: the views left
// without those the solver could not pose and those with an RMS above factor x the median (at least 0.5 px), whose
// indices go to `outliers`.
constexpr double kOutlierFactor = 3.0;
std::vector<View> without_outliers(const std::vector<View>& views, const std::vector<double>& per_view_rms, double factor,
                                   std::vector<std::size_t>* outliers = nullptr);
// Spread of the target's tilt relative to the optical axis over the posed views, in the weakest
// direction: sqrt of the smallest eigenvalue of the covariance of (atan(nx/|nz|), atan(ny/|nz|)) of the
// target normals, in degrees. 0 when every view has the same tilt or the tilt varies about one axis only.
double tilt_spread_deg(const std::vector<View>& views);
// Whether the radial distortion is monotonic (the model invertible) out to the image corners:
// r_d(r) for pinhole-radtan (r up to 10, about 84 deg), theta_d(theta) for pinhole-equi (theta up to
// 180 deg). corner_radius: the largest distorted normalised radius of the four image corners;
// reachable_radius: the largest distorted radius before the function folds or the range ends.
struct DistortionRange {
  bool monotonic_to_corners = false;
  double corner_radius = 0, reachable_radius = 0;
};
DistortionRange distortion_range(const CameraModel& cam);
// Largest distorted normalised radius of any observed corner (the extent of the data).
double observed_radius(const CameraModel& cam, const std::vector<View>& views);
// Image-corner distorted radius over observed_radius: how far the model is used beyond the data
// (1 = corners observed).
double extrapolation_ratio(const CameraModel& cam, const std::vector<View>& views);

// Validator 1.2 (KI-7, benchmark_plan.md addendum 2). Radii in pixels from the principal point.
// Per-pixel maximum over the images (8-bit gray, Gaussian blur sigma 2 px); empty when none is readable.
cv::Mat lit_maximum(const std::vector<cv::Mat>& gray_images);
// Largest radius whose 2 px ring is at least half lit (lit: >= 10 % of the maximum image's 99th
// percentile); the image-corner radius for an empty maximum image (strict fallback).
double valid_image_radius(const cv::Mat& lit_max, double cx, double cy, cv::Size size);
double corner_radius_px(double cx, double cy, cv::Size size);
// The coverage grid's cell size, min(W/8, H/6).
double grid_cell_px(cv::Size size);
// Where a board is in the picture and how it is turned, as ROS camera_calibration measures it: position, size and skew, each in
// [0, 1]. Used to tell whether a picture is new (the capture session) and whether two pictures are one hold (below).
struct BoardPose {
  double x = 0, y = 0, size = 0, skew = 0;
};
// Outer corners of the detected grid (up-left, up-right, down-right, down-left on the board), from the board coordinates.
std::array<cv::Point2f, 4> board_outline(const std::vector<cv::Point3d>& object_points, const std::vector<cv::Point2f>& image_points);
BoardPose board_pose(const std::array<cv::Point2f, 4>& outline, const std::vector<cv::Point2f>& image_points, cv::Size size);
double pose_distance(const BoardPose& a, const BoardPose& b);  // sum of the four differences

// Validator 1.3 (KI-15): two pictures of a board that was not moved in between see the same thing twice, with the same error of
// the board or of the corner search in both. They are one hold when their poses are alike and they were taken shortly after each
// other. Pictures without times (all the same, or counted) are one hold when alike.
constexpr double kAlikePose = 0.2;                          // CaptureOptions::min_novelty: what the page calls the same
constexpr std::int64_t kOneHoldNs = 2'000'000'000;
struct FrameReach {
  double radius_px = 0;           // the frame's furthest corner from the principal point
  std::int64_t timestamp_ns = 0;
  BoardPose pose;                 // of the board that corner is on
};
struct Reach {
  double any_two_px = 0;    // reached by two frames, whichever they are (validator 1.2)
  double two_holds_px = 0;  // the largest radius that two frames reach which are not one hold: radial_coverage. One more frame never
                            // makes it less.
  double three_holds_px = 0;  // reached by three of which no two are one hold, taken from the furthest inwards; never more than
                              // two_holds_px, as any two of the three are such a pair. One more frame can make it less.
};
// Frames in order of time; of equally far ones the earlier comes first. 0 where there are no such frames.
Reach reach_of(std::vector<FrameReach> frames);
Reach reach_of(double cx, double cy, const std::vector<View>& views, cv::Size size);
// The cells coverage_fraction_within counts, row by row: `counted` when the cell's centre lies within valid_radius_px,
// `hit` when a corner is in it (a corner beyond the image edge counts for the cell nearest to it).
struct CoverageCells {
  struct Cell {
    bool counted = false, hit = false;
  };
  int columns = 0, rows = 0;
  std::vector<Cell> cells;
};
CoverageCells coverage_cells(const std::vector<View>& views, cv::Size size, double cx, double cy, double valid_radius_px);
// coverage_fraction with the cells whose centre lies beyond valid_radius_px left out of the denominator.
double coverage_fraction_within(const std::vector<View>& views, cv::Size size, double cx, double cy, double valid_radius_px);

// Shared by target-based algorithms (camera intrinsics, camera-IMU).
// Uniformly spaced subset of [0, n) with at most m elements (m = 0: all).
std::vector<std::size_t> spread(std::size_t n, std::size_t m);
// Resolves AprilGrid tag_border_bits == 0 by probing up to 20 frames (records counts in *probe), several at a time
// (`threads`: probe_open_prints()).
Result<targets::TargetConfig> resolve_target(const targets::TargetConfig& target,
                                             const std::vector<data::ImageFrame>& frames,
                                             const CancelToken& cancel, const ProgressFn& progress, Json* probe, int threads = 0);
// The same over `count` 8-bit gray images from `gray_image` (a live source has no files yet). `fast`: make_detector.
Result<targets::TargetConfig> resolve_target(const targets::TargetConfig& target, std::size_t count,
                                             const std::function<cv::Mat(std::size_t)>& gray_image,
                                             const CancelToken& cancel, const ProgressFn& progress, Json* probe, bool fast = false, int threads = 1);
// The parts of resolve_target(), for a caller that goes on counting. A print: (tag border bits, separate corners).
using Print = std::pair<int, int>;
using PrintCounts = std::map<Print, std::size_t>;  // tags read with each
constexpr std::size_t kMinPrintBlocks = 4;
struct PrintFit {
  std::array<std::size_t, 2> found{};   // blocks of 2 x 2 tags, not separated and separated
  // Their typical fit: the geometric mean, so that a block counts by how many times better one of the two is. A picture
  // blurred by movement fits badly with both and says nothing; with the median it would count as much as a sharp one.
  std::array<double, 2> px{};
  std::array<std::size_t, 2> blocks{};  // what it is taken over
  bool same_blocks = false;             // the blocks both find; else, as these are too few, each its own
};
// What pictures of the board say about how it is printed.
struct PrintEvidence {
  PrintCounts tags;
  // How well the corners fit a flat board, not separated and separated: for each block of 2 x 2 neighbouring tags in a
  // picture, the RMS distance [px] of its 16 corners from the best plane-to-picture mapping; NaN where one of them is not found.
  std::vector<std::array<float, 2>> fit;
  void add(const PrintEvidence& more);
  PrintFit typical_fit() const;
};
// The prints the grid leaves open; with `counts`, only those with the border that read more tags in all.
std::vector<Print> open_prints(const targets::AprilGrid& grid, const PrintCounts* counts = nullptr);
// `detectors`: kept from call to call (the same grid and `fast`), as making one takes as long as a search with it.
// `known`: for a single picture, what a print that is not among `prints` has found in it already.
using PrintDetectors = std::map<Print, std::unique_ptr<targets::Detector>>;
Result<PrintEvidence> probe_prints(const targets::AprilGrid& grid, const std::vector<Print>& prints, std::size_t count,
                                   const std::function<cv::Mat(std::size_t)>& gray_image, const CancelToken& cancel, bool fast,
                                   PrintDetectors& detectors, const std::map<Print, targets::Detection>& known = {});
// probe_prints() for all prints the grid leaves open, over `count` pictures on `threads` threads (0: half of the computer, at
// most 4). The evidence is the same with any number. With more than one, `gray_image` is called from several threads at once.
Result<PrintEvidence> probe_open_prints(const targets::AprilGrid& grid, std::size_t count, const std::function<cv::Mat(std::size_t)>& gray_image,
                                        const CancelToken& cancel, bool fast, int threads);
// Fills in what the grid leaves open. Corners separated or not (owner, 2026-12-22; KI-17): the one whose corners fit a flat
// board better. When one of the two finds almost none, there is nothing to compare: then the one that finds the board. Whole
// blocks are counted for that, not tags: on TUM-VI at 512 px the wrong one reads as many tags, but never two beside each other.
// The border: the one that read more tags, both ways of searching together.
targets::AprilGrid decide_print(targets::AprilGrid grid, const PrintEvidence& evidence);
struct DetectionBatch {
  std::vector<targets::Detection> detections;  // aligned with `picked`
  cv::Size image_size;
};
// Parallel detection over frames[picked[k]]; stops early when cancelled.
Result<DetectionBatch> detect_frames(const std::vector<data::ImageFrame>& frames, const std::vector<std::size_t>& picked,
                                     const targets::TargetConfig& target, int threads, const CancelToken& cancel,
                                     const ProgressFn& progress);

AlgorithmInfo make_info();
void register_builtin(Registry& reg);

}  // namespace mscal::algorithms::camera_intrinsics
