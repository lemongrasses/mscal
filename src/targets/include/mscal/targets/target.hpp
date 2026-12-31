#pragma once

// Calibration target geometry and per-image detection (ported from legacy
// backends/target_detection, backends/opencv_detectors, backends/apriltag_detector).

#include <array>
#include <filesystem>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <variant>
#include <vector>

#include <nlohmann/json.hpp>
#include <opencv2/core.hpp>

#include "mscal/core/result.hpp"

namespace mscal::targets {

// Inner-corner counts: `rows` along the image vertical, `cols` along the horizontal
// (OpenCV patternSize = (cols, rows)). Points are row-major, id = r * cols + c.
// One size for square squares, or two for a print that is not to the same scale both ways (ADR-0013). Never both: use col_m() and row_m().
struct Checkerboard {
  int rows = 0;
  int cols = 0;
  double square_size_m = 0.0;
  double col_spacing_m = 0.0, row_spacing_m = 0.0;  // from one column of corners to the next, and from one row to the next
  bool two_sizes() const { return col_spacing_m != 0.0 || row_spacing_m != 0.0; }
  double col_m() const { return two_sizes() ? col_spacing_m : square_size_m; }
  double row_m() const { return two_sizes() ? row_spacing_m : square_size_m; }
};

// Kalibr / EuRoC AprilGrid (tag36h11). Object frame: z = 0, +x across tag columns,
// +y down tag rows, pitch = tag_size * (1 + tag_spacing). Corner id = tag_id * 4 + k,
// k = apriltag's p[k] order (identity map, verified on EuRoC cam_april in legacy M5av).
struct AprilGrid {
  int tag_rows = 0;
  int tag_cols = 0;
  double tag_size_m = 0.0;
  double tag_spacing = 0.0;  // ratio of gap to tag size
  std::string tag_family = "tag36h11";
  int min_detected_tags = 4;
  int subpix_window = 2;  // cornerSubPix half-window in px (0 = off; not applied after separate_corners)
  // A tag is left out when one of its corners, as handed out, is nearer than this to the edge of the picture [px, from the centres of the
  // outermost pixels]. A tag partly outside is still read, with corners put just inside (KI-35). 0 = off, the default: with 4, as Kalibr's
  // minBorderDistance, whole tags near the edge are lost too, and signs against it fired (benchmark plan, 9i).
  double edge_margin_px = 0.0;
  // Black border width of each tag in bits: 1 (AprilTag standard), 2 (Kalibr's default
  // generator, e.g. EuRoC and TUM-VI), or 0 = auto. Calibration runs resolve auto once per
  // run by probing; a detector created with 0 tries 1 then 2 per image.
  int tag_border_bits = 0;
  int upsample = 1;  // detect on an image upsampled by this factor (1 = off)
  // Shrink black regions by this many pixels before tag detection. On a print whose tags touch the corner squares all black
  // can run into one region, in which AprilRobotics finds no tag (TUM-VI). It also changes how corners are found: at the
  // crossing of the tag's edges, without the sub-pixel step on the image. So which value is better depends on the camera too,
  // not on the board alone: on large tags 1, on small ones 0. 0 = off, -1 = auto (calibration runs compare 0 and 1 once per
  // run, docs/evidence/aprilgrid_print.md; a bare detector treats it as 0).
  int separate_corners = -1;
  // True when the program decided the field above from pictures (camera_intrinsics::resolve_target) and nobody stated it.
  bool border_decided = false, corners_decided = false;
  // AprilRobotics detector tuning (defaults are the library's).
  double decode_sharpening = 0.25;
  double quad_sigma = 0.0;
  int max_hamming = 2;
};

// Several checkerboards of unknown size with one square size, all visible in one image
// (e.g. KITTI's calibration scene). Each board is detected with its own grid (rows x cols
// inner corners, orientation arbitrary). Corner id = board << 16 | row << 8 | col; object
// points are per board (z = 0, origin at the board's first detected corner).
struct CheckerboardSet {
  double square_size_m = 0.0;
  int min_corners = 12;  // smallest board kept (rows * cols)
};

using TargetConfig = std::variant<Checkerboard, AprilGrid, CheckerboardSet>;

std::string type_name(const TargetConfig& t);
Status validate(const TargetConfig& t);
// Points of one complete target (0 for CheckerboardSet: board sizes are found per image).
int point_count(const TargetConfig& t);
std::array<double, 3> object_point(const TargetConfig& t, int point_id);
// The print of one complete target, from its first black edge to its last along x and y: {x0, y0, x1, y1}. Empty for a CheckerboardSet.
std::optional<std::array<double, 4>> print_edges(const TargetConfig& t);
// Board index of a corner id (0 for single-board targets).
int board_of(const TargetConfig& t, int point_id);
constexpr int set_point_id(int board, int row, int col) { return (board << 16) | (row << 8) | col; }

// Kalibr-style target YAML (target_type/targetType: aprilgrid | checkerboard).
// Optional besides Kalibr's own fields, how an AprilGrid is printed: tagBorderBits (1 or 2) and separateCorners (0 or 1);
// and edgeMarginPx, how near to the picture's edge a tag may be (0 = everywhere, also when it is missing).
// A checkerboard has squareSizeMeters, or colSpacingMeters and rowSpacingMeters.
Result<TargetConfig> load_kalibr_yaml(const std::filesystem::path& path);
// JSON form stored in task settings: {"type": "aprilgrid", "tag_rows": 6, ...}. A checkerboard with two square sizes has "col_spacing_m" and
// "row_spacing_m" and no "square_size_m"; equal ones are read, and so written, as one. Fields that are not known are refused with two sizes.
nlohmann::json to_json(const TargetConfig& t);
Result<TargetConfig> from_json(const nlohmann::json& j);

// How an AprilGrid is printed, as a run keeps it (diagnostics[kPrintKey]) and as it is said beside a result: two results of
// the same board calculated with different prints may not look alike (KI-17). Null and empty for other boards.
constexpr const char* kPrintKey = "board_print";
nlohmann::json print_record(const TargetConfig& t);
std::string print_note(const nlohmann::json& diagnostics);
// The settings of a board without what the program decided: for a new task, which has other pictures to decide it from.
nlohmann::json as_stated(nlohmann::json target);

// The pattern of squares seen while looking for one checkerboard, whatever its count.
struct SeenBoard {
  int rows = 0, cols = 0;  // inner corners; the longer side is called as that of the board looked for
  bool whole = false;      // it ends inside the picture on all sides: this is the board's count. Otherwise it has at least so many
};

// Corners found in one image.
struct Detection {
  std::vector<int> ids;
  std::vector<std::array<double, 2>> image_points;  // pixels
  // Checkerboard only, also when the board was not found: what was seen of it, and whether OpenCV's search was needed, which is slow
  // when it finds nothing.
  std::optional<SeenBoard> seen;
  bool full_search = false;
  bool found() const { return !ids.empty(); }
};

// Over many pictures: which checkerboard is in them when the one looked for is not (KI-51). For other targets it never says anything.
class SeenBoards {
 public:
  explicit SeenBoards(const TargetConfig& looked_for);
  void add(const Detection& d);
  // Whole boards of one other count were seen: in kLeast pictures or more, in more than whole ones of the count looked for, and in more than
  // a quarter of those the board was found in. With too small a count set, a piece of the board is found where the rest is out of the
  // picture, so finds alone do not tell that the count is right.
  std::optional<SeenBoard> other() const;
  static constexpr std::size_t kLeast = 3;
  static constexpr int kLeastCorners = 20;  // of a board that is named: a few tiles or shelves can look like a smaller one

 private:
  std::array<int, 2> looked_for_{};  // rows, columns; 0: no checkerboard
  std::size_t found_ = 0;
  std::map<std::array<int, 2>, std::size_t> whole_;
};

class Detector {
 public:
  virtual ~Detector() = default;
  // `gray` must be 8-bit single channel. Not thread-safe: use one detector per thread.
  virtual Detection detect(const cv::Mat& gray) = 0;
};

// How one checkerboard is searched (KI-51). Look: cv::findChessboardCorners, but not in a picture where a quick look for the pattern of
// squares shows that the board cannot be whole in it. OpenCv: without that look, as until 0.2.0~rc1; for comparing.
enum class BoardSearch { Look, OpenCv };

// `fast`: for showing large live images on a slow computer. The board is searched at half size and its corners refined
// at full size; small or distant boards can be missed. Never for data a result is computed from.
Result<std::unique_ptr<Detector>> make_detector(const TargetConfig& target, bool fast = false, BoardSearch search = BoardSearch::Look);

}  // namespace mscal::targets
