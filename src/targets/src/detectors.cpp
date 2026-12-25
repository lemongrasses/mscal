// Target detectors. AprilTag C headers are confined to this file.

#include <algorithm>
#include <cmath>
#include <cstring>
#include <unordered_set>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

#include "board_look.hpp"
#include "checkerboard_set.hpp"
#include "mscal/targets/target.hpp"

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wconversion"
#pragma GCC diagnostic ignored "-Wpedantic"
extern "C" {
#include "apriltag.h"
#include "tag36h11.h"
}
#pragma GCC diagnostic pop

namespace mscal::targets {
namespace {

class CheckerboardDetector final : public Detector {
 public:
  CheckerboardDetector(Checkerboard board, bool fast, BoardSearch search) : board_(board), fast_(fast), search_(search) {}

  Detection detect(const cv::Mat& gray) override {
    Detection out;
    std::vector<cv::Point2f> corners;
    cv::Mat small;
    if (fast_) cv::resize(gray, small, {}, 0.5, 0.5, cv::INTER_AREA);
    if (!find(fast_ ? small : gray, corners, out)) return out;
    if (fast_) {  // pixel centres at integers: x = 2 (x' + 0.5) - 0.5
      for (auto& p : corners) p = {2 * p.x + 0.5f, 2 * p.y + 0.5f};
    }
    // The refinement window must stay inside one square, or corners drift to a neighbour
    // (a fixed 11 px half-window broke distant boards with ~18 px squares).
    double spacing = 1e9;
    for (int r = 0; r < board_.rows; ++r) {
      for (int c = 0; c < board_.cols; ++c) {
        const auto& p = corners[static_cast<std::size_t>(r * board_.cols + c)];
        if (c + 1 < board_.cols) spacing = std::min(spacing, static_cast<double>(cv::norm(p - corners[static_cast<std::size_t>(r * board_.cols + c + 1)])));
        if (r + 1 < board_.rows) spacing = std::min(spacing, static_cast<double>(cv::norm(p - corners[static_cast<std::size_t>((r + 1) * board_.cols + c)])));
      }
    }
    const int half = std::clamp(static_cast<int>(spacing * 0.4), 2, 11);
    cv::cornerSubPix(gray, corners, cv::Size(half, half), cv::Size(-1, -1),
                     cv::TermCriteria(cv::TermCriteria::EPS + cv::TermCriteria::MAX_ITER, 30, 0.001));
    out.ids.reserve(corners.size());
    out.image_points.reserve(corners.size());
    for (std::size_t i = 0; i < corners.size(); ++i) {
      out.ids.push_back(static_cast<int>(i));
      out.image_points.push_back({corners[i].x, corners[i].y});
    }
    return out;
  }

 private:
  // Where the board's corners are, to a few pixels, in the order of their ids. In `out` only what was seen and done.
  // OpenCV's search takes ten times as long on a picture without the board as on one with it (KI-51). The look only spares it where the
  // board cannot be whole in the picture; where the corners are is never its word, so a board that is found is found as before.
  bool find(const cv::Mat& gray, std::vector<cv::Point2f>& corners, Detection& out) const {
    if (search_ == BoardSearch::Look) {
      const auto look = detail::look_for_board(gray, board_.rows, board_.cols, fast_ ? kEdge / 2 : kEdge);
      const bool rows_longer = board_.rows >= board_.cols;
      if (look.rows > 0) out.seen = SeenBoard{rows_longer ? look.cols : look.rows, rows_longer ? look.rows : look.cols, look.whole};
      if (!look.possible) return false;
    }
    out.full_search = true;
    const int flags = cv::CALIB_CB_ADAPTIVE_THRESH | cv::CALIB_CB_NORMALIZE_IMAGE;
    return cv::findChessboardCorners(gray, cv::Size(board_.cols, board_.rows), corners, flags) &&
           corners.size() == static_cast<std::size_t>(board_.rows * board_.cols);
  }

  static constexpr float kEdge = 4;  // [pixels] OpenCV's search takes corners as near to the picture's edge as about this (4.4 seen), not nearer
  Checkerboard board_;
  bool fast_;
  BoardSearch search_;
};

// One AprilTag decoder for tag36h11 with a given black-border width.
class TagDecoder {
 public:
  TagDecoder(int border_bits, const AprilGrid& g, bool fast) {
    family_ = tag36h11_create();
    if (border_bits == 2) {
      // Kalibr-style 2-bit border: data bits move one cell inwards.
      for (uint32_t i = 0; i < family_->nbits; ++i) {
        family_->bit_x[i] += 1;
        family_->bit_y[i] += 1;
      }
      family_->width_at_border = 10;
      family_->total_width = 12;
    }
    detector_ = apriltag_detector_create();
    apriltag_detector_add_family_bits(detector_, family_, g.max_hamming);
    detector_->nthreads = 1;
    detector_->quad_decimate = fast ? 2.0f : 1.0f;  // quads at half size, edges refined at full size
    detector_->quad_sigma = static_cast<float>(g.quad_sigma);
    detector_->decode_sharpening = g.decode_sharpening;
    detector_->refine_edges = true;
  }
  ~TagDecoder() {
    apriltag_detector_destroy(detector_);
    tag36h11_destroy(family_);
  }
  TagDecoder(const TagDecoder&) = delete;
  TagDecoder& operator=(const TagDecoder&) = delete;

  zarray_t* detect(image_u8_t* im) { return apriltag_detector_detect(detector_, im); }

 private:
  apriltag_family_t* family_ = nullptr;
  apriltag_detector_t* detector_ = nullptr;
};

class AprilGridDetector final : public Detector {
 public:
  AprilGridDetector(AprilGrid grid, bool fast) : grid_(std::move(grid)) {
    if (grid_.tag_border_bits != 2) decoders_.push_back(std::make_unique<TagDecoder>(1, grid_, fast));
    if (grid_.tag_border_bits != 1) decoders_.push_back(std::make_unique<TagDecoder>(2, grid_, fast));
  }

  Detection detect(const cv::Mat& gray) override {
    // Small tags (e.g. TUM-VI 512x512) decode far more reliably on an upsampled image.
    const int factor = std::max(1, grid_.upsample);
    cv::Mat src = gray;
    if (factor > 1) cv::resize(gray, src, cv::Size(), factor, factor, cv::INTER_LINEAR);
    if (grid_.separate_corners > 0) {  // dilating white shrinks black regions
      const int k = 2 * grid_.separate_corners + 1;
      cv::Mat thinned;  // not in place: `src` can be the caller's image
      cv::dilate(src, thinned, cv::getStructuringElement(cv::MORPH_RECT, cv::Size(k, k)));
      src = thinned;
    }
    image_u8_t* im = image_u8_create(static_cast<unsigned>(src.cols), static_cast<unsigned>(src.rows));
    for (int y = 0; y < src.rows; ++y) {
      std::memcpy(im->buf + static_cast<std::size_t>(y) * static_cast<std::size_t>(im->stride),
                  src.ptr<unsigned char>(y), static_cast<std::size_t>(src.cols));
    }
    Detection out;
    for (auto& dec : decoders_) {
      out = decode(*dec, im);
      if (out.found()) break;
    }
    image_u8_destroy(im);
    if (!out.found()) return out;
    if (factor > 1) {  // back to original pixels (pixel centres at integers: x = (x' + 0.5) / f - 0.5)
      for (auto& p : out.image_points) {
        p[0] = (p[0] + 0.5) / factor - 0.5;
        p[1] = (p[1] + 0.5) / factor - 0.5;
      }
    }
    if (grid_.separate_corners > 0) {
      // Shrinking black moved each quad corner ~sep*sqrt(2) px towards the tag centre (in the
      // detection image); push it back out along that diagonal before sub-pixel refinement.
      const double shift = grid_.separate_corners * std::sqrt(2.0) / factor;
      for (std::size_t t = 0; t + 3 < out.image_points.size(); t += 4) {
        double cx = 0, cy = 0;
        for (std::size_t k = 0; k < 4; ++k) cx += out.image_points[t + k][0] / 4, cy += out.image_points[t + k][1] / 4;
        for (std::size_t k = 0; k < 4; ++k) {
          auto& p = out.image_points[t + k];
          const double dx = p[0] - cx, dy = p[1] - cy, n = std::hypot(dx, dy);
          if (n > 0) p = {p[0] + dx / n * shift, p[1] + dy / n * shift};
        }
      }
    }
    // Sub-pixel corner refinement with a small window (tag corners touch the black
    // squares between tags on a Kalibr grid, so a large window would drift). Not after
    // separation: measured worse than the edge-fitted quad corners (EuRoC forced 0.44 -> 1.55 px,
    // TUM-VI 1024 0.25 -> 1.14 px calibration RMS).
    if (grid_.subpix_window > 0 && grid_.separate_corners <= 0) {
      std::vector<cv::Point2f> pts;
      pts.reserve(out.image_points.size());
      for (const auto& p : out.image_points) pts.emplace_back(static_cast<float>(p[0]), static_cast<float>(p[1]));
      cv::cornerSubPix(gray, pts, cv::Size(grid_.subpix_window, grid_.subpix_window), cv::Size(-1, -1),
                       cv::TermCriteria(cv::TermCriteria::EPS + cv::TermCriteria::MAX_ITER, 30, 0.01));
      for (std::size_t i = 0; i < pts.size(); ++i) out.image_points[i] = {pts[i].x, pts[i].y};
    }
    return away_from_the_edge(std::move(out), gray.size());
  }

 private:
  Detection decode(TagDecoder& dec, image_u8_t* im) const {
    Detection out;
    zarray_t* dets = dec.detect(im);
    const int tag_count = grid_.tag_rows * grid_.tag_cols;
    std::unordered_set<int> seen;
    for (int i = 0; i < zarray_size(dets); ++i) {
      apriltag_detection_t* det = nullptr;
      zarray_get(dets, i, &det);
      if (det == nullptr || det->id < 0 || det->id >= tag_count) continue;
      if (!seen.insert(det->id).second) continue;  // duplicate id: drop
      for (int k = 0; k < 4; ++k) {
        out.ids.push_back(det->id * 4 + k);
        // The library counts from the edge of the first pixel, everything here from its centre (KI-18).
        out.image_points.push_back({det->p[k][0] - 0.5, det->p[k][1] - 0.5});
      }
    }
    apriltag_detections_destroy(dets);
    if (static_cast<int>(seen.size()) < grid_.min_detected_tags) return Detection{};
    return out;
  }

  // A setting, off by default. Without the tags that have a corner too near to the edge of the picture: partly outside it, a tag is
  // still read, and its corners are put just inside (KI-35). Judged on the corners as handed out; the others do not change.
  Detection away_from_the_edge(Detection all, cv::Size size) const {
    if (grid_.edge_margin_px <= 0) return all;
    Detection out;
    for (std::size_t t = 0; t + 3 < all.image_points.size(); t += 4) {
      const auto near = [&](const std::array<double, 2>& p) {
        return std::min({p[0], p[1], size.width - 1 - p[0], size.height - 1 - p[1]}) < grid_.edge_margin_px;
      };
      const auto first = all.image_points.begin() + static_cast<std::ptrdiff_t>(t);
      if (std::any_of(first, first + 4, near)) continue;
      out.ids.insert(out.ids.end(), all.ids.begin() + static_cast<std::ptrdiff_t>(t), all.ids.begin() + static_cast<std::ptrdiff_t>(t + 4));
      out.image_points.insert(out.image_points.end(), first, first + 4);
    }
    if (static_cast<int>(out.ids.size() / 4) < grid_.min_detected_tags) return Detection{};
    return out;
  }

  AprilGrid grid_;
  std::vector<std::unique_ptr<TagDecoder>> decoders_;
};

class CheckerboardSetDetector final : public Detector {
 public:
  explicit CheckerboardSetDetector(CheckerboardSet set) : set_(set) {}

  Detection detect(const cv::Mat& gray) override {
    Detection out;
    const auto corners = detail::find_corners(gray, params_);
    int board = 0;
    for (const auto& g : detail::grow_boards(corners, params_)) {
      if (g.rows * g.cols < set_.min_corners || g.rows > 255 || g.cols > 255) continue;
      // Corners keep the detector's gradient-based sub-pixel position: an extra cornerSubPix pass
      // was not better on KITTI (0.056 -> 0.074 px PnP RMS on a front board).
      for (int r = 0; r < g.rows; ++r) {
        for (int c = 0; c < g.cols; ++c) {
          const auto& p = corners[static_cast<std::size_t>(g.at(r, c))].p;
          out.ids.push_back(set_point_id(board, r, c));
          out.image_points.push_back({p.x, p.y});
        }
      }
      ++board;
    }
    return out;
  }

 private:
  CheckerboardSet set_;
  detail::BoardSetParams params_;
};

}  // namespace

Result<std::unique_ptr<Detector>> make_detector(const TargetConfig& target, bool fast, BoardSearch search) {
  MSCAL_TRY(validate(target));
  if (const auto* c = std::get_if<Checkerboard>(&target)) {
    return std::unique_ptr<Detector>(new CheckerboardDetector(*c, fast, search));
  }
  if (const auto* s = std::get_if<CheckerboardSet>(&target)) {
    return std::unique_ptr<Detector>(new CheckerboardSetDetector(*s));
  }
  return std::unique_ptr<Detector>(new AprilGridDetector(std::get<AprilGrid>(target), fast));
}

}  // namespace mscal::targets
