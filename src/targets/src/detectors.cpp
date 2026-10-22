// Target detectors. AprilTag C headers are confined to this file.

#include <algorithm>
#include <cstring>
#include <unordered_set>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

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
  explicit CheckerboardDetector(Checkerboard board) : board_(board) {}

  Detection detect(const cv::Mat& gray) override {
    Detection out;
    const cv::Size pattern(board_.cols, board_.rows);
    std::vector<cv::Point2f> corners;
    const int flags = cv::CALIB_CB_ADAPTIVE_THRESH | cv::CALIB_CB_NORMALIZE_IMAGE;
    if (!cv::findChessboardCorners(gray, pattern, corners, flags) ||
        corners.size() != static_cast<std::size_t>(board_.rows * board_.cols)) {
      return out;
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
  Checkerboard board_;
};

// One AprilTag decoder for tag36h11 with a given black-border width.
class TagDecoder {
 public:
  explicit TagDecoder(int border_bits) {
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
    apriltag_detector_add_family(detector_, family_);
    detector_->nthreads = 1;
    detector_->quad_decimate = 1.0f;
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
  explicit AprilGridDetector(AprilGrid grid) : grid_(std::move(grid)) {
    if (grid_.tag_border_bits != 2) decoders_.push_back(std::make_unique<TagDecoder>(1));
    if (grid_.tag_border_bits != 1) decoders_.push_back(std::make_unique<TagDecoder>(2));
  }

  Detection detect(const cv::Mat& gray) override {
    image_u8_t* im = image_u8_create(static_cast<unsigned>(gray.cols), static_cast<unsigned>(gray.rows));
    for (int y = 0; y < gray.rows; ++y) {
      std::memcpy(im->buf + static_cast<std::size_t>(y) * static_cast<std::size_t>(im->stride),
                  gray.ptr<unsigned char>(y), static_cast<std::size_t>(gray.cols));
    }
    Detection out;
    for (auto& dec : decoders_) {
      out = decode(*dec, im);
      if (out.found()) break;
    }
    image_u8_destroy(im);
    if (!out.found()) return out;
    // Sub-pixel corner refinement with a small window (tag corners touch the black
    // squares between tags on a Kalibr grid, so a large window would drift).
    if (grid_.subpix_window > 0) {
      std::vector<cv::Point2f> pts;
      pts.reserve(out.image_points.size());
      for (const auto& p : out.image_points) pts.emplace_back(static_cast<float>(p[0]), static_cast<float>(p[1]));
      cv::cornerSubPix(gray, pts, cv::Size(grid_.subpix_window, grid_.subpix_window), cv::Size(-1, -1),
                       cv::TermCriteria(cv::TermCriteria::EPS + cv::TermCriteria::MAX_ITER, 30, 0.01));
      for (std::size_t i = 0; i < pts.size(); ++i) out.image_points[i] = {pts[i].x, pts[i].y};
    }
    return out;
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
        out.image_points.push_back({det->p[k][0], det->p[k][1]});
      }
    }
    apriltag_detections_destroy(dets);
    if (static_cast<int>(seen.size()) < grid_.min_detected_tags) return Detection{};
    return out;
  }

  AprilGrid grid_;
  std::vector<std::unique_ptr<TagDecoder>> decoders_;
};

}  // namespace

Result<std::unique_ptr<Detector>> make_detector(const TargetConfig& target) {
  MSCAL_TRY(validate(target));
  if (const auto* c = std::get_if<Checkerboard>(&target)) {
    return std::unique_ptr<Detector>(new CheckerboardDetector(*c));
  }
  return std::unique_ptr<Detector>(new AprilGridDetector(std::get<AprilGrid>(target)));
}

}  // namespace mscal::targets
