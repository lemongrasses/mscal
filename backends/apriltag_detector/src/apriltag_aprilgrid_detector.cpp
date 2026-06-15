// AprilRobotics apriltag backend for AprilGrid detection (M5at).
//
// AprilTag C headers and OpenCV image loading are confined to this file.

#include "mscal/backend/apriltag_detector/apriltag_aprilgrid_detector.hpp"

#include <cstring>
#include <filesystem>
#include <memory>
#include <string>
#include <unordered_set>
#include <variant>
#include <vector>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "apriltag.h"
#include "tag36h11.h"

#include "mscal/core/error_codes.hpp"
#include "mscal/core/status.hpp"
#include "mscal/sensors/camera_frame.hpp"
#include "mscal/targets/target_config.hpp"

namespace mscal::backend::apriltag_detector {
namespace {

using ::mscal::AprilGridConfig;
using ::mscal::ErrorCode;
using ::mscal::Status;
using ::mscal::TargetConfig;
using ::mscal::TargetObservation;
using ::mscal::TargetType;
using ::mscal::Vec3;
namespace td = ::mscal::backend::target_detection;
using td::TargetDetectionRequest;
using td::TargetDetectionResult;

constexpr const char* kSupportedFamily = "tag36h11";

::mscal::Expected<AprilGridConfig> aprilgrid_config_from(const TargetConfig& target) {
  if (!std::holds_alternative<AprilGridConfig>(target)) {
    return Status::fail(ErrorCode::InvalidArgument,
                        "apriltag_aprilgrid requires an aprilgrid TargetConfig");
  }
  const auto& cfg = std::get<AprilGridConfig>(target);
  if (auto v = cfg.validate(); !v.ok()) return v;
  if (cfg.tag_family != kSupportedFamily) {
    return Status::fail(ErrorCode::TargetConfigInvalid,
                        "apriltag_aprilgrid supports only tag_family '" +
                            std::string{kSupportedFamily} + "', got '" +
                            cfg.tag_family + "'");
  }
  return cfg;
}

std::string frame_failure_label(const std::string& path, const std::string& reason) {
  return path + ": " + reason;
}

// RAII for the apriltag detector + tag36h11 family pair.
struct ApriltagContext {
  apriltag_family_t*   family   = nullptr;
  apriltag_detector_t* detector = nullptr;

  ApriltagContext() {
    family   = tag36h11_create();
    detector = apriltag_detector_create();
    if (detector != nullptr && family != nullptr) {
      apriltag_detector_add_family(detector, family);
      detector->nthreads      = 1;     // deterministic, no worker pool variance
      detector->quad_decimate = 1.0f;  // full-resolution quad detection
      detector->refine_edges  = true;
    }
  }

  ~ApriltagContext() {
    if (detector != nullptr) {
      apriltag_detector_destroy(detector);
      detector = nullptr;
    }
    if (family != nullptr) {
      tag36h11_destroy(family);
      family = nullptr;
    }
  }

  ApriltagContext(const ApriltagContext&)            = delete;
  ApriltagContext& operator=(const ApriltagContext&) = delete;

  bool ok() const { return detector != nullptr && family != nullptr; }
};

// Owns an apriltag image_u8 copy of a grayscale OpenCV matrix.
struct ImageU8 {
  image_u8_t* im = nullptr;

  explicit ImageU8(const cv::Mat& gray) {
    im = image_u8_create(static_cast<unsigned>(gray.cols),
                         static_cast<unsigned>(gray.rows));
    if (im != nullptr) {
      const std::size_t stride = static_cast<std::size_t>(im->stride);
      for (int y = 0; y < gray.rows; ++y) {
        std::memcpy(im->buf + static_cast<std::size_t>(y) * stride,
                    gray.ptr<unsigned char>(y),
                    static_cast<std::size_t>(gray.cols));
      }
    }
  }

  ~ImageU8() {
    if (im != nullptr) image_u8_destroy(im);
  }

  ImageU8(const ImageU8&)            = delete;
  ImageU8& operator=(const ImageU8&) = delete;
};

// Reclassify apriltag's four (counter-clockwise) corners into the M5as order
// 0=TL, 1=TR, 2=BR, 3=BL using image position. Robust for near-frontal /
// moderately rotated views (rotation < 45 deg), which covers synthetic grids
// and EuRoC-style captures.
void order_corners_tl_tr_br_bl(const double p[4][2], double out[4][2]) {
  int tl = 0, tr = 0, br = 0, bl = 0;
  double min_sum = p[0][0] + p[0][1];
  double max_sum = min_sum;
  double min_diff = p[0][0] - p[0][1];
  double max_diff = min_diff;
  for (int k = 1; k < 4; ++k) {
    const double sum  = p[k][0] + p[k][1];
    const double diff = p[k][0] - p[k][1];
    if (sum < min_sum)  { min_sum = sum;  tl = k; }
    if (sum > max_sum)  { max_sum = sum;  br = k; }
    if (diff > max_diff) { max_diff = diff; tr = k; }
    if (diff < min_diff) { min_diff = diff; bl = k; }
  }
  out[0][0] = p[tl][0]; out[0][1] = p[tl][1];  // TL: min(x+y)
  out[1][0] = p[tr][0]; out[1][1] = p[tr][1];  // TR: max(x-y)
  out[2][0] = p[br][0]; out[2][1] = p[br][1];  // BR: max(x+y)
  out[3][0] = p[bl][0]; out[3][1] = p[bl][1];  // BL: min(x-y)
}

// M5as AprilGrid object-point convention (z=0 plane, +x across columns,
// +y down rows, pitch = size * (1 + spacing)). Kept local so the backend does
// not depend on the calibration layer; the calibration reader rebuilds the
// same points from the global corner id, so this is purely for in-memory
// observation consistency.
Vec3 aprilgrid_object_point(const AprilGridConfig& cfg, int tag_id, int corner_k) {
  const int    tag_row = tag_id / cfg.tag_cols;
  const int    tag_col = tag_id % cfg.tag_cols;
  const double size    = cfg.tag_size_m;
  const double pitch   = size * (1.0 + cfg.tag_spacing);
  const double x0      = tag_col * pitch;
  const double y0      = tag_row * pitch;
  switch (corner_k) {
    case 0:  return Vec3{x0, y0, 0.0};                 // TL
    case 1:  return Vec3{x0 + size, y0, 0.0};          // TR
    case 2:  return Vec3{x0 + size, y0 + size, 0.0};   // BR
    default: return Vec3{x0, y0 + size, 0.0};          // BL (corner_k == 3)
  }
}

}  // namespace

std::string_view ApriltagAprilGridDetector::detector_name() const {
  return "apriltag_aprilgrid";
}

bool ApriltagAprilGridDetector::supports_target(TargetType target_type) const {
  return target_type == TargetType::AprilGrid;
}

::mscal::Expected<td::TargetDetectionResult> ApriltagAprilGridDetector::detect(
    const TargetDetectionRequest& request) {
  if (!supports_target(target_type_of(request.target))) {
    return Status::fail(
        ErrorCode::InvalidArgument,
        "apriltag_aprilgrid does not support target type '" +
            std::string{target_type_name(target_type_of(request.target))} + "'");
  }

  auto cfg_exp = aprilgrid_config_from(request.target);
  if (!cfg_exp.ok()) return cfg_exp.error();
  const AprilGridConfig& cfg = cfg_exp.value();

  if (request.frames.empty()) {
    return Status::fail(ErrorCode::InvalidArgument,
                        "apriltag_aprilgrid: frame list is empty");
  }

  const int tag_count = cfg.tag_rows * cfg.tag_cols;

  ApriltagContext ctx;
  if (!ctx.ok()) {
    return Status::fail(ErrorCode::Internal,
                        "apriltag_aprilgrid: failed to create apriltag detector");
  }

  TargetDetectionResult result;
  result.sensor_id     = request.sensor_id;
  result.detector_name = std::string{detector_name()};
  result.target_type   = TargetType::AprilGrid;
  result.frame_count   = request.frames.size();
  result.warnings.push_back("aprilgrid_tag_family=" + cfg.tag_family);

  for (const auto& frame : request.frames) {
    ++result.processed_frame_count;
    const std::string& path = frame.image.path;

    if (path.empty()) {
      ++result.failed_frame_count;
      result.failed_frames.push_back(frame_failure_label(path, "empty image path"));
      continue;
    }
    if (!std::filesystem::exists(path)) {
      ++result.failed_frame_count;
      result.failed_frames.push_back(frame_failure_label(path, "image file not found"));
      continue;
    }

    cv::Mat gray = cv::imread(path, cv::IMREAD_GRAYSCALE);
    if (gray.empty()) {
      ++result.failed_frame_count;
      result.failed_frames.push_back(frame_failure_label(path, "image decode failed"));
      result.warnings.push_back("decode failed: " + path);
      continue;
    }

    ImageU8 img{gray};
    if (img.im == nullptr) {
      ++result.failed_frame_count;
      result.failed_frames.push_back(
          frame_failure_label(path, "image buffer allocation failed"));
      continue;
    }

    zarray_t* detections = apriltag_detector_detect(ctx.detector, img.im);

    TargetObservation obs;
    obs.camera_id   = request.sensor_id;
    obs.t           = frame.t;
    obs.target_type = TargetType::AprilGrid;

    std::unordered_set<int> tag_ids_seen;
    int out_of_range = 0;
    int duplicates   = 0;
    const int n = (detections != nullptr) ? zarray_size(detections) : 0;
    for (int i = 0; i < n; ++i) {
      apriltag_detection_t* det = nullptr;
      zarray_get(detections, i, &det);
      if (det == nullptr) continue;

      const int tag_id = det->id;
      if (tag_id < 0 || tag_id >= tag_count) {
        ++out_of_range;
        continue;
      }
      if (!tag_ids_seen.insert(tag_id).second) {
        ++duplicates;
        continue;
      }

      double ordered[4][2];
      order_corners_tl_tr_br_bl(det->p, ordered);
      for (int k = 0; k < 4; ++k) {
        obs.target_point_ids.push_back(tag_id * 4 + k);
        obs.image_points_px.emplace_back(ordered[k][0], ordered[k][1]);
        obs.object_points_target.push_back(
            aprilgrid_object_point(cfg, tag_id, k));
      }
    }

    if (detections != nullptr) {
      apriltag_detections_destroy(detections);
    }

    if (out_of_range > 0) {
      result.rejection_reasons.push_back(
          path + ": " + std::to_string(out_of_range) +
          " detection(s) with tag id outside grid range [0," +
          std::to_string(tag_count) + ")");
    }
    if (duplicates > 0) {
      result.rejection_reasons.push_back(
          path + ": " + std::to_string(duplicates) +
          " duplicate tag id detection(s) dropped");
    }

    const int detected_tags = static_cast<int>(tag_ids_seen.size());
    if (detected_tags < cfg.min_detected_tags) {
      ++result.failed_frame_count;
      result.failed_frames.push_back(frame_failure_label(
          path, "detected " + std::to_string(detected_tags) +
                    " tag(s) < min_detected_tags " +
                    std::to_string(cfg.min_detected_tags)));
      continue;
    }

    obs.quality.accepted_point_count = static_cast<int>(obs.point_count());
    obs.quality.is_full_grid         = detected_tags == tag_count;
    obs.quality.notes                = "apriltag_aprilgrid; tags=" +
                                       std::to_string(detected_tags) + "/" +
                                       std::to_string(tag_count);
    result.observations.push_back(std::move(obs));
    ++result.successful_frame_count;
  }

  return result;
}

void register_apriltag_aprilgrid_detector(
    td::TargetDetectorRegistry& registry) {
  registry.register_detector(td::TargetDetectorRegistry::Entry{
      "apriltag_aprilgrid",
      []() { return std::make_unique<ApriltagAprilGridDetector>(); },
      [](TargetType t) { return t == TargetType::AprilGrid; },
      "AprilRobotics apriltag AprilGrid detector (tag36h11)"});
}

}  // namespace mscal::backend::apriltag_detector
