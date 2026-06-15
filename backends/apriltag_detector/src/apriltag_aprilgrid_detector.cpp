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

// Map AprilRobotics apriltag's native corner array det->p[0..3] to the M5as
// AprilGrid global-corner index corner_k (0,1,2,3).
//
// apriltag's p[] is a fixed, tag-local (orientation-aware) ordering: the
// detector decodes the tag payload (hence orientation), so p[] indices are
// locked to the tag's own frame regardless of how the tag is rotated/skewed in
// the image. Verified empirically (M5av) against rendered tag36h11 at
// 0/90/180/270 deg: each p[k] tracks the same physical tag corner through every
// rotation, so any fixed index map is rotation-invariant (unlike the old
// min/max(x+-y) image-space heuristic, which mislabeled rotated corners).
//
// The index map itself is pinned to the EuRoC / Kalibr AprilGrid convention
// that the M5as object-point builder encodes (global_corner_id -> tag-local
// corner, see calibration/.../aprilgrid_object_points.cpp). It was determined
// empirically against real EuRoC cam_april / imu_april data (M5av): of all
// eight dihedral assignments, only the IDENTITY map
//   corner_k = j  for apriltag p[j]
// yields a geometrically consistent object<->image correspondence (planar
// homography residual ~1-3 px, i.e. lens distortion only); every other
// assignment leaves a ~30-100 px residual and destroys calibration. We
// therefore pass apriltag's corners through unchanged: out[k] = p[k].
//
// Note: a tag rendered upright by apriltag_to_image is the vertical mirror of
// how it sits on a real Kalibr board relative to the M5as (row 0 = top, y-down)
// global-id layout, so the committed synthetic fixtures lay tags out bottom-row
// first to match this same convention.
void order_corners_tl_tr_br_bl(const double p[4][2], double out[4][2]) {
  for (int k = 0; k < 4; ++k) {
    out[k][0] = p[k][0];
    out[k][1] = p[k][1];
  }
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
