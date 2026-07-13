// camera_dataset_preflight — pre-calibration dataset quality assessment (M7b).
//
// Deterministic, advisory-only diagnostics computed from already-detected
// target observations (and optional externally supplied per-view sharpness
// scores). Never modifies observations, never selects or rejects frames, and
// never feeds back into detection, selection, solving, or the
// post-calibration quality gate.
//
// All geometric metrics are IMAGE-SPACE PROXIES computed from 2D observation
// points; no 3D pose is estimated:
//   - centroid_x/y_norm: mean point position / image size, in [0, 1].
//   - bbox_area_ratio:   axis-aligned point bounding-box area / image area
//                        (target distance / scale proxy).
//   - orientation_deg:   principal-axis angle of the point covariance,
//                        in [-90, 90) degrees.
//   - aspect_ratio:      sqrt(lambda_max / lambda_min) of the point
//                        covariance (>= 1; foreshortening / tilt proxy).
//   - coverage cells:    3x3 image grid (same layout as the M6h4 coverage
//                        guidance); a cell is touched when any point of the
//                        view falls inside it.
// Geometric metrics require image_width/height > 0 and >= 2 points per view;
// otherwise they are reported unavailable and only count-based metrics are
// produced (documented fallback).
//
// Aggregate diversity metrics:
//   - centroid_spread_norm: RMS distance of view centroids from their mean.
//   - scale_bin_count:      occupied floor(log2(bbox_area_ratio)) bins.
//   - orientation_bin_count: occupied 30-degree orientation bins (max 6).
//   - covered cells:        union of per-view 3x3 cells; center = middle
//                           cell, edges = 4 side-middle cells, corners = 4
//                           corner cells.
//
// Redundancy (advisory only, nothing is removed): detected views are scanned
// in ascending view order; a view is a redundancy candidate when some earlier
// non-candidate view has centroid distance < 0.05 (normalized), scale ratio
// |log2(areaA/areaB)| < 0.25, and orientation difference < 10 degrees.
//
// Advisory thresholds (see camera_dataset_preflight.cpp constants):
// detection ratio warn < 0.5 / insufficient < 0.3; detected views warn < 10 /
// insufficient < 5; covered cells warn < 7 / insufficient < 4; scale bins
// warn < 2; orientation diversity warn when < 2 bins and median aspect
// < 1.1; redundancy warn when candidates > 50% of detected views; centroid
// spread warn < 0.10.
//
// Readiness classification (ADVISORY ONLY — never replaces the
// post-calibration quality gate): "insufficient" when any insufficient
// threshold trips, else "caution" when any advisory finding exists, else
// "ready".
//
// Serialization (dataset_view_quality.csv + dataset_quality_summary.yaml) is
// confined to camera_dataset_preflight.cpp.

#pragma once

#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "mscal/calibration/camera_intrinsics/target_observations_reader.hpp"
#include "mscal/core/expected.hpp"
#include "mscal/core/status.hpp"

namespace mscal::calibration::camera_intrinsics {

struct CameraPreflightViewInput {
  std::size_t            view_index{0};
  std::string            frame_path;
  std::optional<int64_t> timestamp_ns;
  bool                   detected{false};
  std::vector<std::pair<double, double>> image_points_px;
  std::optional<double>  sharpness;  // externally computed, unit-free
};

struct CameraPreflightInput {
  std::string sensor_id;
  std::string detector_name;
  std::string target_type;
  // Total frames in the input dataset; when the dataset size is unknown the
  // caller passes 0 and the view count is used instead (documented fallback).
  std::size_t total_input_frame_count{0};
  // 0 disables normalized/geometric metrics (documented fallback).
  int image_width{0};
  int image_height{0};
  std::vector<CameraPreflightViewInput> views;
};

struct CameraDatasetPreflightView {
  std::size_t            view_index{0};
  std::string            frame_path;
  std::optional<int64_t> timestamp_ns;
  bool                   detected{false};
  std::size_t            observation_count{0};

  bool   has_geometry{false};  // detected, >= 2 points, image size known
  double centroid_x_norm{0.0};
  double centroid_y_norm{0.0};
  double bbox_area_ratio{0.0};
  double orientation_deg{0.0};
  double aspect_ratio{1.0};
  std::uint16_t coverage_cell_mask{0};  // bit (row*3 + col), 3x3 grid
  std::size_t   coverage_cell_count{0};

  std::optional<double> sharpness;

  bool                       redundancy_candidate{false};
  std::optional<std::size_t> redundant_with_view;  // earlier view_index

  std::vector<std::string> notes;  // advisory only
};

struct CameraDatasetPreflight {
  std::string schema{"mscal.camera_dataset_preflight.v1"};
  std::string sensor_id;
  std::string detector_name;
  std::string target_type;

  int  image_width{0};
  int  image_height{0};
  bool geometry_available{false};

  // Counts / detection.
  std::size_t total_input_frame_count{0};
  std::size_t detected_view_count{0};
  std::size_t undetected_view_count{0};
  double      detection_ratio{0.0};
  std::size_t total_observation_count{0};

  // Observation-count distribution over detected views.
  std::size_t min_observation_count{0};
  double      median_observation_count{0.0};
  std::size_t max_observation_count{0};

  // Image-plane coverage (union over detected views, 3x3 grid).
  std::uint16_t covered_cell_mask{0};
  std::size_t   covered_cell_count{0};
  double        covered_cell_ratio{0.0};
  bool          center_covered{false};
  std::size_t   edge_covered_count{0};    // of 4
  std::size_t   corner_covered_count{0};  // of 4

  // Centroid distribution.
  double      centroid_spread_norm{0.0};
  std::size_t centroid_cell_count{0};  // distinct 3x3 cells of view centroids

  // Scale (distance proxy) distribution.
  double      min_bbox_area_ratio{0.0};
  double      median_bbox_area_ratio{0.0};
  double      max_bbox_area_ratio{0.0};
  std::size_t scale_bin_count{0};

  // Orientation / perspective diversity (image-space proxies).
  std::size_t orientation_bin_count{0};
  double      median_aspect_ratio{1.0};
  double      max_aspect_ratio{1.0};

  // Redundancy (advisory).
  std::size_t redundancy_candidate_count{0};
  double      redundancy_ratio{0.0};

  // Optional sharpness aggregates (only when any view has a score).
  bool   sharpness_available{false};
  double min_sharpness{0.0};
  double median_sharpness{0.0};

  // Advisory outputs.
  std::vector<std::string> findings;   // human-readable advisory findings
  std::string              readiness;  // ready | caution | insufficient

  std::vector<CameraDatasetPreflightView> views;  // original view order
};

/// Pure function: derives diagnostics without modifying the input; the
/// output preserves every input view in order (nothing is dropped).
CameraDatasetPreflight compute_camera_dataset_preflight(
    const CameraPreflightInput& input);

/// Build a preflight input from a parsed target_observations.yaml document.
/// Sharpness is left unset (callers may fill it when images are available).
CameraPreflightInput make_camera_preflight_input(
    const TargetObservationsYamlDocument& document,
    int image_width,
    int image_height);

::mscal::Expected<std::string> save_camera_dataset_view_quality_csv_to_string(
    const CameraDatasetPreflight& preflight);

::mscal::Status save_camera_dataset_view_quality_csv_to_file(
    const CameraDatasetPreflight& preflight,
    const std::filesystem::path&  path);

::mscal::Expected<std::string> save_camera_dataset_quality_summary_to_string(
    const CameraDatasetPreflight& preflight);

::mscal::Status save_camera_dataset_quality_summary_to_file(
    const CameraDatasetPreflight& preflight,
    const std::filesystem::path&  path);

}  // namespace mscal::calibration::camera_intrinsics
