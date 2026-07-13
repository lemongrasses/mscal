#include "mscal/calibration/camera_intrinsics/camera_dataset_preflight.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <set>
#include <sstream>

#include "mscal/core/error_codes.hpp"

namespace mscal::calibration::camera_intrinsics {
namespace {

using ::mscal::ErrorCode;
using ::mscal::Expected;
using ::mscal::Status;

// --- Advisory thresholds (documented in camera_dataset_preflight.hpp) -------
constexpr std::size_t kMinDetectedViewsWarn         = 10;
constexpr std::size_t kMinDetectedViewsInsufficient = 5;
constexpr double      kDetectionRatioWarn           = 0.5;
constexpr double      kDetectionRatioInsufficient   = 0.3;
constexpr std::size_t kCoveredCellsWarn             = 7;   // of 9
constexpr std::size_t kCoveredCellsInsufficient     = 4;   // of 9
constexpr std::size_t kScaleBinsWarn                = 2;
constexpr std::size_t kOrientationBinsWarn          = 2;
constexpr double      kAspectDiversityMin           = 1.1;
constexpr double      kRedundancyRatioWarn          = 0.5;
constexpr double      kCentroidSpreadWarn           = 0.10;

// --- Redundancy similarity thresholds ---------------------------------------
constexpr double kRedundantCentroidDistNorm = 0.05;
constexpr double kRedundantScaleLog2        = 0.25;
constexpr double kRedundantOrientationDeg   = 10.0;

constexpr double kOrientationBinWidthDeg = 30.0;  // [-90, 90) -> 6 bins

double median_of_sorted(const std::vector<double>& sorted) {
  if (sorted.empty()) {
    return 0.0;
  }
  const std::size_t n = sorted.size();
  if (n % 2 == 1) {
    return sorted[n / 2];
  }
  return 0.5 * (sorted[n / 2 - 1] + sorted[n / 2]);
}

Expected<std::string> emit(const YAML::Node& root) {
  try {
    std::ostringstream ss;
    ss << root;
    return ss.str();
  } catch (const std::exception& e) {
    return Status::fail(ErrorCode::IoError,
                        std::string{"YAML emit failed: "} + e.what());
  }
}

Status write_file(const std::filesystem::path& path, const std::string& contents) {
  std::ofstream out{path};
  if (!out) {
    return Status::fail(ErrorCode::IoError,
                        "cannot open file for write: " + path.string());
  }
  out << contents;
  return out.good() ? Status{}
                    : Status::fail(ErrorCode::IoError,
                                   "write failed: " + path.string());
}

std::string csv_escape(const std::string& value) {
  if (value.find_first_of(",\"\n") == std::string::npos) {
    return value;
  }
  std::string out = "\"";
  for (const char c : value) {
    if (c == '"') {
      out += "\"\"";
    } else {
      out += c;
    }
  }
  out += "\"";
  return out;
}

std::string fmt_double(double v) {
  if (!std::isfinite(v)) {
    return "nan";
  }
  std::ostringstream ss;
  ss.precision(17);
  ss << v;
  return ss.str();
}

// Per-view geometry from image points. Returns false when geometry cannot be
// computed (fewer than 2 points or unknown image size).
bool compute_view_geometry(const CameraPreflightViewInput& in,
                           int width, int height,
                           CameraDatasetPreflightView* out) {
  if (width <= 0 || height <= 0 || in.image_points_px.size() < 2) {
    return false;
  }
  const double w = static_cast<double>(width);
  const double h = static_cast<double>(height);

  double sum_x = 0.0, sum_y = 0.0;
  double min_x = in.image_points_px[0].first;
  double max_x = min_x;
  double min_y = in.image_points_px[0].second;
  double max_y = min_y;
  for (const auto& p : in.image_points_px) {
    sum_x += p.first;
    sum_y += p.second;
    min_x = std::min(min_x, p.first);
    max_x = std::max(max_x, p.first);
    min_y = std::min(min_y, p.second);
    max_y = std::max(max_y, p.second);
  }
  const double n = static_cast<double>(in.image_points_px.size());
  const double mean_x = sum_x / n;
  const double mean_y = sum_y / n;

  out->centroid_x_norm = mean_x / w;
  out->centroid_y_norm = mean_y / h;
  out->bbox_area_ratio = ((max_x - min_x) * (max_y - min_y)) / (w * h);

  // Covariance of the 2D points; principal axis angle and elongation.
  double sxx = 0.0, syy = 0.0, sxy = 0.0;
  for (const auto& p : in.image_points_px) {
    const double dx = p.first - mean_x;
    const double dy = p.second - mean_y;
    sxx += dx * dx;
    syy += dy * dy;
    sxy += dx * dy;
  }
  sxx /= n;
  syy /= n;
  sxy /= n;
  const double trace = sxx + syy;
  const double diff  = sxx - syy;
  const double disc  = std::sqrt(diff * diff + 4.0 * sxy * sxy);
  const double l1    = 0.5 * (trace + disc);  // major
  const double l2    = 0.5 * (trace - disc);  // minor
  // atan2 covers degenerate sxy == 0 cases; angle of major axis.
  double angle_deg = 0.5 * std::atan2(2.0 * sxy, diff) * 180.0 / M_PI;
  if (angle_deg >= 90.0) angle_deg -= 180.0;
  if (angle_deg < -90.0) angle_deg += 180.0;
  out->orientation_deg = angle_deg;
  out->aspect_ratio =
      (l2 > 1e-12) ? std::sqrt(l1 / l2) : 1.0;  // degenerate -> 1.0

  // 3x3 coverage cells touched by any point (same layout as M6h4 guidance:
  // row 0 = top, col 0 = left; points on the far edge clamp to the last cell).
  out->coverage_cell_mask = 0;
  for (const auto& p : in.image_points_px) {
    int col = static_cast<int>(p.first / w * 3.0);
    int row = static_cast<int>(p.second / h * 3.0);
    col = std::clamp(col, 0, 2);
    row = std::clamp(row, 0, 2);
    out->coverage_cell_mask |= static_cast<std::uint16_t>(1u << (row * 3 + col));
  }
  std::size_t cells = 0;
  for (int bit = 0; bit < 9; ++bit) {
    if (out->coverage_cell_mask & (1u << bit)) {
      ++cells;
    }
  }
  out->coverage_cell_count = cells;
  return true;
}

// Minimal absolute orientation difference on the [-90, 90) circle (period
// 180 degrees).
double orientation_diff_deg(double a, double b) {
  double d = std::fabs(a - b);
  while (d > 90.0) {
    d = std::fabs(d - 180.0);
  }
  return d;
}

int scale_bin(double bbox_area_ratio) {
  // Guard against log2(0); ratios below 2^-20 share the lowest bin.
  const double clamped = std::max(bbox_area_ratio, 1e-6);
  return static_cast<int>(std::floor(std::log2(clamped)));
}

int orientation_bin(double orientation_deg) {
  const double shifted = orientation_deg + 90.0;  // [0, 180)
  int bin = static_cast<int>(shifted / kOrientationBinWidthDeg);
  return std::clamp(bin, 0, 5);
}

int centroid_cell(double cx_norm, double cy_norm) {
  const int col = std::clamp(static_cast<int>(cx_norm * 3.0), 0, 2);
  const int row = std::clamp(static_cast<int>(cy_norm * 3.0), 0, 2);
  return row * 3 + col;
}

}  // namespace

CameraDatasetPreflight compute_camera_dataset_preflight(
    const CameraPreflightInput& input) {
  CameraDatasetPreflight out;
  out.sensor_id     = input.sensor_id;
  out.detector_name = input.detector_name;
  out.target_type   = input.target_type;
  out.image_width   = input.image_width;
  out.image_height  = input.image_height;
  out.geometry_available = input.image_width > 0 && input.image_height > 0;

  out.total_input_frame_count =
      input.total_input_frame_count > 0 ? input.total_input_frame_count
                                        : input.views.size();

  // --- per-view pass ---------------------------------------------------------
  out.views.reserve(input.views.size());
  for (const auto& in : input.views) {
    CameraDatasetPreflightView v;
    v.view_index        = in.view_index;
    v.frame_path        = in.frame_path;
    v.timestamp_ns      = in.timestamp_ns;
    v.detected          = in.detected;
    v.observation_count = in.image_points_px.size();
    v.sharpness         = in.sharpness;
    if (in.detected) {
      v.has_geometry = compute_view_geometry(in, input.image_width,
                                             input.image_height, &v);
      if (!v.has_geometry) {
        v.notes.push_back(out.geometry_available
                              ? "geometry unavailable (fewer than 2 points)"
                              : "geometry unavailable (image size unknown)");
      }
    } else {
      v.notes.push_back("target not detected");
    }
    out.views.push_back(std::move(v));
  }

  // --- counts ------------------------------------------------------------------
  for (const auto& v : out.views) {
    if (v.detected) {
      ++out.detected_view_count;
      out.total_observation_count += v.observation_count;
    } else {
      ++out.undetected_view_count;
    }
  }
  out.detection_ratio =
      out.total_input_frame_count > 0
          ? static_cast<double>(out.detected_view_count) /
                static_cast<double>(out.total_input_frame_count)
          : 0.0;

  // Observation-count distribution over detected views.
  {
    std::vector<double> counts;
    for (const auto& v : out.views) {
      if (v.detected) {
        counts.push_back(static_cast<double>(v.observation_count));
        out.min_observation_count =
            out.min_observation_count == 0 && counts.size() == 1
                ? v.observation_count
                : std::min(out.min_observation_count, v.observation_count);
        out.max_observation_count =
            std::max(out.max_observation_count, v.observation_count);
      }
    }
    std::sort(counts.begin(), counts.end());
    out.median_observation_count = median_of_sorted(counts);
  }

  // --- geometric aggregates ------------------------------------------------------
  std::vector<double> areas;
  std::vector<double> aspects;
  std::vector<double> cxs, cys;
  std::set<int>       scale_bins;
  std::set<int>       orientation_bins;
  std::set<int>       centroid_cells;
  for (const auto& v : out.views) {
    if (!v.has_geometry) {
      continue;
    }
    out.covered_cell_mask |= v.coverage_cell_mask;
    areas.push_back(v.bbox_area_ratio);
    aspects.push_back(v.aspect_ratio);
    cxs.push_back(v.centroid_x_norm);
    cys.push_back(v.centroid_y_norm);
    scale_bins.insert(scale_bin(v.bbox_area_ratio));
    orientation_bins.insert(orientation_bin(v.orientation_deg));
    centroid_cells.insert(centroid_cell(v.centroid_x_norm, v.centroid_y_norm));
  }
  for (int bit = 0; bit < 9; ++bit) {
    if (out.covered_cell_mask & (1u << bit)) {
      ++out.covered_cell_count;
    }
  }
  out.covered_cell_ratio = static_cast<double>(out.covered_cell_count) / 9.0;
  out.center_covered     = (out.covered_cell_mask & (1u << 4)) != 0;
  for (const int bit : {1, 3, 5, 7}) {
    if (out.covered_cell_mask & (1u << bit)) {
      ++out.edge_covered_count;
    }
  }
  for (const int bit : {0, 2, 6, 8}) {
    if (out.covered_cell_mask & (1u << bit)) {
      ++out.corner_covered_count;
    }
  }

  if (!areas.empty()) {
    std::vector<double> sorted_areas = areas;
    std::sort(sorted_areas.begin(), sorted_areas.end());
    out.min_bbox_area_ratio    = sorted_areas.front();
    out.max_bbox_area_ratio    = sorted_areas.back();
    out.median_bbox_area_ratio = median_of_sorted(sorted_areas);
    out.scale_bin_count        = scale_bins.size();

    std::vector<double> sorted_aspects = aspects;
    std::sort(sorted_aspects.begin(), sorted_aspects.end());
    out.median_aspect_ratio   = median_of_sorted(sorted_aspects);
    out.max_aspect_ratio      = sorted_aspects.back();
    out.orientation_bin_count = orientation_bins.size();

    double mean_cx = 0.0, mean_cy = 0.0;
    for (std::size_t i = 0; i < cxs.size(); ++i) {
      mean_cx += cxs[i];
      mean_cy += cys[i];
    }
    mean_cx /= static_cast<double>(cxs.size());
    mean_cy /= static_cast<double>(cys.size());
    double sq = 0.0;
    for (std::size_t i = 0; i < cxs.size(); ++i) {
      const double dx = cxs[i] - mean_cx;
      const double dy = cys[i] - mean_cy;
      sq += dx * dx + dy * dy;
    }
    out.centroid_spread_norm =
        std::sqrt(sq / static_cast<double>(cxs.size()));
    out.centroid_cell_count = centroid_cells.size();
  }

  // --- redundancy (greedy, ascending view order; advisory only) ----------------
  {
    std::vector<const CameraDatasetPreflightView*> kept;
    for (auto& v : out.views) {
      if (!v.has_geometry) {
        continue;
      }
      for (const auto* k : kept) {
        const double dx   = v.centroid_x_norm - k->centroid_x_norm;
        const double dy   = v.centroid_y_norm - k->centroid_y_norm;
        const double dist = std::sqrt(dx * dx + dy * dy);
        if (dist >= kRedundantCentroidDistNorm) {
          continue;
        }
        const double a1 = std::max(v.bbox_area_ratio, 1e-6);
        const double a2 = std::max(k->bbox_area_ratio, 1e-6);
        if (std::fabs(std::log2(a1 / a2)) >= kRedundantScaleLog2) {
          continue;
        }
        if (orientation_diff_deg(v.orientation_deg, k->orientation_deg) >=
            kRedundantOrientationDeg) {
          continue;
        }
        v.redundancy_candidate = true;
        v.redundant_with_view  = k->view_index;
        v.notes.push_back("similar to view " + std::to_string(k->view_index) +
                          " (advisory; nothing is removed)");
        break;
      }
      if (!v.redundancy_candidate) {
        kept.push_back(&v);
      }
    }
    for (const auto& v : out.views) {
      if (v.redundancy_candidate) {
        ++out.redundancy_candidate_count;
      }
    }
    out.redundancy_ratio =
        out.detected_view_count > 0
            ? static_cast<double>(out.redundancy_candidate_count) /
                  static_cast<double>(out.detected_view_count)
            : 0.0;
  }

  // --- sharpness aggregates -----------------------------------------------------
  {
    std::vector<double> scores;
    for (const auto& v : out.views) {
      if (v.sharpness.has_value()) {
        scores.push_back(*v.sharpness);
      }
    }
    if (!scores.empty()) {
      std::sort(scores.begin(), scores.end());
      out.sharpness_available = true;
      out.min_sharpness       = scores.front();
      out.median_sharpness    = median_of_sorted(scores);
    }
  }

  // --- advisory findings + readiness ---------------------------------------------
  bool insufficient = false;
  if (out.detected_view_count < kMinDetectedViewsInsufficient) {
    insufficient = true;
    out.findings.push_back(
        "very few detected views (" + std::to_string(out.detected_view_count) +
        " < " + std::to_string(kMinDetectedViewsInsufficient) +
        "); capture more views of the target");
  } else if (out.detected_view_count < kMinDetectedViewsWarn) {
    out.findings.push_back(
        "few detected views (" + std::to_string(out.detected_view_count) +
        " < " + std::to_string(kMinDetectedViewsWarn) +
        "); consider capturing more views");
  }
  if (out.total_input_frame_count > 0) {
    if (out.detection_ratio < kDetectionRatioInsufficient) {
      insufficient = true;
      out.findings.push_back(
          "very low detection ratio (" + fmt_double(out.detection_ratio).substr(0, 5) +
          " < 0.3); check target visibility, lighting, and target config");
    } else if (out.detection_ratio < kDetectionRatioWarn) {
      out.findings.push_back(
          "low detection ratio (" + fmt_double(out.detection_ratio).substr(0, 5) +
          " < 0.5); many frames have no usable detection");
    }
  }
  if (out.geometry_available && out.detected_view_count > 0) {
    if (out.covered_cell_count < kCoveredCellsInsufficient) {
      insufficient = true;
      out.findings.push_back(
          "image coverage is very poor (" +
          std::to_string(out.covered_cell_count) +
          "/9 grid cells); move the target across the whole frame");
    } else if (out.covered_cell_count < kCoveredCellsWarn) {
      out.findings.push_back(
          "image coverage is incomplete (" +
          std::to_string(out.covered_cell_count) +
          "/9 grid cells); cover the remaining regions");
    }
    if (!out.center_covered) {
      out.findings.push_back("image center is not covered");
    }
    if (out.corner_covered_count < 4) {
      out.findings.push_back(
          "only " + std::to_string(out.corner_covered_count) +
          "/4 corner regions covered; corners constrain distortion the most");
    }
    if (out.scale_bin_count < kScaleBinsWarn) {
      out.findings.push_back(
          "low scale diversity (all views at similar target distance); vary "
          "the distance to the target");
    }
    if (out.orientation_bin_count < kOrientationBinsWarn &&
        out.median_aspect_ratio < kAspectDiversityMin) {
      out.findings.push_back(
          "low orientation/perspective diversity (image-space proxy); add "
          "tilted and rotated views");
    }
    if (out.redundancy_ratio > kRedundancyRatioWarn) {
      out.findings.push_back(
          "more than half of the detected views are highly similar "
          "(advisory; nothing was removed)");
    }
    if (out.centroid_spread_norm < kCentroidSpreadWarn &&
        out.detected_view_count > 1) {
      out.findings.push_back(
          "target positions are concentrated (centroid spread " +
          fmt_double(out.centroid_spread_norm).substr(0, 5) +
          " < 0.10); move the target around the frame");
    }
  } else if (!out.geometry_available) {
    out.findings.push_back(
        "image size unknown; coverage/scale/orientation diagnostics "
        "unavailable");
  }

  if (insufficient) {
    out.readiness = "insufficient";
  } else if (!out.findings.empty()) {
    out.readiness = "caution";
  } else {
    out.readiness = "ready";
  }
  return out;
}

CameraPreflightInput make_camera_preflight_input(
    const TargetObservationsYamlDocument& document,
    int image_width,
    int image_height) {
  CameraPreflightInput input;
  input.sensor_id     = document.sensor_id.to_string();
  input.detector_name = document.detector_name;
  input.target_type   = document.target_type;
  input.image_width   = image_width;
  input.image_height  = image_height;
  input.total_input_frame_count =
      document.frame_count > 0 ? static_cast<std::size_t>(document.frame_count)
                               : document.observations.size();

  input.views.reserve(document.observations.size());
  for (std::size_t i = 0; i < document.observations.size(); ++i) {
    const auto& obs = document.observations[i];
    CameraPreflightViewInput v;
    v.view_index = i < document.observation_frame_indices.size()
                       ? static_cast<std::size_t>(
                             document.observation_frame_indices[i])
                       : i;
    if (i < document.observation_frame_paths.size()) {
      v.frame_path = document.observation_frame_paths[i];
    }
    v.timestamp_ns = obs.t.nanoseconds();
    // The observations file only stores successful detections; a present
    // observation with points counts as detected.
    v.detected = !obs.image_points_px.empty();
    v.image_points_px.reserve(obs.image_points_px.size());
    for (const auto& p : obs.image_points_px) {
      v.image_points_px.emplace_back(p.x(), p.y());
    }
    input.views.push_back(std::move(v));
  }
  return input;
}

Expected<std::string> save_camera_dataset_view_quality_csv_to_string(
    const CameraDatasetPreflight& preflight) {
  std::ostringstream out;
  out << "view_index,frame_path,timestamp_ns,detected,observation_count,"
         "centroid_x_norm,centroid_y_norm,bbox_area_ratio,orientation_deg,"
         "aspect_ratio,coverage_cell_count,sharpness,redundancy_candidate,"
         "redundant_with_view,notes\n";
  for (const auto& v : preflight.views) {
    out << v.view_index << ',' << csv_escape(v.frame_path) << ','
        << (v.timestamp_ns ? std::to_string(*v.timestamp_ns) : std::string{})
        << ',' << (v.detected ? "true" : "false") << ',' << v.observation_count
        << ',';
    if (v.has_geometry) {
      out << fmt_double(v.centroid_x_norm) << ','
          << fmt_double(v.centroid_y_norm) << ','
          << fmt_double(v.bbox_area_ratio) << ','
          << fmt_double(v.orientation_deg) << ',' << fmt_double(v.aspect_ratio)
          << ',' << v.coverage_cell_count << ',';
    } else {
      out << ",,,,,,";  // 6 empty geometry columns
    }
    out << (v.sharpness ? fmt_double(*v.sharpness) : std::string{}) << ','
        << (v.redundancy_candidate ? "true" : "false") << ','
        << (v.redundant_with_view ? std::to_string(*v.redundant_with_view)
                                  : std::string{})
        << ',';
    std::string notes;
    for (const auto& n : v.notes) {
      if (!notes.empty()) {
        notes += "; ";
      }
      notes += n;
    }
    out << csv_escape(notes) << '\n';
  }
  return out.str();
}

Status save_camera_dataset_view_quality_csv_to_file(
    const CameraDatasetPreflight& preflight,
    const std::filesystem::path&  path) {
  auto txt = save_camera_dataset_view_quality_csv_to_string(preflight);
  if (!txt.ok()) return txt.error();
  return write_file(path, txt.value());
}

Expected<std::string> save_camera_dataset_quality_summary_to_string(
    const CameraDatasetPreflight& preflight) {
  YAML::Node root;
  root["schema"]        = preflight.schema;
  root["sensor_id"]     = preflight.sensor_id;
  root["detector_name"] = preflight.detector_name;
  root["target_type"]   = preflight.target_type;
  root["advisory_only"] = true;
  root["source"]        = "target_observations";

  root["image_width"]        = preflight.image_width;
  root["image_height"]       = preflight.image_height;
  root["geometry_available"] = preflight.geometry_available;

  root["total_input_frame_count"] =
      static_cast<int>(preflight.total_input_frame_count);
  root["detected_view_count"] =
      static_cast<int>(preflight.detected_view_count);
  root["undetected_view_count"] =
      static_cast<int>(preflight.undetected_view_count);
  root["detection_ratio"]         = preflight.detection_ratio;
  root["total_observation_count"] =
      static_cast<int>(preflight.total_observation_count);

  YAML::Node obs_dist;
  obs_dist["min"]    = static_cast<int>(preflight.min_observation_count);
  obs_dist["median"] = preflight.median_observation_count;
  obs_dist["max"]    = static_cast<int>(preflight.max_observation_count);
  root["observation_count_distribution"] = obs_dist;

  YAML::Node coverage;
  coverage["grid"]                = "3x3";
  coverage["covered_cell_count"]  = static_cast<int>(preflight.covered_cell_count);
  coverage["covered_cell_ratio"]  = preflight.covered_cell_ratio;
  coverage["center_covered"]      = preflight.center_covered;
  coverage["edge_covered_count"]  = static_cast<int>(preflight.edge_covered_count);
  coverage["corner_covered_count"] =
      static_cast<int>(preflight.corner_covered_count);
  root["coverage"] = coverage;

  YAML::Node centroid;
  centroid["spread_norm"] = preflight.centroid_spread_norm;
  centroid["cell_count"]  = static_cast<int>(preflight.centroid_cell_count);
  root["centroid_distribution"] = centroid;

  YAML::Node scale;
  scale["proxy"]  = "bbox_area_ratio";
  scale["min"]    = preflight.min_bbox_area_ratio;
  scale["median"] = preflight.median_bbox_area_ratio;
  scale["max"]    = preflight.max_bbox_area_ratio;
  scale["occupied_log2_bins"] = static_cast<int>(preflight.scale_bin_count);
  root["scale_distribution"] = scale;

  YAML::Node orientation;
  orientation["proxy"] = "image_space_point_covariance";
  orientation["note"] =
      "orientation/aspect are 2D image-space proxies; no 3D pose is computed";
  orientation["occupied_30deg_bins"] =
      static_cast<int>(preflight.orientation_bin_count);
  orientation["median_aspect_ratio"] = preflight.median_aspect_ratio;
  orientation["max_aspect_ratio"]    = preflight.max_aspect_ratio;
  root["orientation_diversity"] = orientation;

  YAML::Node redundancy;
  redundancy["candidate_count"] =
      static_cast<int>(preflight.redundancy_candidate_count);
  redundancy["ratio"] = preflight.redundancy_ratio;
  redundancy["note"]  = "advisory only; no views are removed or deselected";
  root["redundancy"] = redundancy;

  YAML::Node sharpness;
  sharpness["available"] = preflight.sharpness_available;
  if (preflight.sharpness_available) {
    sharpness["metric"] = "variance_of_laplacian";
    sharpness["min"]    = preflight.min_sharpness;
    sharpness["median"] = preflight.median_sharpness;
  }
  root["sharpness"] = sharpness;

  YAML::Node findings{YAML::NodeType::Sequence};
  for (const auto& f : preflight.findings) {
    findings.push_back(f);
  }
  root["findings"] = findings;

  YAML::Node readiness;
  readiness["classification"] = preflight.readiness;
  readiness["note"] =
      "advisory dataset assessment only; does not replace or modify the "
      "post-calibration quality gate";
  root["readiness"] = readiness;

  return emit(root);
}

Status save_camera_dataset_quality_summary_to_file(
    const CameraDatasetPreflight& preflight,
    const std::filesystem::path&  path) {
  auto txt = save_camera_dataset_quality_summary_to_string(preflight);
  if (!txt.ok()) return txt.error();
  return write_file(path, txt.value());
}

}  // namespace mscal::calibration::camera_intrinsics
