// Unit tests for M7b camera dataset preflight diagnostics.
//
// The preflight is a pure, deterministic, advisory-only derivation: every
// input view must appear unchanged in the output (no rejection, no
// reordering) and nothing feeds back into detection or solving.

#include "check_macros.hpp"

#include <cmath>
#include <string>
#include <utility>
#include <vector>

#include "mscal/calibration/camera_intrinsics/camera_dataset_preflight.hpp"

using mscal::calibration::camera_intrinsics::CameraDatasetPreflight;
using mscal::calibration::camera_intrinsics::CameraPreflightInput;
using mscal::calibration::camera_intrinsics::CameraPreflightViewInput;
using mscal::calibration::camera_intrinsics::compute_camera_dataset_preflight;
using mscal::calibration::camera_intrinsics::
    save_camera_dataset_quality_summary_to_string;
using mscal::calibration::camera_intrinsics::
    save_camera_dataset_view_quality_csv_to_string;

namespace {

bool contains(const std::string& haystack, const std::string& needle) {
  return haystack.find(needle) != std::string::npos;
}

// Rectangular point patch [x0, x0+w] x [y0, y0+h] on a 4x4 grid, optionally
// rotated by angle_deg about the patch center (points stay in image space).
CameraPreflightViewInput make_view(std::size_t index, double x0, double y0,
                                   double w, double h,
                                   double angle_deg = 0.0) {
  CameraPreflightViewInput v;
  v.view_index   = index;
  v.frame_path   = "/data/frame_" + std::to_string(index) + ".png";
  v.timestamp_ns = static_cast<std::int64_t>(index + 1) * 1000000;
  v.detected     = true;
  const double cx  = x0 + w / 2.0;
  const double cy  = y0 + h / 2.0;
  const double rad = angle_deg * M_PI / 180.0;
  const double ca  = std::cos(rad);
  const double sa  = std::sin(rad);
  for (int r = 0; r < 4; ++r) {
    for (int c = 0; c < 4; ++c) {
      const double px = x0 + w * static_cast<double>(c) / 3.0;
      const double py = y0 + h * static_cast<double>(r) / 3.0;
      const double dx = px - cx;
      const double dy = py - cy;
      v.image_points_px.emplace_back(cx + ca * dx - sa * dy,
                                     cy + sa * dx + ca * dy);
    }
  }
  return v;
}

CameraPreflightViewInput make_undetected(std::size_t index) {
  CameraPreflightViewInput v;
  v.view_index = index;
  v.frame_path = "/data/frame_" + std::to_string(index) + ".png";
  v.detected   = false;
  return v;
}

}  // namespace

int main() {
  // --- A. per-view geometry ---------------------------------------------------
  {
    CameraPreflightInput input;
    input.image_width  = 640;
    input.image_height = 480;
    input.total_input_frame_count = 1;
    // Patch spanning x [64, 192], y [48, 144]: centroid (128, 96),
    // bbox area (128 * 96) / (640 * 480).
    input.views.push_back(make_view(0, 64.0, 48.0, 128.0, 96.0));
    const auto pre = compute_camera_dataset_preflight(input);
    MSCAL_CHECK_EQ(pre.views.size(), static_cast<std::size_t>(1));
    const auto& v = pre.views[0];
    MSCAL_CHECK(v.has_geometry);
    MSCAL_CHECK_NEAR(v.centroid_x_norm, 128.0 / 640.0, 1e-12);
    MSCAL_CHECK_NEAR(v.centroid_y_norm, 96.0 / 480.0, 1e-12);
    MSCAL_CHECK_NEAR(v.bbox_area_ratio, (128.0 * 96.0) / (640.0 * 480.0),
                     1e-12);
    // Wider than tall: principal axis horizontal.
    MSCAL_CHECK_NEAR(v.orientation_deg, 0.0, 1e-9);
    MSCAL_CHECK_NEAR(v.aspect_ratio, 128.0 / 96.0, 1e-9);
    // Patch fits in the top-left 3x3 cell (cell size 213x160): only cell 0.
    MSCAL_CHECK_EQ(v.coverage_cell_count, static_cast<std::size_t>(1));
    MSCAL_CHECK_EQ(static_cast<int>(v.coverage_cell_mask), 1);
    MSCAL_CHECK_EQ(v.observation_count, static_cast<std::size_t>(16));
  }

  // --- B. orientation proxy responds to rotation -------------------------------
  {
    CameraPreflightInput input;
    input.image_width  = 640;
    input.image_height = 480;
    input.views.push_back(make_view(0, 200.0, 200.0, 120.0, 60.0, 45.0));
    const auto pre = compute_camera_dataset_preflight(input);
    MSCAL_CHECK_NEAR(pre.views[0].orientation_deg, 45.0, 1e-6);
  }

  // --- C. counts, detection ratio, distribution --------------------------------
  {
    CameraPreflightInput input;
    input.image_width  = 640;
    input.image_height = 480;
    input.total_input_frame_count = 10;
    for (std::size_t i = 0; i < 6; ++i) {
      input.views.push_back(
          make_view(i, 40.0 + 90.0 * static_cast<double>(i), 60.0, 80.0, 60.0));
    }
    input.views.push_back(make_undetected(6));
    const auto pre = compute_camera_dataset_preflight(input);
    MSCAL_CHECK_EQ(pre.total_input_frame_count, static_cast<std::size_t>(10));
    MSCAL_CHECK_EQ(pre.detected_view_count, static_cast<std::size_t>(6));
    MSCAL_CHECK_EQ(pre.undetected_view_count, static_cast<std::size_t>(1));
    MSCAL_CHECK_NEAR(pre.detection_ratio, 0.6, 1e-12);
    MSCAL_CHECK_EQ(pre.total_observation_count, static_cast<std::size_t>(96));
    MSCAL_CHECK_EQ(pre.min_observation_count, static_cast<std::size_t>(16));
    MSCAL_CHECK_EQ(pre.max_observation_count, static_cast<std::size_t>(16));
    MSCAL_CHECK_NEAR(pre.median_observation_count, 16.0, 1e-12);
    // Every input view is preserved in order (nothing rejected/reordered).
    MSCAL_CHECK_EQ(pre.views.size(), input.views.size());
    for (std::size_t i = 0; i < input.views.size(); ++i) {
      MSCAL_CHECK_EQ(pre.views[i].view_index, input.views[i].view_index);
    }
    MSCAL_CHECK(!pre.views[6].detected);
  }

  // --- D. coverage: strong dataset covers 9 cells, center/edges/corners --------
  {
    CameraPreflightInput input;
    input.image_width  = 640;
    input.image_height = 480;
    std::size_t idx = 0;
    for (int row = 0; row < 3; ++row) {
      for (int col = 0; col < 3; ++col) {
        // One small patch centered in each cell, alternating size and angle
        // for scale/orientation diversity.
        const double cell_w = 640.0 / 3.0;
        const double cell_h = 480.0 / 3.0;
        const double w = (idx % 2 == 0) ? 60.0 : 170.0;
        const double h = (idx % 2 == 0) ? 45.0 : 120.0;
        const double angle = (idx % 3 == 0) ? 0.0 : (idx % 3 == 1 ? 40.0 : -40.0);
        input.views.push_back(make_view(
            idx, cell_w * col + (cell_w - w) / 2.0,
            cell_h * row + (cell_h - h) / 2.0, w, h, angle));
        ++idx;
      }
    }
    // Two more views for the minimum-view advisory threshold (11 total).
    input.views.push_back(make_view(idx++, 30.0, 40.0, 300.0, 250.0));
    input.views.push_back(make_view(idx++, 300.0, 180.0, 310.0, 280.0, 20.0));
    input.total_input_frame_count = input.views.size();

    const auto pre = compute_camera_dataset_preflight(input);
    MSCAL_CHECK_EQ(pre.covered_cell_count, static_cast<std::size_t>(9));
    MSCAL_CHECK(pre.center_covered);
    MSCAL_CHECK_EQ(pre.edge_covered_count, static_cast<std::size_t>(4));
    MSCAL_CHECK_EQ(pre.corner_covered_count, static_cast<std::size_t>(4));
    MSCAL_CHECK(pre.scale_bin_count >= 2);
    MSCAL_CHECK(pre.orientation_bin_count >= 2);
    MSCAL_CHECK(pre.centroid_spread_norm > 0.10);
    MSCAL_CHECK_EQ(pre.redundancy_candidate_count, static_cast<std::size_t>(0));
    MSCAL_CHECK(pre.findings.empty());
    MSCAL_CHECK_EQ(pre.readiness, std::string("ready"));
  }

  // --- E. redundancy: identical views are flagged (advisory, kept) --------------
  {
    CameraPreflightInput input;
    input.image_width  = 640;
    input.image_height = 480;
    input.views.push_back(make_view(0, 100.0, 100.0, 120.0, 90.0));
    input.views.push_back(make_view(1, 100.0, 100.0, 120.0, 90.0));  // identical
    input.views.push_back(make_view(2, 104.0, 102.0, 121.0, 91.0));  // near
    input.views.push_back(make_view(3, 400.0, 300.0, 120.0, 90.0));  // distinct
    input.total_input_frame_count = 4;
    const auto pre = compute_camera_dataset_preflight(input);
    MSCAL_CHECK(!pre.views[0].redundancy_candidate);
    MSCAL_CHECK(pre.views[1].redundancy_candidate);
    MSCAL_CHECK(pre.views[1].redundant_with_view &&
                *pre.views[1].redundant_with_view == 0);
    MSCAL_CHECK(pre.views[2].redundancy_candidate);
    MSCAL_CHECK(!pre.views[3].redundancy_candidate);
    MSCAL_CHECK_EQ(pre.redundancy_candidate_count, static_cast<std::size_t>(2));
    MSCAL_CHECK_NEAR(pre.redundancy_ratio, 0.5, 1e-12);
    // All views retained.
    MSCAL_CHECK_EQ(pre.views.size(), static_cast<std::size_t>(4));
    // ratio == 0.5 is NOT > 0.5: boundary must not trip the warning.
    bool has_redundancy_finding = false;
    for (const auto& f : pre.findings) {
      if (contains(f, "highly similar")) {
        has_redundancy_finding = true;
      }
    }
    MSCAL_CHECK(!has_redundancy_finding);
  }

  // --- F. threshold boundaries ---------------------------------------------------
  {
    // Exactly 5 detected views with ratio exactly 0.3: neither the
    // detected-view insufficiency (5 < 5 false) nor the detection-ratio
    // insufficiency (0.3 < 0.3 false) may trip.
    CameraPreflightInput input;
    input.image_width  = 640;
    input.image_height = 480;
    input.total_input_frame_count = 5;
    for (std::size_t i = 0; i < 5; ++i) {
      input.views.push_back(
          make_view(i, 30.0 + 100.0 * static_cast<double>(i), 100.0, 90.0,
                    70.0));
    }
    // detection_ratio would be 1.0 here; force 0.3 via total frames.
    input.total_input_frame_count = 5;
    auto pre = compute_camera_dataset_preflight(input);
    MSCAL_CHECK(pre.readiness != "insufficient");

    CameraPreflightInput ratio_input = input;
    ratio_input.total_input_frame_count = 17;  // 5/17 ~ 0.294 < 0.3
    pre = compute_camera_dataset_preflight(ratio_input);
    MSCAL_CHECK_EQ(pre.readiness, std::string("insufficient"));

    CameraPreflightInput four_views = input;
    four_views.views.pop_back();
    four_views.total_input_frame_count = 4;
    pre = compute_camera_dataset_preflight(four_views);
    MSCAL_CHECK_EQ(pre.readiness, std::string("insufficient"));
  }

  // --- G. missing image size fallback (observations-only operation) -------------
  {
    CameraPreflightInput input;
    input.image_width  = 0;
    input.image_height = 0;
    input.total_input_frame_count = 12;
    for (std::size_t i = 0; i < 12; ++i) {
      input.views.push_back(make_view(i, 50.0, 50.0, 100.0, 80.0));
    }
    const auto pre = compute_camera_dataset_preflight(input);
    MSCAL_CHECK(!pre.geometry_available);
    MSCAL_CHECK_EQ(pre.detected_view_count, static_cast<std::size_t>(12));
    MSCAL_CHECK(!pre.views[0].has_geometry);
    bool has_unavailable_finding = false;
    for (const auto& f : pre.findings) {
      if (contains(f, "image size unknown")) {
        has_unavailable_finding = true;
      }
    }
    MSCAL_CHECK(has_unavailable_finding);
    // Counts still work; coverage stays zeroed instead of failing.
    MSCAL_CHECK_EQ(pre.covered_cell_count, static_cast<std::size_t>(0));
    MSCAL_CHECK_EQ(pre.readiness, std::string("caution"));
  }

  // --- H. sharpness plumbing -------------------------------------------------------
  {
    CameraPreflightInput input;
    input.image_width  = 640;
    input.image_height = 480;
    auto v0 = make_view(0, 50.0, 50.0, 100.0, 80.0);
    auto v1 = make_view(1, 300.0, 200.0, 100.0, 80.0);
    v0.sharpness = 120.0;
    v1.sharpness = 40.0;
    input.views.push_back(v0);
    input.views.push_back(v1);
    input.total_input_frame_count = 2;
    const auto pre = compute_camera_dataset_preflight(input);
    MSCAL_CHECK(pre.sharpness_available);
    MSCAL_CHECK_NEAR(pre.min_sharpness, 40.0, 1e-12);
    MSCAL_CHECK_NEAR(pre.median_sharpness, 80.0, 1e-12);
    MSCAL_CHECK(pre.views[0].sharpness && *pre.views[0].sharpness == 120.0);
  }

  // --- I. CSV serialization ---------------------------------------------------------
  {
    CameraPreflightInput input;
    input.image_width  = 640;
    input.image_height = 480;
    input.views.push_back(make_view(0, 64.0, 48.0, 128.0, 96.0));
    input.views.push_back(make_undetected(1));
    input.total_input_frame_count = 2;
    const auto pre = compute_camera_dataset_preflight(input);
    const auto csv = save_camera_dataset_view_quality_csv_to_string(pre);
    MSCAL_CHECK(csv.ok());
    MSCAL_CHECK(contains(
        csv.value(),
        "view_index,frame_path,timestamp_ns,detected,observation_count,"
        "centroid_x_norm,centroid_y_norm,bbox_area_ratio,orientation_deg,"
        "aspect_ratio,coverage_cell_count,sharpness,redundancy_candidate,"
        "redundant_with_view,notes"));
    MSCAL_CHECK(contains(csv.value(), "0,/data/frame_0.png,1000000,true,16,"));
    MSCAL_CHECK(contains(csv.value(), "1,/data/frame_1.png,,false,0,,,,,,,"));
    MSCAL_CHECK(contains(csv.value(), "target not detected"));
    const auto csv2 = save_camera_dataset_view_quality_csv_to_string(pre);
    MSCAL_CHECK(csv2.ok() && csv.value() == csv2.value());
  }

  // --- J. YAML summary serialization ---------------------------------------------
  {
    CameraPreflightInput input;
    input.sensor_id    = "camera:cam0";
    input.image_width  = 640;
    input.image_height = 480;
    input.views.push_back(make_view(0, 64.0, 48.0, 128.0, 96.0));
    input.total_input_frame_count = 2;
    const auto pre  = compute_camera_dataset_preflight(input);
    const auto yaml = save_camera_dataset_quality_summary_to_string(pre);
    MSCAL_CHECK(yaml.ok());
    MSCAL_CHECK(contains(yaml.value(),
                         "schema: mscal.camera_dataset_preflight.v1"));
    MSCAL_CHECK(contains(yaml.value(), "advisory_only: true"));
    MSCAL_CHECK(contains(yaml.value(), "detection_ratio: 0.5"));
    MSCAL_CHECK(contains(yaml.value(), "observation_count_distribution"));
    MSCAL_CHECK(contains(yaml.value(), "covered_cell_count: 1"));
    MSCAL_CHECK(contains(yaml.value(), "occupied_log2_bins"));
    MSCAL_CHECK(contains(yaml.value(), "no 3D pose is computed"));
    MSCAL_CHECK(contains(yaml.value(), "no views are removed or deselected"));
    MSCAL_CHECK(contains(yaml.value(), "classification: insufficient"));
    MSCAL_CHECK(contains(yaml.value(),
                         "does not replace or modify the post-calibration "
                         "quality gate"));
  }

  MSCAL_TEST_REPORT("unit_camera_dataset_preflight");
}
