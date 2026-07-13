// Unit tests for M7a camera quality diagnostics (per-view + aggregate).
//
// Diagnostics are pure derivations from an existing reprojection report:
// they must never modify the report and outlier candidates are informational.

#include "check_macros.hpp"

#include <string>
#include <vector>

#include "mscal/calibration/camera_intrinsics/camera_quality_diagnostics.hpp"
#include "mscal/calibration/camera_intrinsics/camera_reprojection_report.hpp"

using mscal::calibration::camera_intrinsics::CameraQualityDiagnostics;
using mscal::calibration::camera_intrinsics::CameraReprojectionReport;
using mscal::calibration::camera_intrinsics::CameraReprojectionViewReport;
using mscal::calibration::camera_intrinsics::compute_camera_quality_diagnostics;
using mscal::calibration::camera_intrinsics::save_camera_quality_summary_to_string;
using mscal::calibration::camera_intrinsics::save_camera_view_quality_csv_to_string;
using mscal::calibration::camera_intrinsics::worst_views_by_rmse;

namespace {

bool contains(const std::string& haystack, const std::string& needle) {
  return haystack.find(needle) != std::string::npos;
}

CameraReprojectionViewReport make_view(std::size_t index, double rmse,
                                       double mean, double max,
                                       std::size_t points = 70) {
  CameraReprojectionViewReport v;
  v.view_index    = index;
  v.frame_path    = "/data/frame_" + std::to_string(index) + ".bmp";
  v.timestamp_ns  = static_cast<std::int64_t>(index + 1) * 1000000;
  v.pose_ok       = true;
  v.point_count   = points;
  v.rmse_px       = rmse;
  v.mean_error_px = mean;
  v.max_error_px  = max;
  return v;
}

// Seven tight views plus one clear outlier: MAD-based rule must flag exactly
// the outlier while ranking is stable and observation counts are preserved.
CameraReprojectionReport make_report_with_outlier() {
  CameraReprojectionReport r;
  r.sensor_id    = "camera:cam0";
  r.solver_name  = "opencv_pinhole";
  r.camera_model = "pinhole";
  r.image_width  = 640;
  r.image_height = 480;
  r.views.push_back(make_view(0, 0.30, 0.25, 0.60));
  r.views.push_back(make_view(1, 0.31, 0.26, 0.61));
  r.views.push_back(make_view(2, 0.29, 0.24, 0.58));
  r.views.push_back(make_view(3, 0.32, 0.27, 0.62));
  r.views.push_back(make_view(4, 0.30, 0.25, 0.59));
  r.views.push_back(make_view(5, 0.33, 0.28, 0.65));
  r.views.push_back(make_view(6, 0.28, 0.23, 0.55));
  r.views.push_back(make_view(7, 2.50, 1.90, 5.20, 42));
  r.view_count        = r.views.size();
  r.observation_count = r.views.size();
  r.total_point_count = 7 * 70 + 42;
  r.rmse_px           = 0.95;
  r.mean_error_px     = 0.45;
  r.median_error_px   = 0.30;
  r.max_error_px      = 5.20;
  return r;
}

}  // namespace

int main() {
  const auto report = make_report_with_outlier();
  const auto diag   = compute_camera_quality_diagnostics(report);

  // --- aggregates ------------------------------------------------------------
  MSCAL_CHECK_EQ(diag.view_count, static_cast<std::size_t>(8));
  MSCAL_CHECK_EQ(diag.total_observation_count, static_cast<std::size_t>(532));
  MSCAL_CHECK_NEAR(diag.overall_rmse_px, 0.95, 1e-12);
  MSCAL_CHECK_NEAR(diag.max_error_px, 5.20, 1e-12);
  // sorted rmse: .28 .29 .30 .30 .31 .32 .33 2.50 -> median (.30+.31)/2
  MSCAL_CHECK_NEAR(diag.median_view_rmse_px, 0.305, 1e-12);
  // nearest-rank p95 of 8 samples -> ceil(0.95*8)=8 -> last element
  MSCAL_CHECK_NEAR(diag.p95_view_rmse_px, 2.50, 1e-12);
  MSCAL_CHECK_NEAR(diag.max_view_rmse_px, 2.50, 1e-12);

  // --- outlier candidates (median/MAD, informational) -------------------------
  // abs deviations from median: .025 .015 .005 .005 .005 .015 .025 2.195
  // sorted -> median of {.005,.005,.005,.015,.015,.025,.025,2.195} = .015
  MSCAL_CHECK_NEAR(diag.view_rmse_mad_px, 0.015, 1e-12);
  MSCAL_CHECK_NEAR(diag.outlier_threshold_px, 0.305 + 3.0 * 1.4826 * 0.015,
                   1e-12);
  MSCAL_CHECK_EQ(diag.outlier_candidate_count, static_cast<std::size_t>(1));
  MSCAL_CHECK_EQ(diag.outlier_method, std::string("median_mad_z3"));

  // Per-view diagnostics stay in original view order and keep identifiers.
  MSCAL_CHECK_EQ(diag.views.size(), static_cast<std::size_t>(8));
  MSCAL_CHECK_EQ(diag.views[7].view_index, static_cast<std::size_t>(7));
  MSCAL_CHECK_EQ(diag.views[7].frame_path, std::string("/data/frame_7.bmp"));
  MSCAL_CHECK_EQ(diag.views[7].point_count, static_cast<std::size_t>(42));
  MSCAL_CHECK(diag.views[7].outlier_candidate);
  MSCAL_CHECK(!diag.views[0].outlier_candidate);
  MSCAL_CHECK(diag.views[7].robust_score > 3.0);

  // --- ranking ----------------------------------------------------------------
  MSCAL_CHECK_EQ(diag.views[7].worst_rank, static_cast<std::size_t>(1));
  MSCAL_CHECK_EQ(diag.views[6].worst_rank, static_cast<std::size_t>(8));
  const auto worst = worst_views_by_rmse(diag, 3);
  MSCAL_CHECK_EQ(worst.size(), static_cast<std::size_t>(3));
  MSCAL_CHECK_EQ(worst[0].view_index, static_cast<std::size_t>(7));
  MSCAL_CHECK_EQ(worst[1].view_index, static_cast<std::size_t>(5));
  MSCAL_CHECK_EQ(worst[2].view_index, static_cast<std::size_t>(3));

  // Ties are broken by view_index for a stable, deterministic ranking.
  {
    CameraReprojectionReport tie;
    tie.views.push_back(make_view(0, 0.5, 0.4, 0.9));
    tie.views.push_back(make_view(1, 0.5, 0.4, 0.9));
    tie.views.push_back(make_view(2, 0.5, 0.4, 0.9));
    const auto tie_diag = compute_camera_quality_diagnostics(tie);
    MSCAL_CHECK_EQ(tie_diag.views[0].worst_rank, static_cast<std::size_t>(1));
    MSCAL_CHECK_EQ(tie_diag.views[1].worst_rank, static_cast<std::size_t>(2));
    MSCAL_CHECK_EQ(tie_diag.views[2].worst_rank, static_cast<std::size_t>(3));
    // Identical rmse -> MAD == 0 -> no candidates flagged.
    MSCAL_CHECK_EQ(tie_diag.outlier_candidate_count,
                   static_cast<std::size_t>(0));
    MSCAL_CHECK(!tie_diag.views[0].outlier_candidate);
  }

  // Empty report: no views, no candidates, zeroed aggregates.
  {
    const CameraReprojectionReport empty;
    const auto empty_diag = compute_camera_quality_diagnostics(empty);
    MSCAL_CHECK_EQ(empty_diag.view_count, static_cast<std::size_t>(0));
    MSCAL_CHECK_EQ(empty_diag.outlier_candidate_count,
                   static_cast<std::size_t>(0));
    MSCAL_CHECK(empty_diag.views.empty());
  }

  // --- view_quality.csv --------------------------------------------------------
  const auto csv = save_camera_view_quality_csv_to_string(diag);
  MSCAL_CHECK(csv.ok());
  MSCAL_CHECK(contains(csv.value(),
                       "worst_rank,view_index,frame_path,timestamp_ns,pose_ok,"
                       "point_count,rmse_px,mean_error_px,max_error_px,"
                       "robust_score,outlier_candidate"));
  // Worst view is the first data row.
  MSCAL_CHECK(contains(csv.value(), "\n1,7,/data/frame_7.bmp,8000000,true,42,"));
  MSCAL_CHECK(contains(csv.value(), ",true\n"));
  // Deterministic: two invocations emit identical bytes.
  const auto csv2 = save_camera_view_quality_csv_to_string(diag);
  MSCAL_CHECK(csv2.ok() && csv.value() == csv2.value());

  // CSV fields containing commas must be quoted.
  {
    CameraReprojectionReport odd;
    auto v = make_view(0, 0.5, 0.4, 0.9);
    v.frame_path = "/data/dir,with,commas/frame.bmp";
    odd.views.push_back(v);
    const auto odd_csv = save_camera_view_quality_csv_to_string(
        compute_camera_quality_diagnostics(odd));
    MSCAL_CHECK(odd_csv.ok());
    MSCAL_CHECK(contains(odd_csv.value(),
                         "\"/data/dir,with,commas/frame.bmp\""));
  }

  // --- quality_summary.yaml -----------------------------------------------------
  const auto yaml = save_camera_quality_summary_to_string(diag);
  MSCAL_CHECK(yaml.ok());
  MSCAL_CHECK(contains(yaml.value(), "schema: mscal.camera_quality_summary.v1"));
  MSCAL_CHECK(contains(yaml.value(), "informational_only: true"));
  MSCAL_CHECK(contains(yaml.value(), "view_count: 8"));
  MSCAL_CHECK(contains(yaml.value(), "total_observation_count: 532"));
  MSCAL_CHECK(contains(yaml.value(), "median_view_rmse_px"));
  MSCAL_CHECK(contains(yaml.value(), "p95_view_rmse_px"));
  MSCAL_CHECK(contains(yaml.value(), "max_view_rmse_px"));
  MSCAL_CHECK(contains(yaml.value(), "method: median_mad_z3"));
  MSCAL_CHECK(contains(yaml.value(), "no views are removed"));
  MSCAL_CHECK(contains(yaml.value(), "candidate_count: 1"));
  MSCAL_CHECK(contains(yaml.value(), "worst_views:"));
  MSCAL_CHECK(contains(yaml.value(), "frame_path: /data/frame_7.bmp"));

  MSCAL_TEST_REPORT("unit_camera_quality_diagnostics");
}
