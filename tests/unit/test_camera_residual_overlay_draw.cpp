// unit test for camera residual overlay mapping (MSCAL_WITH_GUI only).

#include <cmath>
#include <iostream>
#include <limits>
#include <string>

#include "workbench/camera_overlay_draw.hpp"
#include "workbench/camera_residual_overlay_model.hpp"

namespace {

int fail(const std::string& msg) {
  std::cerr << "[fail] " << msg << '\n';
  return 1;
}

bool near(float a, float b, float eps = 0.001f) {
  return std::fabs(a - b) <= eps;
}

}  // namespace

int main() {
  using mscal::gui::workbench::CameraCornerResidual;
  using mscal::gui::workbench::CameraResidualOverlayRenderOptions;
  using mscal::gui::workbench::CameraResidualSeverity;
  using mscal::gui::workbench::CameraViewResiduals;
  using mscal::gui::workbench::OverlayDisplayPoint;
  using mscal::gui::workbench::OverlayDisplaySize;
  using mscal::gui::workbench::classify_residual_severity;
  using mscal::gui::workbench::draw_camera_residual_overlay;
  using mscal::gui::workbench::map_image_pixel_to_display;

  const OverlayDisplayPoint top_left{10.0f, 20.0f};
  const OverlayDisplaySize display{200.0f, 100.0f};

  {
    const OverlayDisplayPoint obs =
        map_image_pixel_to_display(top_left, display, 64, 48, 32.0, 24.0);
    const OverlayDisplayPoint proj =
        map_image_pixel_to_display(top_left, display, 64, 48, 36.0, 28.0);
    if (!near(obs.x, top_left.x + 100.0f) || !near(obs.y, top_left.y + 50.0f)) {
      return fail("observed mapping incorrect");
    }
    if (!near(proj.x, top_left.x + 112.5f) || !near(proj.y, top_left.y + 58.33f, 0.1f)) {
      return fail("projected mapping incorrect");
    }
  }

  {
    if (classify_residual_severity(1.0, 2.0, 5.0) != CameraResidualSeverity::Ok) {
      return fail("ok severity");
    }
    if (classify_residual_severity(3.0, 2.0, 5.0) !=
        CameraResidualSeverity::Warning) {
      return fail("warning severity");
    }
    if (classify_residual_severity(6.0, 2.0, 5.0) !=
        CameraResidualSeverity::Severe) {
      return fail("severe severity");
    }
  }

  {
    CameraViewResiduals view;
    view.corners.push_back(CameraCornerResidual{
        .observed_x = 12.0, .observed_y = 10.0, .projected_x = 16.0,
        .projected_y = 14.0, .residual_x = 4.0, .residual_y = 4.0,
        .residual_norm_px = 5.6569});
    view.corners.push_back(CameraCornerResidual{
        .observed_x = 200.0,
        .observed_y = 10.0,
        .projected_x = 201.0,
        .projected_y = 11.0,
        .residual_x = 1.0,
        .residual_y = 1.0,
        .residual_norm_px = 1.4142});
    view.corners.push_back(CameraCornerResidual{
        .observed_x = 20.0,
        .observed_y = std::numeric_limits<double>::quiet_NaN(),
        .projected_x = 21.0,
        .projected_y = 22.0,
        .residual_norm_px = 1.0});

    CameraResidualOverlayRenderOptions opts;
    opts.show_residual_vectors  = true;
    opts.show_projected_points  = true;
    const auto stats =
        draw_camera_residual_overlay(nullptr, top_left, display, 64, 48, view, opts);
    if (stats.corner_count != 3) {
      return fail("corner_count");
    }
    if (stats.drawn_count != 1) {
      return fail("expected 1 drawable residual corner");
    }
    if (stats.skipped_out_of_bounds != 1) {
      return fail("expected 1 out-of-bounds");
    }
    if (stats.skipped_non_finite != 1) {
      return fail("expected 1 non-finite");
    }
    if (stats.max_residual_norm_px < 5.0) {
      return fail("max_residual_norm_px");
    }
  }

  {
    CameraViewResiduals view;
    view.corners.push_back(CameraCornerResidual{
        .observed_x = 1.0, .observed_y = 1.0, .projected_x = 2.0, .projected_y = 2.0,
        .residual_norm_px = 1.4142});
    CameraResidualOverlayRenderOptions opts;
    const auto stats =
        draw_camera_residual_overlay(nullptr, top_left, display, 0, 0, view, opts);
    if (stats.drawn_count != 0 || stats.skipped_out_of_bounds != 1) {
      return fail("zero image dimension should skip safely");
    }
  }

  std::cout << "[pass] unit_camera_residual_overlay_draw\n";
  return 0;
}
