// unit test for camera overlay coordinate mapping (MSCAL_WITH_GUI only).

#include <cmath>
#include <iostream>
#include <limits>
#include <string>

#include "workbench/camera_overlay_draw.hpp"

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
  using mscal::gui::workbench::CameraCornerObservation;
  using mscal::gui::workbench::CameraObservationFrame;
  using mscal::gui::workbench::CameraOverlayRenderOptions;
  using mscal::gui::workbench::OverlayDisplayPoint;
  using mscal::gui::workbench::OverlayDisplaySize;
  using mscal::gui::workbench::draw_camera_corner_overlay;
  using mscal::gui::workbench::map_image_pixel_to_display;

  const OverlayDisplayPoint top_left{10.0f, 20.0f};
  const OverlayDisplaySize display{200.0f, 100.0f};

  {
    const OverlayDisplayPoint p =
        map_image_pixel_to_display(top_left, display, 64, 48, 32.0, 24.0);
    if (!near(p.x, top_left.x + 100.0f) || !near(p.y, top_left.y + 50.0f)) {
      return fail("pixel coordinate mapping incorrect");
    }
  }

  {
    const OverlayDisplayPoint center =
        map_image_pixel_to_display(top_left, display, 100, 100, 50.0, 50.0);
    if (!near(center.x, top_left.x + 100.0f) ||
        !near(center.y, top_left.y + 50.0f)) {
      return fail("center point should map to display center");
    }
  }

  {
    CameraObservationFrame frame;
    frame.corners.push_back(CameraCornerObservation{.image_x = 10.0,
                                                    .image_y = 10.0});
    frame.corners.push_back(CameraCornerObservation{.image_x = 200.0,
                                                    .image_y = 10.0});
    frame.corners.push_back(
        CameraCornerObservation{
            .image_x = std::numeric_limits<double>::quiet_NaN(), .image_y = 5.0});

    CameraOverlayRenderOptions off;
    off.show_corners = false;
    const auto stats =
        draw_camera_corner_overlay(nullptr, top_left, display, 64, 48, frame, off);
    if (stats.corner_count != 3) {
      return fail("corner_count should be 3");
    }
    if (stats.drawn_count != 0) {
      return fail("show_corners false should draw nothing");
    }

    CameraOverlayRenderOptions opts;
    opts.show_corners = true;
    const auto stats2 =
        draw_camera_corner_overlay(nullptr, top_left, display, 64, 48, frame, opts);
    if (stats2.drawn_count != 1) {
      return fail("expected 1 in-bounds corner drawn");
    }
    if (stats2.skipped_out_of_bounds != 1) {
      return fail("expected 1 out-of-bounds corner skipped");
    }
    if (stats2.skipped_non_finite != 1) {
      return fail("expected 1 non-finite corner skipped");
    }
  }

  {
    CameraObservationFrame frame;
    frame.corners.push_back(CameraCornerObservation{.image_x = 1.0, .image_y = 1.0});
    CameraOverlayRenderOptions opts;
    opts.show_corners = true;
    const auto stats = draw_camera_corner_overlay(nullptr, top_left, display, 0, 0,
                                                  frame, opts);
    if (stats.drawn_count != 0 || stats.skipped_out_of_bounds != 1) {
      return fail("zero image dimension should skip corners safely");
    }
  }

  std::cout << "[pass] unit_camera_overlay_draw\n";
  return 0;
}
