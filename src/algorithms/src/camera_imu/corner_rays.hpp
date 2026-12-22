#pragma once

// The target corners of a picture as rays: the residual of a corner is taken on the plane at right angles to the ray it
// was seen along, so that it holds for a fisheye too. Shared by the refinement (vi_refine) and gyro_attitude.

#include <vector>

#include <opencv2/core.hpp>

#include "camera_intrinsics/camera_intrinsics.hpp"

namespace mscal::algorithms::camera_imu {

// Unit ray of a pixel under the fixed intrinsics (camera frame).
cv::Vec3d bearing(const camera_intrinsics::CameraModel& cam, const cv::Point2f& px);

struct CornerRay {
  cv::Vec3d X;       // the corner on the target
  cv::Vec3d e1, e2;  // unit vectors at right angles to its ray and to each other
};
std::vector<CornerRay> corner_rays(const camera_intrinsics::CameraModel& cam, const camera_intrinsics::View& view);

}  // namespace mscal::algorithms::camera_imu
