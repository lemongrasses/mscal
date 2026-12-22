#include "corner_rays.hpp"

#include <cmath>

#include <opencv2/calib3d.hpp>

namespace mscal::algorithms::camera_imu {

cv::Vec3d bearing(const camera_intrinsics::CameraModel& cam, const cv::Point2f& px) {
  if (cam.is_fisheye()) {
    const double mx = (px.x - cam.cx) / cam.fx, my = (px.y - cam.cy) / cam.fy, td = std::hypot(mx, my);
    if (td < 1e-12) return {0, 0, 1};
    const auto k = [&](std::size_t i) { return i < cam.dist.size() ? cam.dist[i] : 0.0; };
    double th = td;
    for (int it = 0; it < 20; ++it) {  // theta (1 + k1 theta^2 + ...) = theta_d
      const double t2 = th * th;
      const double f = th * (1 + t2 * (k(0) + t2 * (k(1) + t2 * (k(2) + t2 * k(3))))) - td;
      const double df = 1 + t2 * (3 * k(0) + t2 * (5 * k(1) + t2 * (7 * k(2) + t2 * 9 * k(3))));
      th -= f / df;
    }
    const double s = std::sin(th) / td;
    return {mx * s, my * s, std::cos(th)};
  }
  std::vector<cv::Point2f> in{px}, out;
  cv::undistortPoints(in, out, cv::Mat(cam.K()), cv::Mat(cam.opencv_radtan()), cv::noArray(), cv::noArray(),
                          cv::TermCriteria(cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 50, 1e-12));
  const cv::Vec3d b(out[0].x, out[0].y, 1.0);
  return b * (1.0 / cv::norm(b));
}

std::vector<CornerRay> corner_rays(const camera_intrinsics::CameraModel& cam, const camera_intrinsics::View& view) {
  std::vector<CornerRay> out;
  out.reserve(view.image_points.size());
  for (std::size_t j = 0; j < view.image_points.size(); ++j) {
    const cv::Vec3d b = bearing(cam, view.image_points[j]);
    const cv::Vec3d h = std::abs(b[0]) < 0.9 ? cv::Vec3d(1, 0, 0) : cv::Vec3d(0, 1, 0);
    cv::Vec3d e1 = h - b * b.dot(h);
    e1 *= 1.0 / cv::norm(e1);
    out.push_back({cv::Vec3d(view.object_points[j].x, view.object_points[j].y, view.object_points[j].z), e1, b.cross(e1)});
  }
  return out;
}

}  // namespace mscal::algorithms::camera_imu
