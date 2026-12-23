#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <regex>
#include <set>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

#include "mscal/core/parse.hpp"

#include "camera_intrinsics.hpp"

namespace mscal::algorithms::camera_intrinsics {

Json CameraModel::to_json() const {
  return Json{{"model", model},
              {"width", width},
              {"height", height},
              {"intrinsics", {{"fx", fx}, {"fy", fy}, {"cx", cx}, {"cy", cy}}},
              {"distortion",
               {{"model", is_fisheye() ? "equidistant" : "radtan"},
                {"coefficients", dist},
                {"order", is_fisheye() ? Json::array({"k1", "k2", "k3", "k4"})
                                       : (dist.size() == 5 ? Json::array({"k1", "k2", "p1", "p2", "k3"})
                                                           : Json::array({"k1", "k2", "p1", "p2"}))}}}};
}

Result<CameraModel> CameraModel::from_json(const Json& j) {
  try {
    CameraModel c;
    c.model = j.at("model").get<std::string>();
    c.width = j.at("width").get<int>();
    c.height = j.at("height").get<int>();
    const Json& in = j.at("intrinsics");
    c.fx = in.at("fx").get<double>();
    c.fy = in.at("fy").get<double>();
    c.cx = in.at("cx").get<double>();
    c.cy = in.at("cy").get<double>();
    c.dist = j.at("distortion").at("coefficients").get<std::vector<double>>();
    if (c.model != "pinhole-radtan" && c.model != "pinhole-equi") {
      return make_error("camera.model", "unsupported camera model '" + c.model + "'");
    }
    const bool ok_size = c.dist.size() == 4 || (!c.is_fisheye() && c.dist.size() == 5);
    if (!ok_size) return make_error("camera.model", "unexpected number of distortion coefficients");
    return c;
  } catch (const std::exception& e) {
    return make_error("camera.model", std::string("invalid camera result: ") + e.what());
  }
}

Json views_to_json(const std::vector<View>& views) {
  Json arr = Json::array();
  for (const auto& v : views) {
    Json pts = Json::array();
    Json obj = Json::array();
    for (std::size_t i = 0; i < v.ids.size(); ++i) {
      pts.push_back({v.image_points[i].x, v.image_points[i].y});
      obj.push_back({v.object_points[i].x, v.object_points[i].y, v.object_points[i].z});
    }
    Json jv = {{"frame_index", v.frame_index}, {"timestamp_ns", v.timestamp_ns}, {"image", v.image},
               {"ids", v.ids}, {"image_points", pts}, {"object_points", obj}};
    if (v.has_pose) {
      jv["rvec"] = {v.rvec[0], v.rvec[1], v.rvec[2]};
      jv["tvec"] = {v.tvec[0], v.tvec[1], v.tvec[2]};
    }
    arr.push_back(std::move(jv));
  }
  return Json{{"schema", "mscal.camera_views.v1"}, {"views", arr}};
}

Result<std::vector<View>> views_from_json(const Json& j) {
  try {
    std::vector<View> out;
    for (const auto& jv : j.at("views")) {
      View v;
      v.frame_index = jv.at("frame_index").get<int>();
      v.timestamp_ns = jv.value("timestamp_ns", std::int64_t{0});
      v.image = jv.value("image", std::string());
      v.ids = jv.at("ids").get<std::vector<int>>();
      for (const auto& p : jv.at("image_points")) {
        v.image_points.emplace_back(p[0].get<float>(), p[1].get<float>());
      }
      for (const auto& p : jv.at("object_points")) {
        v.object_points.emplace_back(p[0].get<float>(), p[1].get<float>(), p[2].get<float>());
      }
      if (jv.contains("rvec")) {
        for (int i = 0; i < 3; ++i) {
          v.rvec[i] = jv["rvec"][static_cast<std::size_t>(i)].get<double>();
          v.tvec[i] = jv["tvec"][static_cast<std::size_t>(i)].get<double>();
        }
        v.has_pose = true;
      }
      out.push_back(std::move(v));
    }
    return out;
  } catch (const std::exception& e) {
    return make_error("camera.views", std::string("invalid views artifact: ") + e.what());
  }
}

namespace {

// Equidistant model with theta = atan2(r, z), valid beyond 90 deg (cv::fisheye::projectPoints uses
// atan(r / z), which mirrors points behind the camera plane through the principal point).
std::vector<cv::Point2d> project_equi(const CameraModel& cam, const std::vector<cv::Point3f>& obj,
                                      const cv::Vec3d& rvec, const cv::Vec3d& tvec) {
  cv::Matx33d R;
  cv::Rodrigues(rvec, R);
  std::vector<cv::Point2d> out;
  out.reserve(obj.size());
  for (const auto& p : obj) {
    const cv::Vec3d c = R * cv::Vec3d(p.x, p.y, p.z) + tvec;
    const double r = std::hypot(c[0], c[1]);
    const double th = std::atan2(r, c[2]), th2 = th * th;
    const double thd = th * (1 + th2 * (cam.dist[0] + th2 * (cam.dist[1] + th2 * (cam.dist[2] + th2 * cam.dist[3]))));
    const double s = r > 1e-12 ? thd / r : 1.0 / std::max(c[2], 1e-12);
    out.emplace_back(cam.fx * s * c[0] + cam.cx, cam.fy * s * c[1] + cam.cy);
  }
  return out;
}

}  // namespace

std::vector<cv::Point2f> project(const CameraModel& cam, const std::vector<cv::Point3f>& obj,
                                 const cv::Vec3d& rvec, const cv::Vec3d& tvec) {
  std::vector<cv::Point2f> out;
  if (obj.empty()) return out;
  if (cam.is_fisheye()) {
    for (const auto& q : project_equi(cam, obj, rvec, tvec)) out.emplace_back(q);
  } else {
    const std::vector<double> D = cam.opencv_radtan();
    cv::projectPoints(obj, rvec, tvec, cam.K(), D, out);
  }
  return out;
}

namespace {

// Levenberg-Marquardt on the pixel reprojection error of one fisheye view (rvec, tvec only).
bool refine_fisheye_pose(const CameraModel& cam, View& v) {
  const auto n = static_cast<int>(v.object_points.size());
  auto residual = [&](const cv::Vec3d& r, const cv::Vec3d& t) {
    const auto proj = project_equi(cam, v.object_points, r, t);
    cv::Mat e(2 * n, 1, CV_64F);
    for (int i = 0; i < n; ++i) {
      e.at<double>(2 * i) = proj[static_cast<std::size_t>(i)].x - v.image_points[static_cast<std::size_t>(i)].x;
      e.at<double>(2 * i + 1) = proj[static_cast<std::size_t>(i)].y - v.image_points[static_cast<std::size_t>(i)].y;
    }
    return e;
  };
  auto jacobian = [&](const cv::Vec3d& r, const cv::Vec3d& t) {  // central differences
    cv::Mat J(2 * n, 6, CV_64F);
    for (int k = 0; k < 6; ++k) {
      const double h = 1e-6;
      cv::Vec3d rp = r, rm = r, tp = t, tm = t;
      if (k < 3) rp[k] += h, rm[k] -= h;
      else tp[k - 3] += h, tm[k - 3] -= h;
      const cv::Mat d = (residual(rp, tp) - residual(rm, tm)) / (2 * h);
      d.copyTo(J.col(k));
    }
    return J;
  };
  cv::Vec3d r = v.rvec, t = v.tvec;
  cv::Mat e = residual(r, t), J = jacobian(r, t);
  double cost = e.dot(e), lambda = 1e-3;
  for (int it = 0; it < 50; ++it) {
    const cv::Mat A = J.t() * J, g = J.t() * e;
    bool improved = false;
    while (lambda < 1e8) {
      cv::Mat Ad = A.clone();
      for (int k = 0; k < 6; ++k) Ad.at<double>(k, k) *= 1.0 + lambda;
      cv::Mat dx;
      if (!cv::solve(Ad, -g, dx, cv::DECOMP_CHOLESKY)) { lambda *= 10; continue; }
      const cv::Vec3d r2 = r + cv::Vec3d(dx.at<double>(0), dx.at<double>(1), dx.at<double>(2));
      const cv::Vec3d t2 = t + cv::Vec3d(dx.at<double>(3), dx.at<double>(4), dx.at<double>(5));
      const cv::Mat e2 = residual(r2, t2);
      const double c2 = e2.dot(e2);
      if (c2 < cost) {
        const bool done = cost - c2 < 1e-12 * cost;
        r = r2, t = t2, cost = c2, lambda = std::max(lambda / 10, 1e-9), improved = true;
        e = e2, J = jacobian(r, t);
        if (done) it = 50;
        break;
      }
      lambda *= 10;
    }
    if (!improved) break;
  }
  if (!std::isfinite(cost)) return false;
  v.rvec = r, v.tvec = t;
  return true;
}

}  // namespace

namespace {

// The points lie on one line, or nearly: across it they spread under a thousandth of what they do along it. A single row of
// tags is a hundred times wider.
bool on_one_line(const std::vector<cv::Point3f>& points) {
  cv::Vec3d mean(0, 0, 0);
  for (const auto& p : points) mean += cv::Vec3d(p.x, p.y, p.z);
  mean *= 1.0 / static_cast<double>(points.size());
  cv::Matx33d M = cv::Matx33d::zeros();
  for (const auto& p : points) {
    const cv::Vec3d d = cv::Vec3d(p.x, p.y, p.z) - mean;
    M += d * d.t();
  }
  cv::Vec3d e;  // squares of the singular values, the largest first
  cv::eigen(M, e);
  return !(e[1] > 1e-6 * e[0]);
}

}  // namespace

std::string no_pose_note(std::size_t count, const std::string& one, const std::string& many) {
  if (count == 0) return "";
  return "; " + std::to_string(count) + " " + (count == 1 ? one : many) + " left out: the corners there do not fix the pose of the board, as when all are on one line";
}

bool solve_pose(const CameraModel& cam, View& v) {
  v.has_pose = false;
  if (v.object_points.size() < 4 || on_one_line(v.object_points)) return false;
  bool ok = false;
  try {
    if (cam.is_fisheye()) {
      const cv::Vec4d D(cam.dist[0], cam.dist[1], cam.dist[2], cam.dist[3]);
      std::vector<cv::Point2f> und;
      cv::fisheye::undistortPoints(v.image_points, und, cam.K(), D);
      // Initialise from corners within ~80 deg: near 90 deg the normalised plane (tan) blows up.
      std::vector<cv::Point3f> init_obj;
      std::vector<cv::Point2f> init_und;
      for (std::size_t i = 0; i < und.size(); ++i) {
        if (std::isfinite(und[i].x) && std::isfinite(und[i].y) && std::hypot(und[i].x, und[i].y) < 5.7) {
          init_obj.push_back(v.object_points[i]);
          init_und.push_back(und[i]);
        }
      }
      ok = init_obj.size() >= 4 && cv::solvePnP(init_obj, init_und, cv::Matx33d::eye(), cv::noArray(),
                                                  v.rvec, v.tvec, false, cv::SOLVEPNP_IPPE);
      // Then fit all corners in pixels (the normalised-plane error over-weights wide-angle corners).
      if (ok) ok = refine_fisheye_pose(cam, v);
    } else {
      const std::vector<double> D = cam.opencv_radtan();
      ok = cv::solvePnP(v.object_points, v.image_points, cam.K(), D, v.rvec, v.tvec, false,
                        cv::SOLVEPNP_IPPE);
      if (ok) {
        ok = cv::solvePnP(v.object_points, v.image_points, cam.K(), D, v.rvec, v.tvec, true,
                          cv::SOLVEPNP_ITERATIVE);
      }
    }
  } catch (const cv::Exception&) {
    ok = false;
  }
  ok = ok && std::isfinite(cv::norm(v.rvec)) && std::isfinite(cv::norm(v.tvec));
  v.has_pose = ok;
  return ok;
}

double rms_error(const CameraModel& cam, const std::vector<View>& views, std::vector<double>* per_view) {
  double sum = 0.0;
  std::size_t n = 0;
  if (per_view) per_view->clear();
  for (const auto& v : views) {
    if (!v.has_pose) {
      if (per_view) per_view->push_back(std::nan(""));
      continue;
    }
    const auto proj = project(cam, v.object_points, v.rvec, v.tvec);
    double vs = 0.0;
    for (std::size_t i = 0; i < proj.size(); ++i) {
      const double dx = proj[i].x - v.image_points[i].x;
      const double dy = proj[i].y - v.image_points[i].y;
      vs += dx * dx + dy * dy;
    }
    sum += vs;
    n += proj.size();
    if (per_view) per_view->push_back(proj.empty() ? 0.0 : std::sqrt(vs / static_cast<double>(proj.size())));
  }
  return n ? std::sqrt(sum / static_cast<double>(n)) : std::nan("");
}

double coverage_fraction(const std::vector<View>& views, cv::Size size) {
  return coverage_fraction_within(views, size, size.width / 2.0, size.height / 2.0, std::numeric_limits<double>::infinity());
}

CoverageCells coverage_cells(const std::vector<View>& views, cv::Size size, double cx, double cy, double valid_radius_px) {
  constexpr int kCols = 8, kRows = 6;
  CoverageCells out;
  out.columns = kCols, out.rows = kRows;
  out.cells.resize(static_cast<std::size_t>(kCols) * kRows);
  const auto at = [&](int r, int c) -> CoverageCells::Cell& { return out.cells[static_cast<std::size_t>(r) * kCols + static_cast<std::size_t>(c)]; };
  for (const auto& v : views) {
    for (const auto& p : v.image_points) {
      const int c = std::clamp(static_cast<int>(p.x / static_cast<float>(size.width) * kCols), 0, kCols - 1);
      const int r = std::clamp(static_cast<int>(p.y / static_cast<float>(size.height) * kRows), 0, kRows - 1);
      at(r, c).hit = true;
    }
  }
  for (int r = 0; r < kRows; ++r) {
    for (int c = 0; c < kCols; ++c) {
      const double u = (c + 0.5) * size.width / kCols, w = (r + 0.5) * size.height / kRows;
      at(r, c).counted = !(std::hypot(u - cx, w - cy) > valid_radius_px);
    }
  }
  return out;
}

double coverage_fraction_within(const std::vector<View>& views, cv::Size size, double cx, double cy, double valid_radius_px) {
  int hit = 0, counted = 0;
  for (const auto& cell : coverage_cells(views, size, cx, cy, valid_radius_px).cells) {
    counted += cell.counted ? 1 : 0;
    hit += cell.counted && cell.hit ? 1 : 0;
  }
  return counted ? static_cast<double>(hit) / counted : 0.0;
}

std::size_t distinct_frames(const std::vector<View>& views) {
  std::set<int> frames;
  for (const auto& v : views) frames.insert(v.frame_index);
  return frames.size();
}

double median(std::vector<double> v) {
  v.erase(std::remove_if(v.begin(), v.end(), [](double x) { return !std::isfinite(x); }), v.end());
  if (v.empty()) return std::nan("");
  std::nth_element(v.begin(), v.begin() + static_cast<std::ptrdiff_t>(v.size() / 2), v.end());
  return v[v.size() / 2];
}

std::vector<View> without_outliers(const std::vector<View>& views, const std::vector<double>& rms, double factor,
                                   std::vector<std::size_t>* outliers) {
  const double limit = std::max(factor * median(rms), 0.5);
  std::vector<View> kept;
  for (std::size_t i = 0; i < views.size(); ++i) {
    if (!views[i].has_pose) continue;
    if (std::isfinite(rms[i]) && rms[i] > limit) {
      if (outliers) outliers->push_back(i);
    } else {
      kept.push_back(views[i]);
    }
  }
  return kept;
}

double tilt_spread_deg(const std::vector<View>& views) {
  std::vector<cv::Vec2d> tilt;
  for (const auto& v : views) {
    if (!v.has_pose) continue;
    cv::Matx33d R;
    cv::Rodrigues(v.rvec, R);
    const cv::Vec3d n(R(0, 2), R(1, 2), R(2, 2));  // target normal in the camera frame
    tilt.emplace_back(std::atan2(n[0], std::abs(n[2])), std::atan2(n[1], std::abs(n[2])));
  }
  if (tilt.size() < 3) return 0.0;
  cv::Vec2d mean(0, 0);
  for (const auto& t : tilt) mean += t / static_cast<double>(tilt.size());
  cv::Matx22d cov = cv::Matx22d::zeros();
  for (const auto& t : tilt) {
    const cv::Vec2d d = t - mean;
    cov += cv::Matx22d(d[0] * d[0], d[0] * d[1], d[0] * d[1], d[1] * d[1]) * (1.0 / static_cast<double>(tilt.size()));
  }
  cv::Mat ev;
  cv::eigen(cv::Mat(cov), ev);  // descending
  return std::sqrt(std::max(0.0, ev.at<double>(1))) * 180.0 / CV_PI;
}

DistortionRange distortion_range(const CameraModel& cam) {
  DistortionRange out;
  for (const double u : {0.0, static_cast<double>(cam.width)}) {
    for (const double v : {0.0, static_cast<double>(cam.height)}) {
      out.corner_radius = std::max(out.corner_radius, std::hypot((u - cam.cx) / cam.fx, (v - cam.cy) / cam.fy));
    }
  }
  // Radial part only (tangential terms are small and do not fold the mapping).
  const bool equi = cam.is_fisheye();
  const auto k = [&](std::size_t i) { return i < cam.dist.size() ? cam.dist[i] : 0.0; };
  const auto f = [&](double x) {
    const double x2 = x * x;
    if (equi) return x * (1 + k(0) * x2 + k(1) * x2 * x2 + k(2) * x2 * x2 * x2 + k(3) * x2 * x2 * x2 * x2);
    return x * (1 + k(0) * x2 + k(1) * x2 * x2 + k(4) * x2 * x2 * x2);
  };
  const double x_max = equi ? CV_PI : 10.0;
  constexpr int kSteps = 20000;
  double prev = 0;
  for (int i = 1; i <= kSteps; ++i) {
    const double fx = f(x_max * i / kSteps);
    if (!(fx > prev)) break;  // folds back (or not finite)
    prev = fx;
    if (prev >= out.corner_radius) break;
  }
  out.reachable_radius = prev;
  out.monotonic_to_corners = out.reachable_radius >= out.corner_radius;
  return out;
}

double observed_radius(const CameraModel& cam, const std::vector<View>& views) {
  double observed = 0;
  for (const auto& v : views) {
    for (const auto& p : v.image_points) observed = std::max(observed, std::hypot((p.x - cam.cx) / cam.fx, (p.y - cam.cy) / cam.fy));
  }
  return observed;
}

double extrapolation_ratio(const CameraModel& cam, const std::vector<View>& views) {
  const double observed = observed_radius(cam, views);
  return observed > 0 ? distortion_range(cam).corner_radius / observed : std::numeric_limits<double>::infinity();
}

cv::Mat lit_maximum(const std::vector<cv::Mat>& gray_images) {
  cv::Mat mx;
  for (const auto& g : gray_images) {
    if (g.empty() || g.type() != CV_8UC1 || (!mx.empty() && g.size() != mx.size())) continue;
    cv::Mat f;
    g.convertTo(f, CV_32F);
    cv::GaussianBlur(f, f, cv::Size(0, 0), 2.0);
    if (mx.empty()) mx = f;
    else cv::max(mx, f, mx);
  }
  return mx;
}

double corner_radius_px(double cx, double cy, cv::Size size) {
  double r = 0;
  for (const double u : {0.0, static_cast<double>(size.width)}) {
    for (const double v : {0.0, static_cast<double>(size.height)}) r = std::max(r, std::hypot(u - cx, v - cy));
  }
  return r;
}

double valid_image_radius(const cv::Mat& lit_max, double cx, double cy, cv::Size size) {
  const double corner = corner_radius_px(cx, cy, size);
  if (lit_max.empty() || lit_max.size() != size) return corner;
  std::vector<float> values(lit_max.begin<float>(), lit_max.end<float>());
  std::nth_element(values.begin(), values.begin() + static_cast<long>(values.size() * 99 / 100), values.end());
  const float lit_level = 0.1f * values[values.size() * 99 / 100];
  // Per 2 px ring: pixels in the image and lit pixels.
  const int rings = static_cast<int>(corner / 2.0) + 1;
  std::vector<int> total(static_cast<std::size_t>(rings), 0), lit(static_cast<std::size_t>(rings), 0);
  for (int y = 0; y < lit_max.rows; ++y) {
    const float* row = lit_max.ptr<float>(y);
    for (int x = 0; x < lit_max.cols; ++x) {
      const auto k = static_cast<std::size_t>(std::min(rings - 1, static_cast<int>(std::hypot(x - cx, y - cy) / 2.0)));
      ++total[k];
      lit[k] += row[x] >= lit_level ? 1 : 0;
    }
  }
  double radius = 0;
  for (std::size_t k = 0; k < total.size(); ++k) {
    if (total[k] > 0 && 2 * lit[k] >= total[k]) radius = 2.0 * static_cast<double>(k + 1);
  }
  return std::min(radius, corner);
}

double grid_cell_px(cv::Size size) { return std::min(size.width / 8.0, size.height / 6.0); }

std::array<cv::Point2f, 4> board_outline(const std::vector<cv::Point3d>& object_points, const std::vector<cv::Point2f>& image_points) {
  double best[4] = {1e300, -1e300, -1e300, 1e300};  // min(x+y), max(x-y), max(x+y), min(x-y)
  std::array<cv::Point2f, 4> out{};
  for (std::size_t i = 0; i < image_points.size(); ++i) {
    const auto& o = object_points[i];
    const double s = o.x + o.y, m = o.x - o.y;
    const cv::Point2f& p = image_points[i];
    if (s < best[0]) best[0] = s, out[0] = p;
    if (m > best[1]) best[1] = m, out[1] = p;
    if (s > best[2]) best[2] = s, out[2] = p;
    if (m < best[3]) best[3] = m, out[3] = p;
  }
  return out;
}

BoardPose board_pose(const std::array<cv::Point2f, 4>& q, const std::vector<cv::Point2f>& pts, cv::Size size) {
  const auto sub = [](const cv::Point2f& a, const cv::Point2f& b) {
    return std::array<double, 2>{static_cast<double>(a.x) - b.x, static_cast<double>(a.y) - b.y};
  };
  // Area of the quadrilateral up-left, up-right, down-right, down-left (ROS _calculate_area).
  const auto a = sub(q[1], q[0]), b = sub(q[2], q[1]), c = sub(q[3], q[2]);
  const std::array<double, 2> p{b[0] + c[0], b[1] + c[1]}, r{a[0] + b[0], a[1] + b[1]};
  const double area = std::abs(p[0] * r[1] - p[1] * r[0]) / 2.0;
  // Skew: angle at up-right between up-left and down-right (ROS _calculate_skew).
  const auto u = sub(q[0], q[1]), v = sub(q[2], q[1]);
  const double ang = std::acos(std::clamp((u[0] * v[0] + u[1] * v[1]) / (std::hypot(u[0], u[1]) * std::hypot(v[0], v[1]) + 1e-12), -1.0, 1.0));
  double mx = 0, my = 0;
  for (const auto& pt : pts) mx += pt.x, my += pt.y;
  mx /= static_cast<double>(pts.size()), my /= static_cast<double>(pts.size());
  const double border = std::sqrt(area);
  BoardPose bp;
  bp.x = std::clamp((mx - border / 2) / (size.width - border), 0.0, 1.0);
  bp.y = std::clamp((my - border / 2) / (size.height - border), 0.0, 1.0);
  bp.size = std::sqrt(area / (static_cast<double>(size.width) * size.height));
  bp.skew = std::min(1.0, 2.0 * std::abs(CV_PI / 2 - ang));
  return bp;
}

double pose_distance(const BoardPose& a, const BoardPose& b) {
  return std::abs(a.x - b.x) + std::abs(a.y - b.y) + std::abs(a.size - b.size) + std::abs(a.skew - b.skew);
}

Reach reach_of(std::vector<FrameReach> f) {
  std::stable_sort(f.begin(), f.end(), [](const FrameReach& a, const FrameReach& b) { return a.radius_px > b.radius_px; });
  const auto one_hold = [](const FrameReach& a, const FrameReach& b) {
    return pose_distance(a.pose, b.pose) <= kAlikePose && std::abs(a.timestamp_ns - b.timestamp_ns) <= kOneHoldNs;
  };
  Reach r;
  if (f.size() >= 2) r.any_two_px = f[1].radius_px;
  for (std::size_t k = 1; k < f.size() && r.two_holds_px == 0; ++k) {
    if (std::any_of(f.begin(), f.begin() + static_cast<std::ptrdiff_t>(k), [&](const FrameReach& further) { return !one_hold(further, f[k]); }))
      r.two_holds_px = f[k].radius_px;
  }
  std::vector<FrameReach> apart;
  for (const auto& x : f) {
    if (std::any_of(apart.begin(), apart.end(), [&](const FrameReach& a) { return one_hold(a, x); })) continue;
    apart.push_back(x);
    if (apart.size() < 3) continue;
    r.three_holds_px = x.radius_px;
    break;
  }
  return r;
}

Reach reach_of(double cx, double cy, const std::vector<View>& views, cv::Size size) {
  std::map<int, std::pair<double, const View*>> frames;  // several boards in one image are one frame
  for (const auto& v : views) {
    double radius = 0;
    for (const auto& p : v.image_points) radius = std::max(radius, std::hypot(p.x - cx, p.y - cy));
    auto& [furthest, by] = frames[v.frame_index];
    if (!by || radius > furthest) furthest = radius, by = &v;
  }
  std::vector<FrameReach> f;
  for (const auto& [index, x] : frames) {
    const auto& [radius, v] = x;
    if (v->image_points.empty() || v->object_points.size() != v->image_points.size()) continue;
    const std::vector<cv::Point3d> object(v->object_points.begin(), v->object_points.end());
    f.push_back({radius, v->timestamp_ns, board_pose(board_outline(object, v->image_points), v->image_points, size)});
  }
  return reach_of(std::move(f));
}

namespace {

SolveResult solve_radtan(cv::Size size, std::vector<View>& views, bool estimate_k3, Effort effort) {
  SolveResult res;
  std::vector<std::vector<cv::Point3f>> obj;
  std::vector<std::vector<cv::Point2f>> img;
  for (const auto& v : views) {
    obj.push_back(v.object_points);
    img.push_back(v.image_points);
  }
  cv::Mat K, D, std_intr, std_extr, per_view;
  std::vector<cv::Mat> rvecs, tvecs;
  const int flags = estimate_k3 ? 0 : cv::CALIB_FIX_K3;
  const cv::TermCriteria until(cv::TermCriteria::COUNT + cv::TermCriteria::EPS, 100, 1e-9);
  try {
    if (effort == Effort::Fast) {
      cv::calibrateCamera(obj, img, size, K, D, rvecs, tvecs, flags | cv::CALIB_USE_LU, until);
    } else {
      cv::calibrateCamera(obj, img, size, K, D, rvecs, tvecs, std_intr, std_extr, per_view, flags, until);
    }
  } catch (const cv::Exception& e) {
    res.message = std::string("calibrateCamera failed: ") + e.what();
    return res;
  }
  res.camera.model = "pinhole-radtan";
  res.camera.width = size.width;
  res.camera.height = size.height;
  res.camera.fx = K.at<double>(0, 0);
  res.camera.fy = K.at<double>(1, 1);
  res.camera.cx = K.at<double>(0, 2);
  res.camera.cy = K.at<double>(1, 2);
  res.camera.dist = {D.at<double>(0), D.at<double>(1), D.at<double>(2), D.at<double>(3)};
  if (estimate_k3) res.camera.dist.push_back(D.at<double>(4));
  for (std::size_t i = 0; i < views.size(); ++i) {
    views[i].rvec = cv::Vec3d(rvecs[i]);
    views[i].tvec = cv::Vec3d(tvecs[i]);
    views[i].has_pose = true;
  }
  if (std_intr.total() >= 8) {
    const auto s = [&](int i) { return std_intr.at<double>(i); };
    res.std_devs = {{"fx", s(0)}, {"fy", s(1)}, {"cx", s(2)}, {"cy", s(3)},
                    {"k1", s(4)}, {"k2", s(5)}, {"p1", s(6)}, {"p2", s(7)}};
    if (estimate_k3 && std_intr.total() >= 9) res.std_devs["k3"] = s(8);
  }
  res.ok = true;
  return res;
}

SolveResult solve_equi(cv::Size size, std::vector<View>& views) {
  SolveResult res;
  std::vector<int> index;
  for (std::size_t i = 0; i < views.size(); ++i) {
    bool finite = views[i].image_points.size() >= 6;
    for (const auto& q : views[i].image_points) finite = finite && std::isfinite(q.x) && std::isfinite(q.y);
    if (finite) index.push_back(static_cast<int>(i));
    else res.dropped_views.push_back(static_cast<int>(i));
  }
  cv::Matx33d K;
  cv::Vec4d D;
  std::vector<cv::Vec3d> rvecs, tvecs;
  int flags = cv::fisheye::CALIB_RECOMPUTE_EXTRINSIC | cv::fisheye::CALIB_CHECK_COND | cv::fisheye::CALIB_FIX_SKEW;
  // Returns an empty string on success, else OpenCV's message. K, D and poses change only on
  // success (they are the starting guess when CALIB_USE_INTRINSIC_GUESS is set).
  auto calibrate = [&](const std::vector<int>& idx) -> std::string {
    std::vector<std::vector<cv::Point3d>> obj;
    std::vector<std::vector<cv::Point2d>> img;
    for (int i : idx) {
      std::vector<cv::Point3d> o;
      std::vector<cv::Point2d> p;
      for (const auto& q : views[static_cast<std::size_t>(i)].object_points) o.emplace_back(q.x, q.y, q.z);
      for (const auto& q : views[static_cast<std::size_t>(i)].image_points) p.emplace_back(q.x, q.y);
      obj.push_back(std::move(o));
      img.push_back(std::move(p));
    }
    cv::Matx33d K_try = K;
    cv::Vec4d D_try = D;
    std::vector<cv::Vec3d> r_try, t_try;
    try {
      cv::fisheye::calibrate(obj, img, size, K_try, D_try, r_try, t_try, flags,
                             cv::TermCriteria(cv::TermCriteria::COUNT + cv::TermCriteria::EPS, 100, 1e-10));
    } catch (const cv::Exception& e) {
      return e.what();
    }
    K = K_try, D = D_try, rvecs = std::move(r_try), tvecs = std::move(t_try);
    return {};
  };
  // Direct solve; drops views OpenCV reports as ill-conditioned. Returns OpenCV's last error.
  auto direct = [&](std::vector<int>& idx, std::vector<int>& dropped) -> std::string {
    const std::regex bad_view(R"(input array (\d+))");
    for (int attempt = 0;; ++attempt) {
      if (idx.size() < 4 || attempt >= 50) return "fisheye calibration rejected too many views as ill-conditioned";
      const std::string err = calibrate(idx);
      if (err.empty()) return {};
      std::smatch m;
      if (!std::regex_search(err, m, bad_view)) return err;  // e.g. a failed extrinsic initialisation
      const auto parsed = parse_int64(m[1].str());  // OpenCV's text, so not assumed to fit
      if (!parsed || *parsed < 0) return err;
      const auto k = static_cast<std::size_t>(*parsed);
      if (k >= idx.size()) return err;
      dropped.push_back(idx[k]);
      idx.erase(idx.begin() + static_cast<std::ptrdiff_t>(k));
    }
  };
  std::vector<int> direct_index = index, direct_dropped;
  const std::string err = direct(direct_index, direct_dropped);
  if (err.empty()) {
    index = std::move(direct_index);
    res.dropped_views.insert(res.dropped_views.end(), direct_dropped.begin(), direct_dropped.end());
  } else {
    // OpenCV initialises with f = max(w, h) / pi; in a very wide field of view outer corners then map
    // beyond 90 deg and its extrinsic initialisation fails. Solve first on views whose corners stay
    // within ~75 deg under that guess, then on all views starting from that result.
    const double f0 = std::max(size.width, size.height) / M_PI;
    const double cx0 = size.width / 2.0 - 0.5, cy0 = size.height / 2.0 - 0.5;
    std::vector<int> central, central_dropped;
    for (int i : index) {
      double worst = 0;
      for (const auto& q : views[static_cast<std::size_t>(i)].image_points) {
        worst = std::max(worst, std::hypot(q.x - cx0, q.y - cy0) / f0);
      }
      if (worst < 1.3) central.push_back(i);
    }
    if (central.size() < 6 || !direct(central, central_dropped).empty()) {
      res.message = "fisheye::calibrate failed: " + err;
      return res;
    }
    flags |= cv::fisheye::CALIB_USE_INTRINSIC_GUESS;
    std::vector<int> all = index, all_dropped;
    if (direct(all, all_dropped).empty()) {
      index = std::move(all);
      res.dropped_views.insert(res.dropped_views.end(), all_dropped.begin(), all_dropped.end());
    } else {  // keep the central-view solution (K, D, poses unchanged by the failed calls)
      for (int i : index) {
        if (std::find(central.begin(), central.end(), i) == central.end()) res.dropped_views.push_back(i);
      }
      index = std::move(central);
    }
  }
  {
    res.camera.model = "pinhole-equi";
    res.camera.width = size.width;
    res.camera.height = size.height;
    res.camera.fx = K(0, 0);
    res.camera.fy = K(1, 1);
    res.camera.cx = K(0, 2);
    res.camera.cy = K(1, 2);
    res.camera.dist = {D[0], D[1], D[2], D[3]};
    for (auto& v : views) v.has_pose = false;
    for (std::size_t j = 0; j < index.size(); ++j) {
      auto& v = views[static_cast<std::size_t>(index[j])];
      v.rvec = rvecs[j];
      v.tvec = tvecs[j];
      v.has_pose = true;
    }
    res.ok = true;
    return res;
  }
}

}  // namespace

SolveResult solve(const std::string& model, cv::Size size, std::vector<View>& views, bool estimate_k3, Effort effort) {
  SolveResult res = model == "pinhole-equi" ? solve_equi(size, views) : solve_radtan(size, views, estimate_k3, effort);
  if (!res.ok) return res;
  const auto finite = [](double x) { return std::isfinite(x); };
  const auto& c = res.camera;
  if (!finite(c.fx) || !finite(c.fy) || !finite(c.cx) || !finite(c.cy) ||
      !std::all_of(c.dist.begin(), c.dist.end(), finite) || c.fx <= 0 || c.fy <= 0) {
    res.ok = false;
    res.message = "solver returned non-finite or non-positive intrinsics";
    return res;
  }
  res.rms = rms_error(res.camera, views, &res.per_view_rms);
  return res;
}

}  // namespace mscal::algorithms::camera_intrinsics
