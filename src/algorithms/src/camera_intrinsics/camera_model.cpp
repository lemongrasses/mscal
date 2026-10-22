#include <algorithm>
#include <cmath>
#include <regex>

#include <opencv2/calib3d.hpp>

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

std::vector<cv::Point2f> project(const CameraModel& cam, const std::vector<cv::Point3f>& obj,
                                 const cv::Vec3d& rvec, const cv::Vec3d& tvec) {
  std::vector<cv::Point2f> out;
  if (obj.empty()) return out;
  if (cam.is_fisheye()) {
    const cv::Vec4d D(cam.dist[0], cam.dist[1], cam.dist[2], cam.dist[3]);
    cv::fisheye::projectPoints(obj, out, rvec, tvec, cam.K(), D);
  } else {
    const std::vector<double> D = cam.opencv_radtan();
    cv::projectPoints(obj, rvec, tvec, cam.K(), D, out);
  }
  return out;
}

bool solve_pose(const CameraModel& cam, View& v) {
  if (v.object_points.size() < 4) return false;
  bool ok = false;
  try {
    if (cam.is_fisheye()) {
      const cv::Vec4d D(cam.dist[0], cam.dist[1], cam.dist[2], cam.dist[3]);
      std::vector<cv::Point2f> und;
      cv::fisheye::undistortPoints(v.image_points, und, cam.K(), D);
      ok = cv::solvePnP(v.object_points, und, cv::Matx33d::eye(), cv::noArray(), v.rvec, v.tvec,
                        false, cv::SOLVEPNP_IPPE);
      if (ok) {
        ok = cv::solvePnP(v.object_points, und, cv::Matx33d::eye(), cv::noArray(), v.rvec, v.tvec,
                          true, cv::SOLVEPNP_ITERATIVE);
      }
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
  constexpr int kCols = 8, kRows = 6;
  bool cell[kRows][kCols] = {};
  for (const auto& v : views) {
    for (const auto& p : v.image_points) {
      const int c = std::clamp(static_cast<int>(p.x / static_cast<float>(size.width) * kCols), 0, kCols - 1);
      const int r = std::clamp(static_cast<int>(p.y / static_cast<float>(size.height) * kRows), 0, kRows - 1);
      cell[r][c] = true;
    }
  }
  int hit = 0;
  for (auto& row : cell) {
    for (bool b : row) hit += b ? 1 : 0;
  }
  return static_cast<double>(hit) / (kCols * kRows);
}

namespace {

SolveResult solve_radtan(cv::Size size, std::vector<View>& views, bool estimate_k3) {
  SolveResult res;
  std::vector<std::vector<cv::Point3f>> obj;
  std::vector<std::vector<cv::Point2f>> img;
  for (const auto& v : views) {
    obj.push_back(v.object_points);
    img.push_back(v.image_points);
  }
  cv::Mat K, D, std_intr, std_extr, per_view;
  std::vector<cv::Mat> rvecs, tvecs;
  try {
    cv::calibrateCamera(obj, img, size, K, D, rvecs, tvecs, std_intr, std_extr, per_view,
                        estimate_k3 ? 0 : cv::CALIB_FIX_K3,
                        cv::TermCriteria(cv::TermCriteria::COUNT + cv::TermCriteria::EPS, 100, 1e-9));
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
  std::vector<int> index(views.size());
  for (std::size_t i = 0; i < views.size(); ++i) index[i] = static_cast<int>(i);
  const std::regex bad_view(R"(input array (\d+))");
  for (int attempt = 0; attempt < 50; ++attempt) {
    std::vector<std::vector<cv::Point3d>> obj;
    std::vector<std::vector<cv::Point2d>> img;
    for (int i : index) {
      std::vector<cv::Point3d> o;
      std::vector<cv::Point2d> p;
      for (const auto& q : views[static_cast<std::size_t>(i)].object_points) o.emplace_back(q.x, q.y, q.z);
      for (const auto& q : views[static_cast<std::size_t>(i)].image_points) p.emplace_back(q.x, q.y);
      obj.push_back(std::move(o));
      img.push_back(std::move(p));
    }
    if (obj.size() < 4) {
      res.message = "fisheye calibration rejected too many views as ill-conditioned";
      return res;
    }
    cv::Matx33d K;
    cv::Vec4d D;
    std::vector<cv::Vec3d> rvecs, tvecs;
    try {
      cv::fisheye::calibrate(obj, img, size, K, D, rvecs, tvecs,
                             cv::fisheye::CALIB_RECOMPUTE_EXTRINSIC | cv::fisheye::CALIB_CHECK_COND |
                                 cv::fisheye::CALIB_FIX_SKEW,
                             cv::TermCriteria(cv::TermCriteria::COUNT + cv::TermCriteria::EPS, 100, 1e-10));
    } catch (const cv::Exception& e) {
      std::smatch m;
      const std::string what = e.what();
      if (std::regex_search(what, m, bad_view)) {
        const auto k = static_cast<std::size_t>(std::stoi(m[1].str()));
        if (k < index.size()) {
          res.dropped_views.push_back(index[k]);
          index.erase(index.begin() + static_cast<std::ptrdiff_t>(k));
          continue;
        }
      }
      res.message = "fisheye::calibrate failed: " + what;
      return res;
    }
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
  res.message = "fisheye calibration did not settle after dropping ill-conditioned views";
  return res;
}

}  // namespace

SolveResult solve(const std::string& model, cv::Size size, std::vector<View>& views, bool estimate_k3) {
  SolveResult res = model == "pinhole-equi" ? solve_equi(size, views) : solve_radtan(size, views, estimate_k3);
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
