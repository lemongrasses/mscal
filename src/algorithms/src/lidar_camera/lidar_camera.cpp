// lidar_camera.target_planes: LiDAR-camera extrinsic from calibration boards seen by both sensors.
// Board planes come from the camera (PnP with the Active intrinsics), LiDAR planes from
// region-growing segmentation; boards are associated with segments under a coarse prior,
// aligned in closed form and refined point-to-plane. Static scenes (all scans merged).

#include "lidar_camera.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <map>
#include <sstream>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "area_of_use.hpp"
#include "camera_intrinsics/camera_intrinsics.hpp"
#include "mscal/core/fs.hpp"
#include "mscal/data/pixel_format.hpp"
#include "planes.hpp"

namespace mscal::algorithms::lidar_camera {
namespace {

using model::CheckClass;
namespace ci = camera_intrinsics;

struct Settings {
  targets::TargetConfig target;
  Pose prior;
  double max_range_m = 30.0;
  double voxel_m = 0.03;
  double max_view_rms_px = 1.0;
  int max_detect_frames = 5;
  int max_scans = 0;
  int min_board_points = 30;
  bool fit_scale = true;
  bool equal_boards = true;            // board_weighting = equal
  bool rotation_from_normals = false;  // rotation_from = board_normals
  int threads = 0;
  double intrinsics_area_px = 0;  // declared area of use of the intrinsics [px]; 0 = none declared
};

Json mat_json(const cv::Matx33d& R) {
  return Json::array({Json::array({R(0, 0), R(0, 1), R(0, 2)}), Json::array({R(1, 0), R(1, 1), R(1, 2)}),
                      Json::array({R(2, 0), R(2, 1), R(2, 2)})});
}

// Camera right-down-forward from LiDAR forward-left-up (KITTI, most automotive LiDARs).
Json default_prior() {
  return {{"rotation", {{0, -1, 0}, {0, 0, -1}, {1, 0, 0}}}, {"translation", {0, 0, 0}}};
}

Result<Settings> parse(const Json& j) {
  Settings s;
  try {
    if (!j.contains("target") || j["target"].is_null()) return make_error("settings.invalid", "setting 'target' is required");
    auto t = targets::from_json(j["target"]);
    if (!t.ok()) return t.error();
    s.target = t.value();
    if (j.value("scene", std::string("static")) != "static") {
      return make_error("settings.invalid", "only scene = static is implemented (all scans merged, one camera frame)");
    }
    const Json prior = j.contains("initial_T_cam_lidar") ? j["initial_T_cam_lidar"] : default_prior();
    for (int r = 0; r < 3; ++r) {
      for (int c = 0; c < 3; ++c) s.prior.R(r, c) = prior.at("rotation").at(static_cast<std::size_t>(r)).at(static_cast<std::size_t>(c)).get<double>();
      s.prior.t[r] = prior.at("translation").at(static_cast<std::size_t>(r)).get<double>();
    }
    s.max_range_m = j.value("max_range_m", 30.0);
    s.voxel_m = j.value("voxel_m", 0.03);
    s.max_view_rms_px = j.value("max_view_rms_px", 1.0);
    s.max_detect_frames = j.value("max_detect_frames", 5);
    s.max_scans = j.value("max_scans", 0);
    s.min_board_points = j.value("min_board_points", 30);
    s.fit_scale = j.value("fit_scale", true);
    const std::string weighting = j.value("board_weighting", std::string("equal"));
    if (weighting != "equal" && weighting != "points") return make_error("settings.invalid", "board_weighting must be equal or points");
    s.equal_boards = weighting == "equal";
    const std::string rotation_from = j.value("rotation_from", std::string("point_to_plane"));
    if (rotation_from != "point_to_plane" && rotation_from != "board_normals") {
      return make_error("settings.invalid", "rotation_from must be point_to_plane or board_normals");
    }
    s.rotation_from_normals = rotation_from == "board_normals";
    s.threads = j.value("threads", 0);
    s.intrinsics_area_px = j.value("intrinsics_area_px", 0.0);
  } catch (const std::exception& e) {
    return make_error("settings.invalid", e.what());
  }
  const cv::Matx33d should_be_identity = s.prior.R.t() * s.prior.R;
  if (cv::norm(should_be_identity - cv::Matx33d::eye()) > 1e-3 || cv::determinant(s.prior.R) < 0) {
    return make_error("settings.invalid", "initial_T_cam_lidar.rotation must be a rotation matrix");
  }
  if (!(s.voxel_m > 0 && s.voxel_m < 0.5)) return make_error("settings.invalid", "voxel_m must be in (0, 0.5)");
  if (!(s.intrinsics_area_px >= 0)) return make_error("settings.invalid", "intrinsics_area_px must be >= 0");
  return s;
}

struct Board {
  int id = 0;
  Plane plane;          // camera frame
  cv::Vec3d centre;     // camera frame
  cv::Matx33d R;        // board -> camera (PnP)
  cv::Vec3d t;
  cv::Vec2d lo, hi;     // extent of the detected inner corners in board coordinates
  double pnp_rms = 0;
  double normal_sigma_deg = 0;  // camera normal uncertainty from PnP at the observed corner noise
  std::size_t corners = 0;
};

// Standard deviation [deg] of a PnP board normal: covariance sigma_px^2 (J^T J)^-1 of the pose
// (numeric Jacobian of the projected corners), propagated to n = R e_z; worst direction.
double pnp_normal_sigma_deg(const ci::CameraModel& cam, const ci::View& v, double sigma_px) {
  const auto pose_vec = [&](const cv::Vec6d& x) {
    const auto p = ci::project(cam, v.object_points, cv::Vec3d(x[0], x[1], x[2]), cv::Vec3d(x[3], x[4], x[5]));
    std::vector<double> out;
    for (const auto& q : p) out.push_back(q.x), out.push_back(q.y);
    return out;
  };
  const cv::Vec6d x0(v.rvec[0], v.rvec[1], v.rvec[2], v.tvec[0], v.tvec[1], v.tvec[2]);
  const auto f0 = pose_vec(x0);
  cv::Mat J(static_cast<int>(f0.size()), 6, CV_64F);
  for (int k = 0; k < 6; ++k) {
    cv::Vec6d xp = x0, xm = x0;
    const double h = k < 3 ? 1e-6 : 1e-6 * std::max(1.0, cv::norm(v.tvec));
    xp[k] += h, xm[k] -= h;
    const auto fp = pose_vec(xp), fm = pose_vec(xm);
    for (std::size_t i = 0; i < f0.size(); ++i) J.at<double>(static_cast<int>(i), k) = (fp[i] - fm[i]) / (2 * h);
  }
  cv::Mat cov;
  if (cv::invert(J.t() * J, cov, cv::DECOMP_CHOLESKY) == 0.0) return 90.0;
  cov *= sigma_px * sigma_px;
  // d n / d rvec, numerically.
  const auto normal = [](const cv::Vec3d& r) {
    cv::Matx33d R;
    cv::Rodrigues(r, R);
    return cv::Vec3d(R(0, 2), R(1, 2), R(2, 2));
  };
  cv::Matx33d A;
  for (int k = 0; k < 3; ++k) {
    cv::Vec3d rp = v.rvec, rm = v.rvec;
    rp[k] += 1e-6, rm[k] -= 1e-6;
    const cv::Vec3d d = (normal(rp) - normal(rm)) / 2e-6;
    for (int r = 0; r < 3; ++r) A(r, k) = d[r];
  }
  cv::Matx33d cr;
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) cr(r, c) = cov.at<double>(r, c);
  }
  cv::Mat w;
  cv::eigen(cv::Mat(A * cr * A.t()), w);
  return std::sqrt(std::max(w.at<double>(0), 0.0)) * 180.0 / CV_PI;
}

// Largest normalised image radius (x/z, y/z) inside the image: points beyond it are outside the
// field of view, where a radtan polynomial can fold them back into the image.
double max_normalised_radius(const ci::CameraModel& cam) {
  std::vector<cv::Point2f> corners = {{0, 0}, {static_cast<float>(cam.width - 1), 0}, {0, static_cast<float>(cam.height - 1)},
                                      {static_cast<float>(cam.width - 1), static_cast<float>(cam.height - 1)}};
  std::vector<cv::Point2f> und;
  if (cam.is_fisheye()) {
    cv::fisheye::undistortPoints(corners, und, cam.K(), cv::Vec4d(cam.dist[0], cam.dist[1], cam.dist[2], cam.dist[3]));
  } else {
    cv::undistortPoints(corners, und, cam.K(), cam.opencv_radtan());
  }
  double r = 0;
  for (const auto& p : und) r = std::max(r, static_cast<double>(cv::norm(p)));
  return r * 1.05;
}

// LiDAR points (LiDAR frame) on each board: near its camera plane (distance scaled by `scale`)
// and, projected orthogonally onto the plane, inside the board's inner-corner rectangle scaled by
// `extent` about its centre. Selecting in board coordinates (not by the image hull) keeps the
// choice independent of each point's offset from the plane, so the selection does not tilt it.
std::vector<PlaneGroup> board_points(const std::vector<Board>& boards, const std::vector<cv::Vec3d>& lidar, const Pose& pose,
                                     double gate, double scale = 1.0, double extent = 1.0) {
  std::vector<PlaneGroup> groups(boards.size());
  std::vector<cv::Vec2d> mid(boards.size()), half(boards.size());
  for (std::size_t b = 0; b < boards.size(); ++b) {
    groups[b].cam_plane = boards[b].plane;
    mid[b] = 0.5 * (boards[b].lo + boards[b].hi);
    half[b] = 0.5 * extent * (boards[b].hi - boards[b].lo);
  }
  for (const auto& l : lidar) {
    const cv::Vec3d p = pose.R * l + pose.t;
    for (std::size_t b = 0; b < boards.size(); ++b) {
      if (std::abs(boards[b].plane.n.dot(p) + scale * boards[b].plane.d) > gate) continue;
      const cv::Vec3d q = boards[b].R.t() * (p - boards[b].t);
      if (std::abs(q[0] - mid[b][0]) > half[b][0] || std::abs(q[1] - mid[b][1]) > half[b][1]) continue;
      groups[b].lidar_points.push_back(l);
    }
  }
  return groups;
}

// Equal boards: per-point weight mean(points) / points, so each board counts the same and the
// mean weight per point stays 1.
void set_weights(std::vector<PlaneGroup>& groups, bool equal_boards) {
  double total = 0;
  for (const auto& g : groups) total += static_cast<double>(g.lidar_points.size());
  const double mean = groups.empty() ? 1.0 : total / static_cast<double>(groups.size());
  for (auto& g : groups) {
    g.weight = equal_boards && !g.lidar_points.empty() ? mean / static_cast<double>(g.lidar_points.size()) : 1.0;
  }
}

std::vector<cv::Vec3d> normals_of(const std::vector<PlaneGroup>& groups) {
  std::vector<cv::Vec3d> out;
  for (const auto& g : groups) out.push_back(g.cam_plane.n);
  return out;
}

void draw_overlay(const fs::path& p, const cv::Mat& gray, const ci::CameraModel& cam, const std::vector<cv::Vec3d>& lidar,
                  const std::vector<PlaneGroup>& groups, const Pose& pose, double r_max) {
  cv::Mat img;
  cv::cvtColor(gray, img, cv::COLOR_GRAY2BGR);
  const auto draw = [&](const std::vector<cv::Vec3d>& pts, bool board) {
    std::vector<cv::Point3f> pc;
    std::vector<double> depth;
    for (const auto& q : pts) {
      const cv::Vec3d c = pose.R * q + pose.t;
      if (c[2] < 0.3 || std::hypot(c[0] / c[2], c[1] / c[2]) > r_max) continue;
      pc.emplace_back(static_cast<float>(c[0]), static_cast<float>(c[1]), static_cast<float>(c[2]));
      depth.push_back(c[2]);
    }
    const auto uv = ci::project(cam, pc, cv::Vec3d(0, 0, 0), cv::Vec3d(0, 0, 0));
    for (std::size_t k = 0; k < uv.size(); ++k) {
      const cv::Point q(static_cast<int>(std::lround(uv[k].x)), static_cast<int>(std::lround(uv[k].y)));
      if (q.x < 0 || q.y < 0 || q.x >= img.cols || q.y >= img.rows) continue;
      if (board) {
        cv::circle(img, q, 1, cv::Scalar(0, 0, 255), -1);
      } else {
        const double h = std::clamp(depth[k] / 15.0, 0.0, 1.0);  // near: blue -> far: green
        img.at<cv::Vec3b>(q) = cv::Vec3b(static_cast<uchar>(255 * (1 - h)), static_cast<uchar>(255 * h), 0);
      }
    }
  };
  draw(lidar, false);
  for (const auto& g : groups) draw(g.lidar_points, true);
  cv::imwrite(p.string(), img);
}

class PlaneAlgorithm final : public Algorithm {
 public:
  PlaneAlgorithm() : info_(make_info()) {}
  const AlgorithmInfo& info() const override { return info_; }
  Status check_settings(const Json& j) const override {
    auto s = parse(j);
    if (!s.ok()) return s.error();
    return ok_status();
  }

  RunOutput run(const RunContext& ctx) override {
    RunOutput out;
    auto sr = parse(ctx.run.settings);
    if (!sr.ok()) return fail(out, sr.error().to_string());
    const Settings s = sr.value();
    if (ctx.run.sensors.size() != 2) return fail(out, "task needs a camera and a LiDAR sensor");
    const model::InputBinding* in = nullptr;
    for (const auto& b : ctx.run.inputs) {
      if (b.name == "intrinsics") in = &b;
    }
    if (!in) return fail(out, "no camera intrinsics input bound");
    auto cam_r = ci::CameraModel::from_json(in->values);
    if (!cam_r.ok()) return fail(out, cam_r.error().to_string());
    const ci::CameraModel cam = cam_r.value();

    const ResolvedDataset* cam_ds = nullptr;
    const ResolvedDataset* lidar_ds = nullptr;
    std::string cam_stream, lidar_stream;
    for (const auto& d : ctx.datasets) {
      for (const auto& b : d.record.streams) {
        if (!cam_ds && b.sensor_id == ctx.run.sensors[0] && b.kind == "images") cam_ds = &d, cam_stream = b.stream;
        if (!lidar_ds && b.sensor_id == ctx.run.sensors[1] && b.kind == "lidar") lidar_ds = &d, lidar_stream = b.stream;
      }
    }
    if (!cam_ds || !lidar_ds) return fail(out, "dataset streams must be bound to both the camera and the LiDAR");
    auto cam_reader = data::open_reader(cam_ds->record.reader, cam_ds->path);
    if (!cam_reader.ok()) return fail(out, cam_reader.error().to_string());
    auto frames_r = cam_reader.value()->image_frames(cam_stream);
    if (!frames_r.ok()) return fail(out, frames_r.error().to_string());
    const auto& frames = frames_r.value();
    auto lidar_reader = data::open_reader(lidar_ds->record.reader, lidar_ds->path);
    if (!lidar_reader.ok()) return fail(out, lidar_reader.error().to_string());
    auto scans_r = lidar_reader.value()->cloud_frames(lidar_stream);
    if (!scans_r.ok()) return fail(out, scans_r.error().to_string());
    const auto& scans = scans_r.value();
    if (frames.empty() || scans.empty()) return fail(out, "camera or LiDAR stream is empty");

    // ---- camera: boards in the frame showing the most of them (static scene)
    Json probe;
    auto resolved = ci::resolve_target(s.target, frames, ctx.cancel, ctx.progress, &probe);
    if (!resolved.ok()) return fail(out, resolved.error().to_string());
    const auto target = resolved.value();
    const auto picked = ci::spread(frames.size(), static_cast<std::size_t>(std::max(0, s.max_detect_frames)));
    auto batch = ci::detect_frames(frames, picked, target, s.threads, ctx.cancel, ctx.progress);
    if (!batch.ok()) return fail(out, batch.error().to_string());
    if (ctx.cancel.requested()) return cancelled(out, "cancelled during target detection");
    if (batch.value().image_size != cv::Size(cam.width, cam.height)) {
      return fail(out, "image size differs from the Active intrinsics resolution");
    }
    std::size_t best = 0, best_boards = 0;
    for (std::size_t k = 0; k < picked.size(); ++k) {
      std::map<int, int> per_board;
      for (int id : batch.value().detections[k].ids) ++per_board[targets::board_of(target, id)];
      if (per_board.size() > best_boards) best_boards = per_board.size(), best = k;
    }
    const auto& det = batch.value().detections[best];
    const auto& frame = frames[picked[best]];
    std::map<int, std::vector<std::size_t>> by_board;
    for (std::size_t i = 0; i < det.ids.size(); ++i) by_board[targets::board_of(target, det.ids[i])].push_back(i);
    std::vector<Board> boards;
    std::size_t boards_rejected = 0, boards_no_pose = 0;
    // Area of use of the intrinsics (benchmark_plan.md addendum 5, as camera-IMU, addendum 3): corners farther
    // than the area from the principal point are left out before the board is posed; a board with fewer than 12
    // corners left is not posed. Boards are also posed with every corner, for the count only.
    const area::AreaOfUse aou = area::area_of_use(*in, cam.cx, cam.cy, s.intrinsics_area_px);
    const bool restrict = aou.source != "none";
    std::size_t corners_detected = 0, corners_used = 0, corners_outside = 0, boards_excluded = 0, posed_without = 0, boards_considered = 0;
    double max_used = 0;
    auto make_view = [&](const std::vector<std::size_t>& idx, bool within) {
      ci::View v;
      for (std::size_t i : idx) {
        const auto& ip = det.image_points[i];
        if (within && restrict && std::hypot(ip[0] - aou.cx, ip[1] - aou.cy) > aou.radius_px) continue;
        v.ids.push_back(det.ids[i]);
        v.image_points.emplace_back(static_cast<float>(ip[0]), static_cast<float>(ip[1]));
        const auto o = targets::object_point(target, det.ids[i]);
        v.object_points.emplace_back(static_cast<float>(o[0]), static_cast<float>(o[1]), static_cast<float>(o[2]));
      }
      return v;
    };
    auto posed = [&](ci::View& v) { return v.ids.size() >= 12 && ci::solve_pose(cam, v) && ci::rms_error(cam, {v}, nullptr) <= s.max_view_rms_px; };
    for (const auto& [id, idx] : by_board) {
      if (idx.size() < 12) continue;
      ++boards_considered;
      corners_detected += idx.size();
      if (restrict) {
        ci::View all = make_view(idx, false);
        if (posed(all)) ++posed_without;
      }
      ci::View v = make_view(idx, true);
      corners_outside += idx.size() - v.ids.size();
      if (v.ids.size() < 12) {
        ++boards_excluded;
        continue;
      }
      if (!ci::solve_pose(cam, v)) {
        ++boards_no_pose;
        continue;
      }
      const double rms = ci::rms_error(cam, {v}, nullptr);
      if (!(rms <= s.max_view_rms_px)) {
        ++boards_rejected;
        continue;
      }
      corners_used += v.ids.size();
      for (const auto& p : v.image_points) max_used = std::max(max_used, static_cast<double>(std::hypot(p.x - aou.cx, p.y - aou.cy)));
      cv::Matx33d R;
      cv::Rodrigues(v.rvec, R);
      Board b;
      b.id = id;
      const cv::Vec3d n(R(0, 2), R(1, 2), R(2, 2));
      b.plane = oriented(n, -n.dot(v.tvec));
      // Board extent and centre from every detected corner (board geometry, independent of the intrinsics' area of
      // use, which only decides the corners the pose is solved from): the LiDAR point selection and the board outline
      // use the whole detected board.
      cv::Vec3d mean(0, 0, 0);
      b.lo = {1e9, 1e9}, b.hi = {-1e9, -1e9};
      for (std::size_t i : idx) {
        const auto o = targets::object_point(target, det.ids[i]);
        mean += cv::Vec3d(o[0], o[1], o[2]) / static_cast<double>(idx.size());
        b.lo = {std::min(b.lo[0], static_cast<double>(o[0])), std::min(b.lo[1], static_cast<double>(o[1]))};
        b.hi = {std::max(b.hi[0], static_cast<double>(o[0])), std::max(b.hi[1], static_cast<double>(o[1]))};
      }
      b.centre = R * mean + v.tvec;
      b.R = R;
      b.t = v.tvec;
      b.normal_sigma_deg = pnp_normal_sigma_deg(cam, v, std::max(rms, 0.1));
      b.pnp_rms = rms;
      b.corners = idx.size();
      boards.push_back(std::move(b));
    }
    out.diagnostics["camera_frame"] = picked[best];
    if (!probe.is_null()) out.diagnostics["aprilgrid_border_probe"] = probe;
    if (const Json print = targets::print_record(target); !print.is_null()) out.diagnostics[targets::kPrintKey] = print;
    out.diagnostics["boards_detected"] = by_board.size();
    out.diagnostics["boards_rejected_reprojection"] = boards_rejected;
    if (!restrict) posed_without = boards.size();
    out.diagnostics[area::kAreaKey] = {
        {"source", aou.source},
        {"radius_px", aou.radius_px},
        {"principal_point", {aou.cx, aou.cy}},
        {"declared_px", s.intrinsics_area_px},
        {"validated_px", in->area_of_use.is_object() ? in->area_of_use.value("radius_px", 0.0) : 0.0},
        {"corners_detected", corners_detected},
        {"corners_used", corners_used},
        {"corners_excluded", corners_outside},
        {"max_corner_radius_used_px", max_used},
        {"unit", "boards"},
        {"views_detected", boards_considered},  // boards with >= 12 corners detected
        {"views_excluded", boards_excluded},
        {"views_posed", boards.size()},
        {"views_posed_without_area", posed_without}};
    const std::string no_pose = ci::no_pose_note(boards_no_pose, "board", "boards");
    if (boards.size() < 3) {
      return fail(out, "only " + std::to_string(boards.size()) + " boards posed in the camera (need >= 3)" + area::area_note(out.diagnostics) + no_pose);
    }

    // ---- LiDAR: merged scans -> voxels -> plane segments
    ctx.progress({"lidar", "reading " + std::to_string(scans.size()) + " LiDAR scans", -1});
    std::vector<cv::Vec3d> raw;
    const auto use = ci::spread(scans.size(), static_cast<std::size_t>(std::max(0, s.max_scans)));
    for (std::size_t k : use) {
      if (ctx.cancel.requested()) return cancelled(out, "cancelled while reading scans");
      auto c = data::read_cloud(scans[k].path);
      if (!c.ok()) return fail(out, c.error().to_string());
      for (const auto& p : c.value().points) {
        const cv::Vec3d q(p[0], p[1], p[2]);
        const double r = cv::norm(q);
        if (!std::isfinite(r) || r < 0.5 || r > s.max_range_m) continue;
        if ((s.prior.R * q + s.prior.t)[2] < 0.1) continue;  // behind the camera even under the prior
        raw.push_back(q);
      }
    }
    // Voxels for segmentation and association only: averaging noisy points per voxel biases local
    // plane normals (voxel boundaries cut the noise asymmetrically on tilted planes, several degrees
    // over a board-sized patch in the synthetic test). Board points come from raw points, strided.
    const auto lidar = voxel_downsample(raw, s.voxel_m);
    constexpr std::size_t kMaxFine = 1500000;
    std::vector<cv::Vec3d> fine;
    const std::size_t stride = raw.size() / kMaxFine + 1;
    fine.reserve(raw.size() / stride + 1);
    for (std::size_t i = 0; i < raw.size(); i += stride) fine.push_back(raw[i]);
    out.diagnostics["scans_merged"] = use.size();
    out.diagnostics["lidar_points"] = raw.size();
    out.diagnostics["lidar_points_used"] = fine.size();
    out.diagnostics["lidar_voxels"] = lidar.size();
    raw.clear();
    raw.shrink_to_fit();
    ctx.progress({"segment", "segmenting LiDAR planes", -1});
    SegmentParams sp;
    sp.radius = std::max(0.12, 4 * s.voxel_m);
    const auto segments = segment_planes(lidar, sp);
    out.diagnostics["lidar_segments"] = segments.size();
    if (ctx.cancel.requested()) return cancelled(out, "cancelled during segmentation");

    // ---- association under the prior, closed-form alignment with shrinking tolerances
    ctx.progress({"align", "associating boards with LiDAR planes", -1});
    Pose pose = s.prior;
    Json stages = Json::array();
    const double stage_tol[4][3] = {{15, 0.5, 1.0}, {8, 0.25, 0.6}, {4, 0.1, 0.4}, {3, 0.06, 0.3}};
    for (const auto& tol : stage_tol) {
      std::vector<std::pair<Plane, Plane>> pairs;
      for (const auto& b : boards) {
        const Plane bl = to_lidar(b.plane, pose.R, pose.t);
        const cv::Vec3d cl = pose.R.t() * (b.centre - pose.t);
        const Segment* chosen = nullptr;
        double chosen_score = 1e9;
        for (const auto& seg : segments) {
          const double ang = std::acos(std::clamp(bl.n.dot(seg.plane.n), -1.0, 1.0)) * 180.0 / CV_PI;
          const double dd = std::abs(bl.d - seg.plane.d);
          if (ang > tol[0] || dd > tol[1]) continue;
          double near = 1e9;
          for (const auto& p : seg.points) near = std::min(near, cv::norm(p - cl));
          if (near > tol[2]) continue;
          const double score = dd + 0.01 * ang;
          if (score < chosen_score) chosen_score = score, chosen = &seg;
        }
        if (chosen) pairs.push_back({b.plane, chosen->plane});
      }
      std::vector<cv::Vec3d> paired_normals;
      for (const auto& pr : pairs) paired_normals.push_back(pr.first.n);
      // Update only from enough non-degenerate pairs; strict late stages may keep only a few.
      const bool update = pairs.size() >= 3 && normal_diversity(paired_normals) >= 0.05;
      stages.push_back({{"angle_deg", tol[0]}, {"distance_m", tol[1]}, {"associated", pairs.size()}, {"updated", update}});
      if (update) pose = align_planes(pairs, pose.t, 0.05);
    }
    out.diagnostics["association_stages"] = stages;

    // ---- refinement on the LiDAR points of each board
    ctx.progress({"refine", "point-to-plane refinement", -1});
    const double r_max = max_normalised_radius(cam);
    std::vector<PlaneGroup> groups;
    std::vector<std::size_t> group_board;
    RefineResult rr;
    for (double gate : {0.10, 0.06, 0.05}) {
      const auto all = board_points(boards, fine, pose, gate);
      groups.clear();
      group_board.clear();
      for (std::size_t b = 0; b < all.size(); ++b) {
        if (static_cast<int>(all[b].lidar_points.size()) >= s.min_board_points) groups.push_back(all[b]), group_board.push_back(b);
      }
      if (groups.size() < 3) return fail(out, "only " + std::to_string(groups.size()) + " boards have LiDAR points (need >= 3)" + no_pose);
      set_weights(groups, s.equal_boards);
      rr = refine_point_to_plane(groups, pose);
      if (!rr.ok) return fail(out, "point-to-plane refinement is singular (board planes do not constrain all directions)" + no_pose);
      pose = rr.pose;
    }

    // ---- consistency: camera-vs-LiDAR distance scale (1 for a rigid transform). Points are
    // re-selected against the scaled planes from a wide gate, so a real scale error is not gated away.
    double scale = 1.0;
    Pose scaled_pose = pose;
    bool scale_ok = true;
    for (double gate : {0.15, 0.10, 0.06}) {
      std::vector<PlaneGroup> sg;
      for (auto& g : board_points(boards, fine, scaled_pose, gate, scale)) {
        if (static_cast<int>(g.lidar_points.size()) >= s.min_board_points) sg.push_back(std::move(g));
      }
      set_weights(sg, s.equal_boards);
      const auto fit = sg.size() >= 3 ? refine_point_to_plane(sg, scaled_pose, 50, true) : RefineResult{};
      if (!fit.ok) {
        scale_ok = false;
        break;
      }
      scale = fit.scale, scaled_pose = fit.pose;
    }
    if (scale_ok) {  // absent when the fit failed (NaN is not JSON)
      out.diagnostics["distance_scale"] = scale;
      out.diagnostics["T_cam_lidar_free_scale"] = {{"rotation", mat_json(scaled_pose.R)},
                                                   {"translation", {scaled_pose.t[0], scaled_pose.t[1], scaled_pose.t[2]}}};
    }
    // Free-scale model: the extrinsic and every statistic below come from the fit with the scale.
    double model_scale = 1.0;
    if (s.fit_scale) {
      if (!scale_ok) return fail(out, "the free-scale fit failed (fit_scale = true)");
      std::vector<PlaneGroup> sg;
      std::vector<std::size_t> sb;
      const auto all = board_points(boards, fine, scaled_pose, 0.05, scale);
      for (std::size_t b = 0; b < all.size(); ++b) {
        if (static_cast<int>(all[b].lidar_points.size()) >= s.min_board_points) sg.push_back(all[b]), sb.push_back(b);
      }
      set_weights(sg, s.equal_boards);
      const auto fit = sg.size() >= 3 ? refine_point_to_plane(sg, scaled_pose, 50, true) : RefineResult{};
      if (!fit.ok) return fail(out, "the free-scale fit failed (fit_scale = true)");
      groups = std::move(sg);
      group_board = std::move(sb);
      rr = fit;
      pose = fit.pose;
      model_scale = fit.scale;
    }

    // ---- rotation_from = board_normals: rotation from the boards' LiDAR normals, then t [and s]
    out.diagnostics["rotation_from"] = s.rotation_from_normals ? "board_normals" : "point_to_plane";
    if (s.rotation_from_normals) {
      ctx.progress({"refine", "rotation from board normals", -1});
      for (int pass = 0; pass < 3; ++pass) {  // the point selection follows the pose
        std::vector<PlaneGroup> ng;
        std::vector<std::size_t> nb;
        const auto all = board_points(boards, fine, pose, 0.05, model_scale);
        for (std::size_t b = 0; b < all.size(); ++b) {
          if (static_cast<int>(all[b].lidar_points.size()) >= s.min_board_points) ng.push_back(all[b]), nb.push_back(b);
        }
        if (ng.size() < 3) return fail(out, "only " + std::to_string(ng.size()) + " boards have LiDAR points (need >= 3)" + no_pose);
        set_weights(ng, s.equal_boards);
        const auto fit = solve_from_normals(ng, pose, static_cast<std::size_t>(s.min_board_points), s.fit_scale);
        if (!fit.ok) return fail(out, "the board-normal solve is singular (board planes do not constrain all directions)" + no_pose);
        groups = std::move(ng);
        group_board = std::move(nb);
        rr = fit;
        pose = fit.pose;
        if (s.fit_scale) model_scale = fit.scale;
      }
      if (s.fit_scale) out.diagnostics["distance_scale"] = model_scale;
    }

    // ---- camera (PnP) normal vs the normal of the board's own LiDAR points (trimmed fit). The
    // check uses the held-out angle (below); the in-sample angle is a diagnostic, since with
    // rotation_from = board_normals it is what the solve minimised. Uncertainties are diagnostics.
    std::vector<cv::Vec3d> lidar_normal(groups.size());
    std::vector<double> lidar_sigma(groups.size());
    std::vector<std::size_t> lidar_used(groups.size());
    for (std::size_t k = 0; k < groups.size(); ++k) {
      lidar_normal[k] = fit_plane_trimmed(groups[k].lidar_points, static_cast<std::size_t>(s.min_board_points), nullptr,
                                          &lidar_sigma[k], &lidar_used[k]).n;
    }
    const auto normal_angle_deg = [&](std::size_t k, const cv::Matx33d& R) {
      return std::acos(std::clamp(std::abs((R * lidar_normal[k]).dot(boards[group_board[k]].plane.n)), 0.0, 1.0)) * 180.0 / CV_PI;
    };
    const auto median = [](std::vector<double> v) {
      std::nth_element(v.begin(), v.begin() + static_cast<std::ptrdiff_t>(v.size() / 2), v.end());
      return v[v.size() / 2];
    };
    std::vector<double> angles;
    for (std::size_t k = 0; k < groups.size(); ++k) angles.push_back(normal_angle_deg(k, pose.R));
    if (!angles.empty()) out.diagnostics["normal_agreement_in_sample_median_deg"] = median(angles);

    // ---- consistency: leave one board out (only where the rest still constrains every direction)
    ctx.progress({"check", "leave-one-board-out", -1});
    Json lobo = Json::array();
    double lobo_max = 0;
    std::size_t lobo_evaluated = 0;
    std::vector<double> held_angle(groups.size(), std::nan(""));  // board normal angle, solved without the board
    for (std::size_t k = 0; k < groups.size(); ++k) {
      std::vector<PlaneGroup> rest;
      for (std::size_t j = 0; j < groups.size(); ++j) {
        if (j != k) rest.push_back(groups[j]);
      }
      set_weights(rest, s.equal_boards);
      if (normal_diversity(normals_of(rest)) < 0.05) {
        lobo.push_back({{"board", boards[group_board[k]].id}, {"evaluated", false}});
        continue;
      }
      const auto r = s.rotation_from_normals
                         ? solve_from_normals(rest, pose, static_cast<std::size_t>(s.min_board_points), s.fit_scale)
                         : refine_point_to_plane(rest, pose, 50, s.fit_scale, model_scale);
      if (!r.ok) {
        lobo.push_back({{"board", boards[group_board[k]].id}, {"evaluated", false}});
        continue;
      }
      const double held = point_to_plane_rms({groups[k]}, r.pose, r.scale);
      lobo_max = std::max(lobo_max, held);
      ++lobo_evaluated;
      held_angle[k] = normal_angle_deg(k, r.pose.R);
      lobo.push_back({{"board", boards[group_board[k]].id}, {"evaluated", true}, {"held_out_rms_m", held},
                      {"held_out_normal_angle_deg", held_angle[k]},
                      {"rotation_change_deg", rotation_angle_deg(r.pose.R, pose.R)},
                      {"translation_change_m", cv::norm(r.pose.t - pose.t)}});
    }
    Json normal_agreement = Json::array();
    std::vector<double> held_angles;
    for (std::size_t k = 0; k < groups.size(); ++k) {
      Json e = {{"board", boards[group_board[k]].id}, {"angle_deg", angles[k]}, {"lidar_normal_sigma_deg", lidar_sigma[k]},
                {"camera_normal_sigma_deg", boards[group_board[k]].normal_sigma_deg}, {"lidar_points", lidar_used[k]}};
      if (std::isfinite(held_angle[k])) {
        e["held_out_angle_deg"] = held_angle[k];
        held_angles.push_back(held_angle[k]);
      }
      normal_agreement.push_back(std::move(e));
    }
    out.diagnostics["normal_agreement"] = normal_agreement;
    out.diagnostics["normal_agreement_held_out_boards"] = held_angles.size();
    if (held_angles.size() >= 3) out.diagnostics["normal_agreement_held_out_median_deg"] = median(held_angles);

    // ---- result
    cv::Matx33d cov_r, cov_t;
    for (int r = 0; r < 3; ++r) {
      for (int c = 0; c < 3; ++c) cov_r(r, c) = rr.covariance(r, c), cov_t(r, c) = rr.covariance(r + 3, c + 3);
    }
    const auto max_std = [](const cv::Matx33d& m) {
      cv::Mat w;
      cv::eigen(cv::Mat(m), w);
      return std::sqrt(std::max(w.at<double>(0), 0.0));
    };
    cv::Vec3d rvec;
    cv::Rodrigues(pose.R, rvec);
    out.result = {{"T_cam_lidar", {{"rotation", mat_json(pose.R)}, {"translation", {pose.t[0], pose.t[1], pose.t[2]}},
                                   {"rotation_vector", {rvec[0], rvec[1], rvec[2]}}}},
                  {"scale_model", s.fit_scale ? "free_scale" : "rigid"},
                  {"distance_scale_applied", model_scale},
                  {"conventions", {{"T_cam_lidar", "p_cam = R * p_lidar + t (KITTI calib_velo_to_cam: velodyne -> camera)"}}}};
    Json per_board = Json::array();
    for (std::size_t k = 0; k < groups.size(); ++k) {
      const auto& b = boards[group_board[k]];
      per_board.push_back({{"board", b.id}, {"corners", b.corners}, {"pnp_rms_px", b.pnp_rms},
                           {"normal_cam", {b.plane.n[0], b.plane.n[1], b.plane.n[2]}}, {"distance_m", b.plane.d},
                           {"lidar_points", groups[k].lidar_points.size()},
                           {"rms_m", point_to_plane_rms({groups[k]}, pose, model_scale)}});
    }
    out.diagnostics["boards"] = per_board;
    out.diagnostics["boards_with_points"] = groups.size();
    out.diagnostics["residual_rms_m"] = rr.rms;
    out.diagnostics["residual_points"] = rr.points;
    out.diagnostics["normal_diversity"] = normal_diversity(normals_of(groups));
    out.diagnostics["rotation_std_deg"] = max_std(cov_r) * 180.0 / CV_PI;
    out.diagnostics["translation_std_m"] = max_std(cov_t);
    out.diagnostics["leave_one_board_out"] = lobo;
    out.diagnostics["lobo_evaluated"] = lobo_evaluated;
    out.diagnostics["lobo_max_rms_m"] = lobo_max;

    // ---- board outline (Advisory check): in-plane offset of free-standing boards' LiDAR extent
    // from their corner grid. Independent of plane distances; blind to a rotation/translation
    // trade-off that keeps the boards in place, which board depths spread too little cannot fix.
    Json outline = Json::array();
    std::vector<double> ox, oy, oz;
    for (const auto& b : boards) {
      const auto o = board_outline(b.R, b.t, b.lo, b.hi, b.plane, model_scale, fine, pose,
                                   static_cast<std::size_t>(s.min_board_points));
      if (!o.ok) continue;
      ox.push_back(o.offset[0]), oy.push_back(o.offset[1]), oz.push_back(o.offset[2]);
      outline.push_back({{"board", b.id}, {"offset_m", {o.offset[0], o.offset[1], o.offset[2]}}, {"points", o.points}});
    }
    out.diagnostics["board_outline"] = outline;
    out.diagnostics["board_outline_boards"] = ox.size();
    if (ox.size() >= 2) {
      const cv::Vec3d m(median(ox), median(oy), median(oz));
      out.diagnostics["board_outline_median_offset_m"] = {m[0], m[1], m[2]};
      out.diagnostics["board_outline_offset_m"] = cv::norm(m);
    }
    // ---- KI-2 translation sensitivity (Advisory information, algorithm 1.5). How strongly an
    // independent plane-distance error on each board is turned into translation by this layout's
    // geometry. Not a prediction of this result's translation error: KI-2 (2026-12-15) showed it
    // ranks layouts but gives no usable pass/fail line, so it is reported, never judged.
    // Defined for what KI-2 measured: point-to-plane, equal board weights, free scale.
    if (s.rotation_from_normals || !s.equal_boards || !s.fit_scale) {
      std::string why = "measured only for rotation_from = point_to_plane with board_weighting = equal and fit_scale = true; this run used ";
      why += s.rotation_from_normals ? "rotation_from = board_normals" : !s.equal_boards ? "board_weighting = points" : "fit_scale = false";
      out.diagnostics["translation_gain_not_computed"] = why;
    } else if (const auto gain = translation_gain(groups, pose.R); gain.ok) {
      out.diagnostics["translation_gain"] = gain.translation;
      out.diagnostics["translation_gain_dt_y"] = gain.dt_y;
      out.diagnostics["translation_gain_condition"] = gain.condition;
      out.diagnostics["translation_gain_boards"] = groups.size();
    } else {
      out.diagnostics["translation_gain_not_computed"] = "the layout's normal matrix is singular or the gain is not finite";
    }

    double depth_min = 1e9, depth_max = 0;
    for (std::size_t k = 0; k < groups.size(); ++k) {
      const double z = cv::norm(boards[group_board[k]].centre);
      depth_min = std::min(depth_min, z), depth_max = std::max(depth_max, z);
    }
    if (!groups.empty()) out.diagnostics["board_distance_range_m"] = {depth_min, depth_max};
    out.diagnostics["prior_to_result"] = {{"rotation_deg", rotation_angle_deg(s.prior.R, pose.R)},
                                          {"translation_m", cv::norm(s.prior.t - pose.t)}};
    out.selection = {{"camera_dataset", cam_ds->record.id}, {"camera_stream", cam_stream},
                     {"camera_image", fs::relative(frame.path, cam_ds->path).generic_string()},
                     {"lidar_dataset", lidar_ds->record.id}, {"lidar_stream", lidar_stream},
                     {"resolved_target", targets::to_json(target)}};

    // ---- artifacts
    const fs::path adir = ctx.run_dir / "artifacts";
    std::error_code ec;
    fs::create_directories(adir, ec);
    const cv::Mat gray = data::read_gray(frame.path);
    if (!gray.empty()) {
      draw_overlay(adir / "lidar_on_camera.png", gray, cam, lidar, groups, pose, r_max);
      out.artifacts.push_back({"artifacts/lidar_on_camera.png", "", 0, "LiDAR points projected with the result (red: board points)"});
    }
    std::ostringstream csv;
    csv << "board,lidar_points,rms_m,normal_x,normal_y,normal_z,distance_m\n";
    for (std::size_t k = 0; k < groups.size(); ++k) {
      const auto& b = boards[group_board[k]];
      csv << b.id << "," << groups[k].lidar_points.size() << "," << point_to_plane_rms({groups[k]}, pose, model_scale) << ","
          << b.plane.n[0] << "," << b.plane.n[1] << "," << b.plane.n[2] << "," << b.plane.d << "\n";
    }
    if (auto st = write_file_atomic(adir / "boards.csv", csv.str()); !st.ok()) return fail(out, st.error().to_string());
    out.artifacts.push_back({"artifacts/boards.csv", "", 0, "per-board LiDAR points and point-to-plane RMS"});
    out.status = model::RunStatus::Succeeded;
    char msg[160];
    std::snprintf(msg, sizeof(msg), "T_cam_lidar from %zu boards (%zu LiDAR points), point-to-plane RMS %.1f mm", groups.size(),
                  rr.points, rr.rms * 1e3);
    out.message = msg + no_pose;
    return out;
  }

 private:
  static RunOutput& fail(RunOutput& o, std::string m) {
    o.status = model::RunStatus::Failed;
    o.message = std::move(m);
    return o;
  }
  static RunOutput& cancelled(RunOutput& o, std::string m) {
    o.status = model::RunStatus::Cancelled;
    o.message = std::move(m);
    return o;
  }
  AlgorithmInfo info_;
};

class PlaneValidator final : public Validator {
 public:
  PlaneValidator() : info_(make_info()) {}
  std::string id() const override { return kValidatorId; }
  std::string version() const override { return kValidatorVersion; }
  bool compatible_with(const std::string& algorithm_id, const std::string& version, std::string* reason) const override {
    if (algorithm_id == kAlgorithmId && version.rfind("1.", 0) == 0) return true;
    if (reason) *reason = "validator handles " + std::string(kAlgorithmId) + " 1.x only";
    return false;
  }
  ValidationOutput validate(const ValidationContext& ctx) override {
    ValidationOutput out;
    const Json& thr = ctx.task.acceptance.thresholds;
    const auto& opt = ctx.task.acceptance.enabled_optional_checks;
    auto enabled = [&](const CheckSpec& c) {
      if (c.check_class != CheckClass::Optional) return true;
      if (opt.empty()) return c.enabled_by_default;
      return std::find(opt.begin(), opt.end(), c.id) != opt.end();
    };
    auto spec = [&](const char* id) { return *find_check(info_, id); };
    std::string reason;
    if (!compatible_with(ctx.run.algorithm_id, ctx.run.algorithm_version, &reason)) {
      out.compatibility = reason;
      for (const auto& c : info_.checks) out.checks.push_back(skipped_check(c, "incompatible run: " + reason, enabled(c)));
      return out;
    }
    if (ctx.run.status != model::RunStatus::Succeeded) {
      for (const auto& c : info_.checks) out.checks.push_back(skipped_check(c, "run did not succeed", enabled(c)));
      return out;
    }
    const Json& d = ctx.run.diagnostics;
    auto push = [&](const char* id, double v) {
      const auto c = spec(id);
      out.checks.push_back(numeric_check(c, thr, v, enabled(c)));
    };
    push("board_planes", d.value("boards_with_points", 0));
    push("normal_diversity", d.value("normal_diversity", 0.0));
    push("residual_rms", d.value("residual_rms_m", 1e9));
    if (d.value("lobo_evaluated", 0) > 0) {
      push("leave_one_board_out", d.value("lobo_max_rms_m", 1e9));
    } else {
      const auto c = spec("leave_one_board_out");
      out.checks.push_back(skipped_check(c, "no board can be left out without losing a constrained direction", enabled(c)));
    }
    if (d.contains("distance_scale") && d["distance_scale"].is_number()) {
      push("distance_scale", std::abs(d["distance_scale"].get<double>() - 1.0));
    } else {
      const auto c = spec("distance_scale");
      out.checks.push_back(skipped_check(c, "distance-scale fit failed", enabled(c)));
    }
    if (d.contains("normal_agreement_held_out_median_deg") && d["normal_agreement_held_out_median_deg"].is_number()) {
      push("normal_agreement", d["normal_agreement_held_out_median_deg"].get<double>());
    } else {
      const auto c = spec("normal_agreement");
      const std::string why = d.contains("normal_agreement_held_out_boards")
                                  ? std::to_string(d["normal_agreement_held_out_boards"].get<int>()) +
                                        " boards can be held out (need 3)"
                                  : "the run has no held-out normal statistic (algorithm < 1.2.0); run it again";
      out.checks.push_back(skipped_check(c, why, enabled(c)));
    }
    push("board_coverage", static_cast<double>(d.value("boards_with_points", 0)) / std::max(1.0, d.value("boards_detected", 1.0)));
    if (d.contains("board_outline_offset_m") && d["board_outline_offset_m"].is_number()) {
      push("board_outline", d["board_outline_offset_m"].get<double>());
    } else {
      const auto c = spec("board_outline");
      out.checks.push_back(skipped_check(c, d.contains("board_outline_boards")
                                                ? "fewer than 2 free-standing boards can be outlined in the LiDAR data"
                                                : "the run has no board-outline statistic (algorithm < 1.3.0)",
                                         enabled(c)));
    }
    push("translation_std", d.value("translation_std_m", 1e9));
    // KI-2 translation sensitivity: reported, never judged. An Advisory row with no threshold and no
    // comparator, so it cannot decide the outcome (requirement 4.12.13) and raises no warning; the
    // figure is dimensionless, so cm per cm is the same number as metres per metre.
    {
      const CheckSpec c = spec("translation_sensitivity");
      model::CheckResult r;
      r.id = c.id;
      r.title = c.title;
      r.check_class = c.check_class;
      r.unit = c.unit;
      if (d.contains("translation_gain") && d["translation_gain"].is_number()) {
        r.value = d["translation_gain"].get<double>();
        char b[512];
        std::snprintf(b, sizeof(b),
                      "the geometry of these %d boards turns an independent plane-distance error of 1 cm on each board into "
                      "%.1f cm of translation (vertical component %.1f cm). Linearised sensitivity of the layout, not a "
                      "measurement of this result's error, and no accuracy criterion (KI-2): a large figure means the "
                      "translation is weakly determined, a small one does not make it accurate",
                      static_cast<int>(d.value("translation_gain_boards", 0)), d["translation_gain"].get<double>(),
                      d.value("translation_gain_dt_y", 0.0));
        r.reason = b;
      } else {
        r.reason = d.value("translation_gain_not_computed",
                           std::string("the run has no translation-sensitivity statistic (algorithm < 1.5.0); run it again"));
      }
      out.checks.push_back(r);
    }
    area::push_area_checks(info_, ctx.run, thr, enabled, out.checks);
    out.data = {{"evaluated", "recorded statistics of the run (same scene; not an independent recording)"}};
    if (d.contains(area::kAreaKey)) out.data[area::kAreaKey] = d[area::kAreaKey];
    out.metrics = {{"residual_rms_mm", d.value("residual_rms_m", 0.0) * 1e3}};
    return out;
  }

 private:
  AlgorithmInfo info_;
};

}  // namespace

AlgorithmInfo make_info() {
  AlgorithmInfo info;
  info.id = kAlgorithmId;
  info.version = kAlgorithmVersion;
  info.kind = "lidar_camera";
  info.title = "LiDAR–camera extrinsic (calibration boards)";
  info.description =
      "T_cam_lidar from checkerboards seen by camera and LiDAR in a static scene: board planes by PnP with the Active "
      "intrinsics, LiDAR planes by region growing, association under a coarse prior (initial_T_cam_lidar, about 10 deg "
      "/ 0.3 m), closed-form plane alignment and point-to-plane refinement.";
  info.sensors = {{model::SensorRole::Camera, "camera"}, {model::SensorRole::Lidar, "lidar"}};
  info.inputs = {{"intrinsics", "camera_intrinsics", 0, true, "Active intrinsics of the camera"}};
  info.caution =
      "Accuracy not formally accepted: known answer only on synthetic data; on KITTI the result is 1.7 deg / 17 cm "
      "from the reference and validation passes runs with 15-24 cm translation error (known issues KI-2, KI-3).";
  info.recording =
      "A static scene with several checkerboards (or one board in several poses) fully visible to camera and LiDAR, "
      "at different distances (near ones too, not only 5-8 m) and orientations; camera and LiDAR recorded together.";
  info.settings = {
      {"target", "object", Json(), {}, false, "Calibration target (checkerboard_set for several boards in one image)"},
      {"initial_T_cam_lidar", "object", default_prior(), {}, false,
       "Coarse prior {rotation, translation}: p_cam = R p_lidar + t (default: camera RDF from LiDAR FLU, t = 0)"},
      {"scene", "enum", "static", {"static"}, false, "static: merge all scans, use one camera frame"},
      {"max_range_m", "number", 30.0, {}, true, "Ignore LiDAR returns beyond this range"},
      {"voxel_m", "number", 0.03, {}, true, "Voxel size for merging scans"},
      {"max_view_rms_px", "number", 1.0, {}, true, "Discard boards whose PnP reprojection RMS exceeds this"},
      {"max_detect_frames", "int", 5, {}, true, "Camera frames searched for the most boards"},
      {"max_scans", "int", 0, {}, true, "Scans merged (0 = all)"},
      {"min_board_points", "int", 30, {}, true, "LiDAR points needed on a board"},
      {"board_weighting", "enum", "equal", {"equal", "points"}, true,
       "Refinement weight: every board equally, or every LiDAR point (boards with many points dominate)"},
      {"fit_scale", "bool", true, {}, true,
       "Fit a free camera/LiDAR distance scale with the extrinsic (tolerates a target-size, focal-length or range-scale "
       "error; the scale is reported and still checked)"},
      {"rotation_from", "enum", "point_to_plane", {"point_to_plane", "board_normals"}, true,
       "point_to_plane: rotation and translation together from all board points; board_normals: rotation from each "
       "board's LiDAR plane normal vs its camera normal (boards equally), then translation with the rotation fixed"},
      {"threads", "int", 0, {}, true, "Detection threads (0 = automatic)"},
      area::area_setting_spec(),
  };
  info.validator_id = kValidatorId;
  info.checks = {
      {"board_planes", "Boards with LiDAR points", CheckClass::Mandatory, 3, ">=", "boards", true, true},
      {"normal_diversity", "Board normal diversity (0: a translation direction is unobservable)", CheckClass::Mandatory, 0.1, ">=", "", true, true},
      {"residual_rms", "Point-to-plane RMS of board points", CheckClass::Required, 0.03, "<=", "m", true, true},
      {"leave_one_board_out", "Worst held-out board RMS when solved without it", CheckClass::Required, 0.05, "<=", "m", true, true},
      {"distance_scale", "|1 - s| for camera board distances vs LiDAR ranges (target size, focal length, range bias)", CheckClass::Required, 0.02, "<=", "", true, true},
      {"normal_agreement", "Median held-out angle between a board's camera normal and its LiDAR normal, the extrinsic solved without that board (biased intrinsics)", CheckClass::Required, 2.0, "<=", "deg", true, true},
      {"board_coverage", "Detected boards that have LiDAR points", CheckClass::Optional, 0.5, ">=", "fraction", true, true},
      {"translation_std", "Translation standard deviation (from the residual; optimistic)", CheckClass::Advisory, 0.02, "<=", "m", true, true},
      {"board_outline", "Median in-plane offset of free-standing boards' LiDAR outline from their corner grid (blind to rotation/translation trade-offs at one board depth)", CheckClass::Advisory, 0.03, "<=", "m", true, true},
      {"translation_sensitivity", "Translation sensitivity of this board layout: cm of translation per cm of independent plane-distance error on each board (information, not this result's error)", CheckClass::Advisory, Json(), "", "cm/cm", false, true},
  };
  for (auto& c : area::area_check_specs()) info.checks.push_back(std::move(c));
  return info;
}

void register_builtin(Registry& reg) {
  reg.add(std::make_shared<PlaneAlgorithm>());
  reg.add(std::make_shared<PlaneValidator>());
}

}  // namespace mscal::algorithms::lidar_camera
