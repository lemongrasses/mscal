// Research only (T2 of docs/evidence/aprilgrid_corner_proposal.md): simulated AprilGrids with known corners, drawn by the test code's scene.
// draw_corners <folder> <threads> [jobs file [sub-pixels, 5]]: jobs file, one per line: side blur gap[px] bleed[px] tilt seed run; without it the kinds of T2.
// Output: for each kind and seed a picture (PGM) and one line of JSON with the true corners and what the program's detector gives.
#include <atomic>
#include <cstdio>
#include <mutex>
#include <random>
#include <thread>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>
#include "../../tests/unit/aprilgrid_scene.hpp"
#include "mscal/targets/target.hpp"
using namespace mscal;
using Scene = testing::AprilGridScene;
struct Job { double side, blur, gap, bleed; int tilt, seed, run = -1; };
int main(int argc, char** argv) {
  cv::setNumThreads(1);
  std::vector<Job> jobs;
  if (argc > 3) {
    std::FILE* f = std::fopen(argv[3], "r");
    for (Job q; f && std::fscanf(f, "%lf %lf %lf %lf %d %d %d", &q.side, &q.blur, &q.gap, &q.bleed, &q.tilt, &q.seed, &q.run) == 7;) jobs.push_back(q);
    if (f) std::fclose(f);
  } else for (double side : {25., 40., 60., 100., 180.}) for (double blur : {0.5, 0.7, 1.2, 1.8, 2.5}) for (double gap : {0., 1., 2., 4., -1.}) for (double bleed : {0., 0.5, 1.}) for (int tilt : {0, 1, 2}) for (int s = 0; s < 3; ++s) jobs.push_back({side, blur, gap, bleed, tilt, s});
  std::atomic<std::size_t> next{0};
  std::mutex mu;
  const auto work = [&] {
    for (std::size_t j; (j = next++) < jobs.size();) {
      const Job q = jobs[j];
      std::mt19937 rng(static_cast<unsigned>(q.run < 0 ? 5000 + j : 900000 + 1000 * q.run + q.seed));
      std::uniform_real_distribution<double> U(-1, 1);
      Scene sc;
      sc.checkerboard = false, sc.gap = q.gap <= -1 ? Scene::kSpacing : q.gap / q.side;  // -1: no small squares; between -1 and 0: they overlap the tags
      const double w = 3 * Scene::kPitch - Scene::kSpacing, f = 1500, z = f / q.side, d = CV_PI / 180;
      cv::Matx33d A, B, C;
      cv::Rodrigues(cv::Vec3d((q.tilt == 1 ? 40 : 3 * U(rng)) * d, 0, 0), A), cv::Rodrigues(cv::Vec3d(0, (q.tilt == 2 ? 40 : 3 * U(rng)) * d, 0), B), cv::Rodrigues(cv::Vec3d(0, 0, 8 * U(rng) * d), C);
      const cv::Matx33d R = A * B * C;
      const cv::Vec3d t = cv::Vec3d(0, 0, z) - R * cv::Vec3d(w / 2, w / 2, 0);
      const int n = static_cast<int>(q.side * w * 1.6) + 80;
      const cv::Matx33d K(f, 0, n / 2.0 + U(rng), 0, f, n / 2.0 + U(rng), 0, 0, 1), H = K * cv::Matx33d(R(0, 0), R(0, 1), t[0], R(1, 0), R(1, 1), t[1], R(2, 0), R(2, 1), t[2]), Hi = H.inv();
      const int S = argc > 4 ? std::atoi(argv[4]) : 5;  // sub-pixels; white grows into black by `bleed` px before the blur
      cv::Mat fine(n * S, n * S, CV_8U), img;
      for (int y = 0; y < n * S; ++y) for (int x = 0; x < n * S; ++x) { const cv::Vec3d p = Hi * cv::Vec3d((x + 0.5) / S - 0.5, (y + 0.5) / S - 0.5, 1); fine.at<unsigned char>(y, x) = sc.black(p[0] / p[2], p[1] / p[2]) ? 0 : 255; }
      const int r = static_cast<int>(std::lround(q.bleed * S));
      if (r > 0) { cv::Mat e(2 * r + 1, 2 * r + 1, CV_8U); for (int y = -r; y <= r; ++y) for (int x = -r; x <= r; ++x) e.at<unsigned char>(y + r, x + r) = std::hypot(x, y) <= r + 0.25; cv::dilate(fine, fine, e); }
      fine.convertTo(fine, CV_32F, 170.0 / 255, 40);
      cv::resize(fine, img, cv::Size(n, n), 0, 0, cv::INTER_AREA);
      cv::GaussianBlur(img, img, {}, q.blur);
      cv::Mat noise(n, n, CV_32F), gray;
      cv::RNG g(static_cast<std::uint64_t>(j) * 7919 + 1);
      g.fill(noise, cv::RNG::NORMAL, 0, 2), img += noise, img.convertTo(gray, CV_8U);
      char name[64];
      std::snprintf(name, sizeof name, "%05zu.pgm", j);
      cv::imwrite(std::string(argv[1]) + "/" + name, gray);
      std::string out = "{\"file\":\"" + std::string(name) + "\"";
      char b[200];
      std::snprintf(b, sizeof b, ",\"side\":%g,\"blur\":%g,\"gap\":%g,\"bleed\":%g,\"tilt\":%d,\"run\":%d", q.side, q.blur, q.gap, q.bleed, q.tilt, q.run), out += b;
      for (int sep : {0, 1}) {
        targets::AprilGrid a;
        a.tag_rows = a.tag_cols = 3, a.tag_size_m = 1, a.tag_spacing = Scene::kSpacing, a.tag_border_bits = 2, a.separate_corners = sep;
        const auto det = targets::make_detector(targets::TargetConfig{a}, false).value()->detect(gray);
        out += sep ? ",\"sep\":[" : ",\"not\":[";
        for (std::size_t i = 0; i < det.ids.size(); ++i) {
          const int id = det.ids[i] / 4, row = id / 3, col = id % 3;
          cv::Point2d best(1e9, 1e9), at, uv;
          for (int u : {0, 1}) for (int v : {0, 1}) { const auto c = Scene::at(H, col * Scene::kPitch + u, row * Scene::kPitch + v); const cv::Point2d e(det.image_points[i][0] - c.x, det.image_points[i][1] - c.y); if (cv::norm(e) < cv::norm(best)) best = e, at = c, uv = {col * Scene::kPitch + u, row * Scene::kPitch + v}; }
          std::snprintf(b, sizeof b, "%s[%d,%.5f,%.5f,%.5f,%.5f,%.6f,%.6f]", i ? "," : "", det.ids[i], det.image_points[i][0], det.image_points[i][1], at.x, at.y, uv.x, uv.y), out += b;
        }
        out += "]";
      }
      std::lock_guard<std::mutex> lock(mu);
      std::printf("%s}\n", out.c_str());
    }
  };
  std::vector<std::thread> pool;
  for (int i = 0; i < std::atoi(argv[2]); ++i) pool.emplace_back(work);
  for (auto& t : pool) t.join();
}
