// Research only: draws the pictures of a simulated session (recipe_pictures.py writes it) with the board of the tests
// (tests/unit/aprilgrid_scene.hpp) through a lens. Built with the tests, never installed.
// usage: mscal_draw_recipe <session.json> <folder for the pictures> [threads] [only the first n]

#include <atomic>
#include <chrono>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <thread>
#include <vector>

#include <nlohmann/json.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>

#include "aprilgrid_scene.hpp"

namespace {

using Json = nlohmann::json;
using Board = mscal::testing::AprilGridSceneOf<6>;

// The directions of the pixels' corners, without the lens; between them it is taken as straight (the lens bends far less in one pixel).
class Lens {
 public:
  Lens(const cv::Matx33d& K, const std::vector<double>& dist, cv::Size size) : w_(size.width + 1), h_(size.height + 1) {
    std::vector<cv::Point2d> px;
    for (int y = 0; y < h_; ++y) {
      for (int x = 0; x < w_; ++x) px.emplace_back(x - 0.5, y - 0.5);
    }
    cv::undistortPoints(px, rays_, K, dist, cv::noArray(), cv::noArray(), cv::TermCriteria(cv::TermCriteria::COUNT + cv::TermCriteria::EPS, 40, 1e-12));
  }
  cv::Point2d ray(double x, double y) const {
    const int i = std::clamp(static_cast<int>(std::floor(x + 0.5)), 0, w_ - 2), j = std::clamp(static_cast<int>(std::floor(y + 0.5)), 0, h_ - 2);
    const double a = x + 0.5 - i, b = y + 0.5 - j;
    const auto at = [&](int c, int r) { return rays_[static_cast<std::size_t>(r) * w_ + c]; };
    return (1 - b) * ((1 - a) * at(i, j) + a * at(i + 1, j)) + b * ((1 - a) * at(i, j + 1) + a * at(i + 1, j + 1));
  }

 private:
  int w_, h_;
  std::vector<cv::Point2d> rays_;
};

}  // namespace

int main(int argc, char** argv) {
  if (argc < 3) return std::fprintf(stderr, "usage: mscal_draw_recipe <session.json> <folder> [threads] [first n]\n"), 2;
  const Json s = Json::parse(std::ifstream(argv[1]));
  const std::filesystem::path out = argv[2];
  const Json &k = s.at("camera").at("intrinsics"), &pictures = s.at("pictures");
  const cv::Size size(s.at("camera").at("width"), s.at("camera").at("height"));
  const Lens lens({k.at("fx"), 0, k.at("cx"), 0, k.at("fy"), k.at("cy"), 0, 0, 1}, s.at("camera").at("distortion").at("coefficients"), size);
  const double side = s.at("tag_size_m"), half = s.at("half_m"), blur = s.at("blur_px"), noise = s.at("noise_grey");
  Board board;
  board.spacing = board.gap = s.at("tag_spacing"), board.checkerboard = false, board.first_row_below = true;
  const double extent = 6 * (1 + board.spacing) - board.spacing;

  std::atomic<std::size_t> next{0}, bytes{0};
  std::atomic<bool> bad{false};
  const std::size_t n = argc > 4 ? std::min<std::size_t>(pictures.size(), std::stoul(argv[4])) : pictures.size();
  const auto work = [&] {
    for (std::size_t i; (i = next++) < n && !bad;) {
      const Json& p = pictures[i];
      cv::Matx33d R;
      cv::Vec3d c(p.at("p_tc")[0], p.at("p_tc")[1], p.at("p_tc")[2]);
      double e[5][2];
      for (int a = 0; a < 3; ++a) for (int b = 0; b < 3; ++b) R(a, b) = p.at("R_ct")[a][b];
      for (int a = 0; a < 5; ++a) for (int b = 0; b < 2; ++b) e[a][b] = p.at("bend_px")[a][b];
      const cv::Vec3d t = -(R * c);
      const cv::Matx33d back = cv::Matx33d(R(0, 0), R(0, 1), t[0], R(1, 0), R(1, 1), t[1], R(2, 0), R(2, 1), t[2]).inv();
      const bool covered = !p.at("cover").is_null();
      const int axis = covered ? p["cover"].at("axis").get<int>() : 0;
      const double from = covered ? p["cover"].at("from").get<double>() : 0, to = covered ? p["cover"].at("to").get<double>() : 1;  // seen, as shares of the tags' extent
      const auto plane = [&](double x, double y) {
        const cv::Point2d r = lens.ray(x, y);
        const cv::Vec3d q = back * cv::Vec3d(r.x, r.y, 1);
        return cv::Point2d(q[0] / q[2], q[1] / q[2]);  // metres on the board
      };
      const auto black = [&](double x, double y) {
        cv::Point2d q = plane(x, y);
        if (q.x < -side || q.y < -side || q.x > (extent + 1) * side || q.y > (extent + 1) * side) return false;
        const double u = (q.x - half) / 0.25, v = (q.y - half) / 0.25;  // the picture's own smooth error, as e22_recipe.py puts on the corners
        const double b[5] = {u, v, u * v, u * u, v * v};
        double dx = 0, dy = 0;
        for (int a = 0; a < 5; ++a) dx += b[a] * e[a][0], dy += b[a] * e[a][1];
        q = plane(x - dx, y - dy) / side;
        const double share = (axis == 0 ? q.x : q.y) / extent;
        return share >= from && share <= to && board.black(q.x, q.y);
      };
      const std::filesystem::path f = out / (std::to_string(p.at("ns").get<std::int64_t>()) + ".png");
      if (!cv::imwrite(f.string(), Board::render_by(black, size, blur, noise, s.at("seed").get<std::uint64_t>() * 100000 + i))) {
        bad = true;
      } else {
        bytes += std::filesystem::file_size(f);
      }
    }
  };
  const auto t0 = std::chrono::steady_clock::now();
  std::vector<std::thread> pool;
  for (int i = 0, m = argc > 3 ? std::max(1, std::stoi(argv[3])) : 1; i < m; ++i) pool.emplace_back(work);
  for (auto& th : pool) th.join();
  if (bad) return std::fprintf(stderr, "a picture could not be written\n"), 1;
  std::printf("%zu pictures, %.2f MB each, %.1f s in all\n", n, n ? bytes / 1e6 / static_cast<double>(n) : 0.0, std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
  return 0;
}
