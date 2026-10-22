#include <gtest/gtest.h>

#include <map>
#include <set>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>

#include "mscal/targets/target.hpp"
#include "synthetic.hpp"

namespace mscal::targets {
namespace {

const std::string kFixtures = MSCAL_FIXTURES_DIR;

// Max distance (px) between detected corners and a homography fitted from object points:
// small only if every corner id is mapped to the right object point.
double homography_residual(const TargetConfig& t, const Detection& d) {
  std::vector<cv::Point2f> obj, img;
  for (std::size_t i = 0; i < d.ids.size(); ++i) {
    const auto o = object_point(t, d.ids[i]);
    obj.emplace_back(static_cast<float>(o[0]), static_cast<float>(o[1]));
    img.emplace_back(static_cast<float>(d.image_points[i][0]), static_cast<float>(d.image_points[i][1]));
  }
  const cv::Mat H = cv::findHomography(obj, img, 0);
  std::vector<cv::Point2f> proj;
  cv::perspectiveTransform(obj, proj, H);
  double worst = 0;
  for (std::size_t i = 0; i < proj.size(); ++i) worst = std::max(worst, static_cast<double>(cv::norm(proj[i] - img[i])));
  return worst;
}

TEST(Targets, LoadsKalibrYaml) {
  auto a = load_kalibr_yaml(kFixtures + "/target_configs/aprilgrid_3x3.yaml");
  ASSERT_TRUE(a.ok()) << a.error().to_string();
  const auto& g = std::get<AprilGrid>(a.value());
  EXPECT_EQ(g.tag_rows, 3);
  EXPECT_EQ(g.tag_cols, 3);
  EXPECT_DOUBLE_EQ(g.tag_size_m, 0.088);
  EXPECT_DOUBLE_EQ(g.tag_spacing, 0.3);
  auto c = load_kalibr_yaml(kFixtures + "/target_configs/checkerboard_7x10.yaml");
  ASSERT_TRUE(c.ok()) << c.error().to_string();
  EXPECT_TRUE(std::holds_alternative<Checkerboard>(c.value()));
}

TEST(Targets, AprilGridObjectPointConvention) {
  AprilGrid g;
  g.tag_rows = 2;
  g.tag_cols = 3;
  g.tag_size_m = 0.1;
  g.tag_spacing = 0.5;
  const TargetConfig t = g;
  const double pitch = 0.15;
  EXPECT_EQ(object_point(t, 0), (std::array<double, 3>{0, 0, 0}));
  EXPECT_EQ(object_point(t, 1), (std::array<double, 3>{0.1, 0, 0}));
  EXPECT_EQ(object_point(t, 2), (std::array<double, 3>{0.1, 0.1, 0}));
  EXPECT_EQ(object_point(t, 3), (std::array<double, 3>{0, 0.1, 0}));
  const auto p = object_point(t, (1 * 3 + 2) * 4);  // tag row 1, col 2, corner 0
  EXPECT_NEAR(p[0], 2 * pitch, 1e-12);
  EXPECT_NEAR(p[1], 1 * pitch, 1e-12);
  EXPECT_EQ(point_count(t), 24);
}

TEST(Targets, JsonRoundTrip) {
  Checkerboard c{6, 9, 0.025};
  auto back = from_json(to_json(TargetConfig{c}));
  ASSERT_TRUE(back.ok());
  EXPECT_EQ(std::get<Checkerboard>(back.value()).cols, 9);
  EXPECT_FALSE(from_json({{"type", "checkerboard"}, {"rows", 1}, {"cols", 9}, {"square_size_m", 0.02}}).ok());
}

TEST(Targets, AprilGridDetectionIsRotationConsistent) {
  // The legacy fixture images were drawn with 120 px tag images that include apriltag's
  // white quiet zone: the black squares are 96 px and the gaps between them 60 px, i.e. a
  // true spacing ratio of 0.625 (its YAML's 0.3 does not describe these images).
  AprilGrid g;
  g.tag_rows = 3;
  g.tag_cols = 3;
  g.tag_size_m = 0.096;
  g.tag_spacing = 60.0 / 96.0;
  const Result<TargetConfig> t = TargetConfig{g};
  auto det = make_detector(t.value());
  ASSERT_TRUE(det.ok());
  for (const char* name : {"aprilgrid_3x3.png", "aprilgrid_3x3_rot90.png", "aprilgrid_3x3_rot180.png",
                           "aprilgrid_3x3_rot270.png"}) {
    const cv::Mat gray = cv::imread(kFixtures + "/images/aprilgrid_synthetic/" + name, cv::IMREAD_GRAYSCALE);
    ASSERT_FALSE(gray.empty()) << name;
    const Detection d = det.value()->detect(gray);
    EXPECT_EQ(d.ids.size(), 36u) << name;
    EXPECT_LT(homography_residual(t.value(), d), 1.0) << name;
  }
}

TEST(Targets, CheckerboardDetectionOnRenderedImage) {
  const cv::Matx33d K(500, 0, 320, 0, 500, 240, 0, 0, 1);
  const Checkerboard board{6, 9, 0.03};
  const auto poses = testing::random_poses(3, 8 * 0.03, 5 * 0.03);
  auto det = make_detector(TargetConfig{board});
  ASSERT_TRUE(det.ok());
  for (const auto& pose : poses) {
    const cv::Mat img = testing::render_checkerboard(K, pose, board.rows, board.cols, board.square_size_m, {640, 480});
    const Detection d = det.value()->detect(img);
    ASSERT_EQ(d.ids.size(), 54u);
    // Detected corners agree with the known projection.
    std::vector<cv::Point3f> obj;
    for (int id : d.ids) {
      const auto o = object_point(TargetConfig{board}, id);
      obj.emplace_back(static_cast<float>(o[0]), static_cast<float>(o[1]), 0.f);
    }
    std::vector<cv::Point2f> proj;
    cv::projectPoints(obj, pose.rvec, pose.tvec, K, cv::noArray(), proj);
    double worst = 0;
    for (std::size_t i = 0; i < proj.size(); ++i) {
      worst = std::max(worst, std::hypot(proj[i].x - d.image_points[i][0], proj[i].y - d.image_points[i][1]));
    }
    EXPECT_LT(worst, 0.5);
  }
}

// Several boards of different sizes in one image, two strongly foreshortened (as KITTI's side-wall
// and floor boards): every board is found with its full grid and every corner is accurate.
TEST(Targets, CheckerboardSetFindsForeshortenedBoards) {
  const cv::Matx33d K(600, 0, 640, 0, 600, 360, 0, 0, 1);
  const double sq = 0.05;
  struct Placed {
    int rows, cols;
    cv::Vec3d rvec, centre;
  };
  const std::vector<Placed> placed = {
      {5, 7, {0.1, 0.0, 0.05}, {-0.75, -0.25, 2.0}},  // frontal
      {4, 6, {0.0, 1.05, 0.0}, {0.75, -0.2, 2.0}},    // ~60 deg about y
      {6, 4, {0.9, 0.0, 0.0}, {0.0, 0.45, 1.8}},      // ~50 deg about x
      {3, 5, {0.0, 0.0, 0.3}, {-0.1, -0.55, 2.5}},    // small, in-plane rotation
  };
  // Rendered 4x supersampled and area-averaged (plain warping aliases ~15 px squares by ~0.3 px).
  // Pixel centres: x_hi = 4 x + 1.5.
  constexpr int ss = 4;
  const cv::Matx33d K_hi(ss * K(0, 0), 0, ss * K(0, 2) + 1.5, 0, ss * K(1, 1), ss * K(1, 2) + 1.5, 0, 0, 1);
  cv::Mat hi(720 * ss, 1280 * ss, CV_8U, cv::Scalar(128));
  std::vector<cv::Point2f> truth;
  for (const auto& b : placed) {
    cv::Matx33d R;
    cv::Rodrigues(b.rvec, R);
    const testing::Pose pose{b.rvec, b.centre - R * cv::Vec3d((b.cols - 1) * sq / 2, (b.rows - 1) * sq / 2, 0)};
    const cv::Mat board = testing::render_checkerboard(K_hi, pose, b.rows, b.cols, sq, hi.size());
    const cv::Mat inside = board != 128;  // 128 is background (squares are 0/255, edges interpolated)
    board.copyTo(hi, inside);
    std::vector<cv::Point3f> obj;
    for (int r = 0; r < b.rows; ++r) {
      for (int c = 0; c < b.cols; ++c) obj.emplace_back(static_cast<float>(c * sq), static_cast<float>(r * sq), 0.f);
    }
    std::vector<cv::Point2f> proj;
    cv::projectPoints(obj, pose.rvec, pose.tvec, K, cv::noArray(), proj);
    truth.insert(truth.end(), proj.begin(), proj.end());
  }
  cv::Mat img;
  cv::resize(hi, img, cv::Size(1280, 720), 0, 0, cv::INTER_AREA);
  const TargetConfig set = CheckerboardSet{sq, 12};
  auto det = make_detector(set);
  ASSERT_TRUE(det.ok());
  const Detection d = det.value()->detect(img);
  std::map<int, int> per_board;
  for (int id : d.ids) ++per_board[board_of(set, id)];
  ASSERT_EQ(per_board.size(), placed.size());
  std::multiset<int> sizes, expected;
  for (const auto& [b, n] : per_board) sizes.insert(n);
  for (const auto& b : placed) expected.insert(b.rows * b.cols);
  EXPECT_EQ(sizes, expected);
  double worst = 0, sum2 = 0;
  for (std::size_t k = 0; k < d.image_points.size(); ++k) {
    const auto& p = d.image_points[k];
    double best = 1e9;
    for (const auto& q : truth) best = std::min(best, std::hypot(p[0] - q.x, p[1] - q.y));
    worst = std::max(worst, best);
    sum2 += best * best;
  }
  EXPECT_LT(std::sqrt(sum2 / static_cast<double>(d.image_points.size())), 0.15);
  EXPECT_LT(worst, 0.4);
  // Each board's ids form a consistent grid: object points map to image points by a homography.
  for (const auto& [b, n] : per_board) {
    std::vector<cv::Point2f> o, i;
    for (std::size_t k = 0; k < d.ids.size(); ++k) {
      if (board_of(set, d.ids[k]) != b) continue;
      const auto op = object_point(set, d.ids[k]);
      o.emplace_back(static_cast<float>(op[0]), static_cast<float>(op[1]));
      i.emplace_back(static_cast<float>(d.image_points[k][0]), static_cast<float>(d.image_points[k][1]));
    }
    const cv::Mat H = cv::findHomography(o, i);
    ASSERT_FALSE(H.empty());
    std::vector<cv::Point2f> mapped;
    cv::perspectiveTransform(o, mapped, H);
    for (std::size_t k = 0; k < mapped.size(); ++k) EXPECT_LT(cv::norm(mapped[k] - i[k]), 0.5) << "board " << b;
  }
}

}  // namespace
}  // namespace mscal::targets
