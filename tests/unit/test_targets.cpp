#include <gtest/gtest.h>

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

}  // namespace
}  // namespace mscal::targets
