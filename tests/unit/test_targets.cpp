#include <gtest/gtest.h>
#include <unistd.h>

#include <filesystem>
#include <fstream>

#include <map>
#include <set>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>

#include "mscal/model/records.hpp"
#include "mscal/targets/target.hpp"
#include "synthetic.hpp"
#include "tree_path.hpp"

namespace mscal::targets {
namespace {

const std::string kFixtures = mscal::testing::tree_path(MSCAL_FIXTURES_DIR);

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

// How the board is printed can be stated in its file; what the program decided stays marked as such, and is not carried to a
// new task as if it had been stated.
TEST(Targets, APrintIsStatedOrDecidedAndSaysWhich) {
  const auto file = std::filesystem::temp_directory_path() / ("mscal_print_" + std::to_string(::getpid()) + ".yaml");
  const auto load = [&](const std::string& more) {
    std::ofstream(file) << "target_type: 'aprilgrid'\ntagCols: 6\ntagRows: 6\ntagSize: 0.066\ntagSpacing: 0.3\n" << more;
    return load_kalibr_yaml(file);
  };
  const auto plain = std::get<AprilGrid>(load("").value());
  EXPECT_EQ(plain.tag_border_bits, 0);
  EXPECT_EQ(plain.separate_corners, -1);
  const auto stated = std::get<AprilGrid>(load("tagBorderBits: 2\nseparateCorners: 1\n").value());
  EXPECT_EQ(stated.tag_border_bits, 2);
  EXPECT_EQ(stated.separate_corners, 1);
  EXPECT_FALSE(load("separateCorners: 7\n").ok());
  EXPECT_FALSE(load("separateCorners: maybe\n").ok());
  EXPECT_FALSE(load("tagBorderBits: 3\n").ok());
  std::filesystem::remove(file);

  const auto note = [](const TargetConfig& t) { return print_note({{kPrintKey, print_record(t)}}); };
  EXPECT_FALSE(to_json(TargetConfig{stated}).contains("print_decided"));
  EXPECT_EQ(note(TargetConfig{stated}), "Board search: black squares separated, tag borders of 2 bits (as stated)");
  AprilGrid decided = stated;
  decided.separate_corners = 0, decided.corners_decided = true;
  EXPECT_EQ(note(TargetConfig{decided}),
            "Board search: black squares not separated (decided by the program), tag borders of 2 bits (as stated)");
  const auto j = to_json(TargetConfig{decided});
  EXPECT_EQ(to_json(from_json(j).value()), j);
  const auto open = std::get<AprilGrid>(from_json(as_stated(j)).value());
  EXPECT_EQ(open.separate_corners, -1);
  EXPECT_EQ(open.tag_border_bits, 2);
  EXPECT_FALSE(open.corners_decided);
  EXPECT_EQ(as_stated(to_json(TargetConfig{stated})), to_json(TargetConfig{stated}));
  EXPECT_TRUE(print_record(TargetConfig{Checkerboard{6, 9, 0.03}}).is_null());
  EXPECT_EQ(print_note(nlohmann::json::object()), "");  // a run of an earlier version says nothing
}

// How near to the picture's edge a tag may be (KI-35): anywhere when nothing is said, also in a task stored before there was the setting.
TEST(Targets, TheEdgeMarginIsKeptAndOffWhenMissing) {
  const auto file = std::filesystem::temp_directory_path() / ("mscal_edge_" + std::to_string(::getpid()) + ".yaml");
  const auto load = [&](const std::string& more) {
    std::ofstream(file) << "target_type: 'aprilgrid'\ntagCols: 6\ntagRows: 6\ntagSize: 0.066\ntagSpacing: 0.3\n" << more;
    return load_kalibr_yaml(file);
  };
  EXPECT_EQ(std::get<AprilGrid>(load("").value()).edge_margin_px, 0.0);
  EXPECT_EQ(std::get<AprilGrid>(load("edgeMarginPx: 4\n").value()).edge_margin_px, 4.0);
  EXPECT_FALSE(load("edgeMarginPx: -1\n").ok());
  const auto stated = load("edgeMarginPx: 2.5\n").value();
  std::filesystem::remove(file);
  auto j = to_json(stated);
  EXPECT_EQ(j["edge_margin_px"], 2.5);
  EXPECT_EQ(std::get<AprilGrid>(from_json(j).value()).edge_margin_px, 2.5);
  j.erase("edge_margin_px");
  EXPECT_EQ(std::get<AprilGrid>(from_json(j).value()).edge_margin_px, 0.0);
  j["edge_margin_px"] = -1;
  EXPECT_FALSE(from_json(j).ok());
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

// A checkerboard whose squares are not square (ADR-0013): columns are apart along x, rows along y.
TEST(Targets, ACheckerboardWithTwoSquareSizes) {
  const auto file = std::filesystem::temp_directory_path() / ("mscal_two_sizes_" + std::to_string(::getpid()) + ".yaml");
  const auto load = [&](const std::string& sizes, const std::string& counts = "targetCols: 9\ntargetRows: 8\n") {
    std::ofstream(file) << "target_type: 'checkerboard'\n" << counts << sizes;
    return load_kalibr_yaml(file);
  };
  const auto two = load("colSpacingMeters: 0.05975\nrowSpacingMeters: 0.06\n");
  ASSERT_TRUE(two.ok()) << two.error().to_string();
  const auto last = object_point(two.value(), 8 * 9 - 1);
  EXPECT_NEAR(last[0], 0.478, 1e-12);
  EXPECT_NEAR(last[1], 0.420, 1e-12);
  const auto print = *print_edges(two.value());
  EXPECT_NEAR(print[2] - print[0], 10 * 0.05975, 1e-12);
  EXPECT_NEAR(print[3] - print[1], 9 * 0.06, 1e-12);
  const auto j = to_json(two.value());
  EXPECT_EQ(j, (nlohmann::json{{"type", "checkerboard"}, {"rows", 8}, {"cols", 9}, {"col_spacing_m", 0.05975}, {"row_spacing_m", 0.06}}));
  EXPECT_EQ(to_json(from_json(j).value()), j);

  // Equal ones are one, in the file and in what is stored.
  const nlohmann::json square = {{"type", "checkerboard"}, {"rows", 8}, {"cols", 9}, {"square_size_m", 0.06}};
  EXPECT_EQ(to_json(load("colSpacingMeters: 0.06\nrowSpacingMeters: 0.06\n").value()), square);
  EXPECT_EQ(to_json(from_json({{"type", "checkerboard"}, {"rows", 8}, {"cols", 9}, {"col_spacing_m", 0.0600000005}, {"row_spacing_m", 0.06}}).value()), square);

  // Refused.
  const auto says = [](const Result<TargetConfig>& r) { return r.ok() ? std::string("accepted") : r.error().message; };
  EXPECT_NE(says(load("squareSizeMeters: 0.06\nrowSpacingMeters: 0.06\n")).find("not both"), std::string::npos);
  EXPECT_FALSE(load("rowSpacingMeters: 0.06\n").ok());
  EXPECT_FALSE(load("colSpacingMeters: -0.06\nrowSpacingMeters: 0.06\n").ok());
  EXPECT_FALSE(load("colSpacingMeters: .inf\nrowSpacingMeters: 0.06\n").ok());
  EXPECT_FALSE(load("colSpacingMeters: 0.0\nrowSpacingMeters: 0.06\n").ok());
  EXPECT_NE(says(load("colSpacingMeters: 0.05975\nrowSpacingMeters: 0.06\n", "targetCols: 8\ntargetRows: 8\n")).find("which way round"), std::string::npos);
  EXPECT_TRUE(load("squareSizeMeters: 0.06\n", "targetCols: 8\ntargetRows: 8\n").ok());
  std::filesystem::remove(file);
  auto with = j;
  with["square_size_m"] = 0.06;
  EXPECT_NE(says(from_json(with)).find("not both"), std::string::npos);
  for (const char* side : {"col_spacing_m", "row_spacing_m"}) {
    auto one = j;
    one.erase(side);
    EXPECT_NE(says(from_json(one)).find("needs both"), std::string::npos) << side;
  }
  with = j, with["bend_mm"] = 1.5;  // of a later program: not taken for a flat board
  EXPECT_NE(says(from_json(with)).find("bend_mm"), std::string::npos);
  with = square, with["bend_mm"] = 1.5;  // a square board is read as tolerantly as before
  EXPECT_TRUE(from_json(with).ok());
}

// The model knows which fields a board's description has (it may not ask this library): with a version 3 one it does not know is refused. One
// that is written here and is not in its list would make this program refuse its own boards.
TEST(Targets, EveryFieldThatIsWrittenIsKnownToTheModel) {
  static_assert(std::variant_size_v<TargetConfig> == 3, "a new kind of board: add it here and to board_fields() in records.cpp");
  AprilGrid grid;
  grid.tag_rows = 6, grid.tag_cols = 6, grid.tag_size_m = 0.055, grid.tag_spacing = 0.3, grid.tag_border_bits = 1, grid.separate_corners = 1;
  grid.border_decided = grid.corners_decided = true;  // says how it was decided too
  Checkerboard two;
  two.rows = 8, two.cols = 9, two.col_spacing_m = 0.05975, two.row_spacing_m = 0.06;
  ASSERT_TRUE(to_json(TargetConfig{grid}).contains("print_decided"));
  for (const TargetConfig& board : {TargetConfig{Checkerboard{8, 9, 0.06}}, TargetConfig{two}, TargetConfig{grid}, TargetConfig{CheckerboardSet{0.0995, 12}}}) {
    auto j = to_json(board);
    EXPECT_EQ(model::unknown_board_field(j), "") << j;
    j["one_more"] = 1;
    EXPECT_EQ(model::unknown_board_field(j), "one_more");
  }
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

// The live search of large images: the same corners as the full one, refined at full size.
TEST(Targets, FastDetectionFindsTheSameCorners) {
  const cv::Matx33d K(1400, 0, 960, 0, 1400, 600, 0, 0, 1);
  int both = 0;
  for (const auto& p : testing::random_poses(12, 8 * 0.03, 5 * 0.03, 4)) {
    const cv::Mat img = testing::render_checkerboard(K, p, 6, 9, 0.03, {1920, 1200});
    const TargetConfig t{Checkerboard{6, 9, 0.03}};
    const auto a = make_detector(t).value()->detect(img), b = make_detector(t, true).value()->detect(img);
    if (!a.found() || !b.found()) continue;
    ++both;
    ASSERT_EQ(a.ids, b.ids);
    for (std::size_t i = 0; i < a.image_points.size(); ++i) {
      EXPECT_NEAR(a.image_points[i][0], b.image_points[i][0], 0.1);
      EXPECT_NEAR(a.image_points[i][1], b.image_points[i][1], 0.1);
    }
  }
  EXPECT_GE(both, 10);
}

// A live frame is probed with several detectors one after another: none may change the image for the next.
TEST(Targets, DetectingLeavesTheImageAsItWas) {
  cv::Mat img(240, 320, CV_8UC1);
  cv::randu(img, 0, 255);
  const cv::Mat before = img.clone();
  for (int separate : {0, 1, 2}) {
    AprilGrid g;
    g.tag_rows = g.tag_cols = 6, g.tag_size_m = 0.088, g.tag_spacing = 0.3;
    g.separate_corners = separate;
    auto d = make_detector(TargetConfig{g});
    ASSERT_TRUE(d.ok());
    (void)d.value()->detect(img);
    EXPECT_EQ(cv::norm(img, before, cv::NORM_INF), 0) << "separate_corners " << separate;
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
  const std::vector<testing::PlacedBoard> placed = {
      {5, 7, {0.1, 0.0, 0.05}, {-0.75, -0.25, 2.0}},  // frontal
      {4, 6, {0.0, 1.05, 0.0}, {0.75, -0.2, 2.0}},    // ~60 deg about y
      {6, 4, {0.9, 0.0, 0.0}, {0.0, 0.45, 1.8}},      // ~50 deg about x
      {3, 5, {0.0, 0.0, 0.3}, {-0.1, -0.55, 2.5}},    // small, in-plane rotation
  };
  const cv::Mat img = testing::render_board_set(K, placed, sq, {1280, 720});
  std::vector<cv::Point2f> truth;
  for (const auto& b : placed) {
    const testing::Pose pose = testing::placed_pose(b, sq);
    std::vector<cv::Point3f> obj;
    for (int r = 0; r < b.rows; ++r) {
      for (int c = 0; c < b.cols; ++c) obj.emplace_back(static_cast<float>(c * sq), static_cast<float>(r * sq), 0.f);
    }
    std::vector<cv::Point2f> proj;
    cv::projectPoints(obj, pose.rvec, pose.tvec, K, cv::noArray(), proj);
    truth.insert(truth.end(), proj.begin(), proj.end());
  }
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
