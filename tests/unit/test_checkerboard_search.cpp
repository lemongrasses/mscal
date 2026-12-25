// The search for one checkerboard (KI-51): OpenCV's search takes seconds where it finds nothing, and a quick look for the pattern of squares
// spares it where the board cannot be whole in the picture. Rendered boards. What it costs is judged by whether that search ran, never by the clock.

#include <gtest/gtest.h>

#include <algorithm>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>

#include "mscal/targets/target.hpp"
#include "synthetic.hpp"
#include "tree_path.hpp"

namespace mscal::targets {
namespace {

const cv::Matx33d kK(700, 0, 600, 0, 700, 450, 0, 0, 1);
const cv::Size kScene(1200, 900);  // the board of views() is whole in it
constexpr double kSquare = 0.03;

struct View {
  cv::Mat scene;
  std::vector<cv::Point2f> corners;  // where the inner corners are, row by row as they were drawn
};

// A board in the middle of the scene, turned about its own middle by any angle and tilted up to 30 degrees each way.
std::vector<View> views(int n, int rows, int cols, unsigned seed) {
  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> turn(-CV_PI, CV_PI), tilt(-0.5, 0.5), far(0.5, 0.75);
  std::vector<cv::Point3f> board;
  for (int r = 0; r < rows; ++r) {
    for (int c = 0; c < cols; ++c) board.emplace_back(static_cast<float>(c * kSquare), static_cast<float>(r * kSquare), 0.f);
  }
  std::vector<View> out;
  for (int i = 0; i < n; ++i) {
    const double about = turn(rng), x = tilt(rng), y = tilt(rng), z = far(rng);
    cv::Matx33d turned, tilted;
    cv::Rodrigues(cv::Vec3d(0, 0, about), turned);
    cv::Rodrigues(cv::Vec3d(x, y, 0), tilted);
    const cv::Matx33d R = tilted * turned;
    testing::Pose p;
    cv::Rodrigues(R, p.rvec);
    p.tvec = cv::Vec3d(0, 0, z) - R * cv::Vec3d((cols - 1) * kSquare / 2, (rows - 1) * kSquare / 2, 0);
    View v;
    v.scene = testing::render_checkerboard(kK, p, rows, cols, kSquare, kScene);
    cv::projectPoints(board, p.rvec, p.tvec, kK, cv::noArray(), v.corners);
    out.push_back(std::move(v));
  }
  return out;
}

// What is left of the scene when it ends on one side (left, right, top, bottom) at `at` pixels.
cv::Rect until(int side, float at) {
  const int a = static_cast<int>(at);
  if (side == 0) return {a, 0, kScene.width - a, kScene.height};
  if (side == 1) return {0, 0, a, kScene.height};
  if (side == 2) return {0, a, kScene.width, kScene.height - a};
  return {0, 0, kScene.width, a};
}

// Where along that side's direction the corners are, the nearest to the side first.
std::vector<float> from_side(const View& v, int side) {
  std::vector<float> out;
  for (const auto& p : v.corners) out.push_back(side < 2 ? p.x : p.y);
  std::sort(out.begin(), out.end());
  if (side % 2 == 1) std::reverse(out.begin(), out.end());
  return out;
}

Detection search(const cv::Mat& gray, int rows, int cols, bool fast = false, BoardSearch how = BoardSearch::Look) {
  return make_detector(TargetConfig{Checkerboard{rows, cols, kSquare}}, fast, how).value()->detect(gray);
}

// The look never says where a corner is: a board that is found has the corners of OpenCV's search alone, to the last bit.
TEST(CheckerboardSearch, ABoardIsFoundExactlyAsByOpenCvAlone) {
  unsigned seed = 11;
  for (const auto& [rows, cols] : {std::pair(9, 8), std::pair(8, 9), std::pair(6, 9), std::pair(8, 6), std::pair(7, 9)}) {
    for (const auto& v : views(6, rows, cols, seed++)) {
      for (const bool fast : {false, true}) {
        SCOPED_TRACE(std::to_string(rows) + " x " + std::to_string(cols) + (fast ? ", half size" : ""));
        const auto alone = search(v.scene, rows, cols, fast, BoardSearch::OpenCv), look = search(v.scene, rows, cols, fast);
        ASSERT_TRUE(alone.found() && look.found());
        EXPECT_FALSE(alone.seen.has_value());
        EXPECT_EQ(look.ids, alone.ids);
        EXPECT_EQ(look.image_points, alone.image_points);
        ASSERT_TRUE(look.seen.has_value());
        EXPECT_EQ(std::pair(look.seen->rows, look.seen->cols), std::pair(rows, cols));  // called as they were set
        EXPECT_TRUE(look.seen->whole);
      }
    }
  }
}

// The outermost squares may be cut by the picture's edge or not: the look leaves that to OpenCV, which finds some of these boards.
TEST(CheckerboardSearch, WithEveryCornerInThePictureOpenCvDecides) {
  int side = 0;
  for (const auto& v : views(12, 9, 8, 31)) {
    const auto corners = from_side(v, side % 4);
    const float left = side < 4 ? 20.f : side < 8 ? 10.f : 6.f;  // from the outermost corner to the edge
    const cv::Mat part = v.scene(until(side % 4, corners.front() + (side % 2 == 0 ? -left : left))).clone();
    for (const bool fast : {false, true}) {
      SCOPED_TRACE(std::to_string(side) + (fast ? " half size" : " full size"));
      const auto alone = search(part, 9, 8, fast, BoardSearch::OpenCv), look = search(part, 9, 8, fast);
      EXPECT_EQ(look.ids, alone.ids);
      EXPECT_EQ(look.image_points, alone.image_points);
    }
    ++side;
  }
}

// What cost seconds a picture on the rig's computer: the board runs out of the picture.
TEST(CheckerboardSearch, ABoardThatRunsOutOfThePictureNeedsNoFullSearch) {
  int side = 0;
  for (const auto& v : views(8, 9, 8, 41)) {
    const auto corners = from_side(v, side % 4);
    const cv::Mat part = v.scene(until(side % 4, corners[side < 4 ? 8 : 30])).clone();  // that many of 72 corners outside
    for (const bool fast : {false, true}) {
      const auto d = search(part, 9, 8, fast);
      EXPECT_FALSE(d.found()) << side;
      EXPECT_FALSE(d.full_search) << side << (fast ? " half size" : " full size");
      ASSERT_TRUE(d.seen.has_value()) << side;
      EXPECT_FALSE(d.seen->whole) << side;  // so nobody is told that the board has so few
    }
    ++side;
  }
}

// The owner's case of 2026-12-24: 10 x 9 squares, so 9 x 8 inner corners, and another count was set. With too small a count a piece of the
// board would do, but it is not the board: the numbers of its corners would be wrong.
TEST(CheckerboardSearch, ABoardOfAnotherCountIsNamedAndNeedsNoFullSearch) {
  const auto pictures = views(4, 9, 8, 51);
  for (const auto& [rows, cols] : {std::pair(9, 9), std::pair(10, 9), std::pair(9, 10), std::pair(9, 7), std::pair(8, 8), std::pair(8, 7)}) {
    for (const bool fast : {false, true}) {
      SCOPED_TRACE(std::to_string(rows) + " x " + std::to_string(cols) + (fast ? ", half size" : ""));
      SeenBoards boards(TargetConfig{Checkerboard{rows, cols, kSquare}});
      for (std::size_t i = 0; i < pictures.size(); ++i) {
        const auto d = search(pictures[i].scene, rows, cols, fast);
        EXPECT_FALSE(d.found());
        EXPECT_FALSE(d.full_search);
        ASSERT_TRUE(d.seen && d.seen->whole);
        EXPECT_FALSE(boards.other()) << "after " << i;  // two pictures say nothing yet
        boards.add(d);
        if (i + 1 >= SeenBoards::kLeast) break;
      }
      const auto other = boards.other();
      ASSERT_TRUE(other.has_value());
      EXPECT_EQ(std::pair(other->rows, other->cols), rows >= cols ? std::pair(9, 8) : std::pair(8, 9));
    }
  }
}

TEST(CheckerboardSearch, WhatIsSaidAboutAnotherBoardNeedsSeveralPicturesAndNoneWithTheBoard) {
  const TargetConfig set{Checkerboard{9, 9, kSquare}};
  const auto seen = [](int rows, int cols, bool whole, bool found = false) {
    Detection d;
    d.seen = SeenBoard{rows, cols, whole};
    if (found) d.ids = {0}, d.image_points = {{1, 1}};
    return d;
  };
  const auto after = [&](const std::vector<Detection>& all) {
    SeenBoards b(set);
    for (const auto& d : all) b.add(d);
    return b.other();
  };
  const auto other = seen(9, 8, true);
  EXPECT_FALSE(after({}));
  EXPECT_FALSE(after({other, other}));
  ASSERT_TRUE(after({other, Detection{}, other, seen(5, 4, false), other}));
  EXPECT_EQ(after({other, other, other})->cols, 8);
  EXPECT_EQ(after({seen(9, 7, true), other, other, other})->cols, 8);  // the one seen most
  const auto found = seen(9, 9, true, true);
  EXPECT_TRUE(after({other, other, other, found}));  // one chance find does not hide it
  EXPECT_FALSE(after({other, other, other, found, found, found}));
  const auto piece = seen(9, 9, false, true);
  std::vector<Detection> pieces = {other, other, other};
  pieces.resize(14, piece);
  EXPECT_TRUE(after(pieces));  // too small a count set: a piece of the board was found in 11 pictures, its whole seen in 3
  pieces.push_back(piece);
  EXPECT_FALSE(after(pieces));
  EXPECT_FALSE(after({seen(9, 8, false), seen(9, 8, false), seen(9, 8, false)}));  // it may go on outside the picture
  EXPECT_FALSE(after({seen(4, 3, true), seen(4, 3, true), seen(4, 3, true)}));  // seen on EuRoC MH_04, where there is no board
  EXPECT_FALSE(after({seen(9, 9, true), seen(9, 9, true), seen(9, 9, true)}));  // the right one, but not every corner was found
}

// Pictures with many edges and no checkerboard are the slowest of all for OpenCV's search.
TEST(CheckerboardSearch, OtherPicturesNeedNoFullSearch) {
  std::vector<cv::Mat> pictures(3);
  pictures[0] = cv::Mat(480, 640, CV_8UC1, cv::Scalar(90));
  pictures[1].create(480, 640, CV_8UC1);
  cv::randu(pictures[1], 0, 255);
  cv::GaussianBlur(pictures[1], pictures[2], {5, 5}, 0);
  const std::string dir = mscal::testing::tree_path(MSCAL_FIXTURES_DIR) + "/images/aprilgrid_synthetic/";
  for (const char* name : {"aprilgrid_3x3.png", "aprilgrid_3x3_rot90.png"}) {
    pictures.push_back(cv::imread(dir + name, cv::IMREAD_GRAYSCALE));
    ASSERT_FALSE(pictures.back().empty()) << name;
  }
  for (std::size_t i = 0; i < pictures.size(); ++i) {
    for (const bool fast : {false, true}) {
      const auto d = search(pictures[i], 6, 9, fast);
      EXPECT_FALSE(d.found()) << i;
      EXPECT_FALSE(d.full_search) << i;
      EXPECT_FALSE(d.seen && d.seen->whole) << i << ": " << d.seen->rows << " x " << d.seen->cols;
    }
  }
}

}  // namespace
}  // namespace mscal::targets
