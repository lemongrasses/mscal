// How much of the board a pushed picture shows (BoardInPicture, BoardLately): an AprilGrid drawn with every corner known (synthetic),
// pushed over each edge of the picture, covered in part, and gone.

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <string>
#include <vector>

#include "aprilgrid_scene.hpp"
#include "mscal/engine/capture.hpp"

namespace mscal::engine {
namespace {

using Scene = testing::AprilGridSceneOf<6>;
using Edges = std::array<bool, 4>;
constexpr Edges kNone{}, kLeft{true, false, false, false}, kRight{false, true, false, false}, kTop{false, false, true, false}, kBottom{false, false, false, true};
constexpr int kWide = 640, kHigh = 480;
constexpr double kSide = 40, kPitch = kSide * Scene::kPitch, kExtent = 6 * kPitch - 0.3 * kSide;  // pixels
const model::Json kGrid = {{"type", "aprilgrid"}, {"tag_rows", 6}, {"tag_cols", 6}, {"tag_size_m", 0.066}, {"tag_spacing", 0.3}, {"tag_border_bits", 2}, {"separate_corners", 0}};

Scene scene() {
  Scene s;
  s.checkerboard = false, s.first_row_below = true;  // tag 0 at the bottom left, as the program's board
  return s;
}

// The board with its upper left corner at (x, y), upright or upside down.
cv::Mat drawn(double x, double y, bool upside_down = false, const Scene& s = scene()) {
  const cv::Matx33d upright(kSide, 0, x, 0, kSide, y, 0, 0, 1), turned(-kSide, 0, x + kExtent, 0, -kSide, y + kExtent, 0, 0, 1);
  return s.render(upside_down ? turned : upright, {kWide, kHigh}, 0.6, 1.0, 5);
}
// So that `n` rows or columns of tags are beyond the edge, which runs through the middle of the gap between two of them.
double over(int n) { return n * kPitch - 0.15 * kSide; }

devices::ImageSample at(double seconds, const cv::Mat& gray) {
  devices::ImageSample s;
  s.stream = "cam0", s.encoding = "mono8", s.width = gray.cols, s.height = gray.rows;
  s.stamp.host_ns = 1'000'000'000'000 + std::llround(seconds * 1e9);
  s.data.assign(gray.data, gray.data + gray.total());
  return s;
}
CaptureFrame look(const cv::Mat& gray) { return CaptureSession::live(kGrid).value()->push(at(0, gray)).value(); }

TEST(BoardInPicture, SaysHowMuchOfTheBoardIsThereAndOverWhichEdgeTheRestIs) {
  const double midx = (kWide - kExtent) / 2, midy = (kHigh - kExtent) / 2;
  const auto whole = look(drawn(midx, midy));
  ASSERT_EQ(whole.corners.size(), 144u);
  EXPECT_DOUBLE_EQ(whole.board.found, 1);
  EXPECT_DOUBLE_EQ(whole.board.in_view, 1);
  EXPECT_EQ(whole.board.beyond, kNone);
  EXPECT_FALSE(whole.board.cut());
  EXPECT_NEAR(whole.board.wide, kExtent / kWide, 0.005);
  EXPECT_NEAR(whole.board.high, kExtent / kHigh, 0.005);
  // The edges are the picture's: the board may be upside down. It is as large as before, whatever is left of it.
  for (const bool upside_down : {false, true}) {
    for (const int gone : {1, 3, 4}) {
      const std::vector<std::pair<cv::Point2d, Edges>> places{
          {{-over(gone), midy}, kLeft}, {{kWide - kExtent + over(gone), midy}, kRight}, {{midx, -over(gone)}, kTop}, {{midx, kHigh - kExtent + over(gone)}, kBottom}};
      for (const auto& [place, edge] : places) {
        SCOPED_TRACE(std::string(upside_down ? "upside down, " : "") + std::to_string(gone) + " beyond, at " + std::to_string(place.x) + ", " + std::to_string(place.y));
        const auto f = look(drawn(place.x, place.y, upside_down));
        ASSERT_TRUE(f.detected);
        EXPECT_NEAR(f.board.found, (6.0 - gone) / 6, 1e-9);
        EXPECT_NEAR(f.board.in_view, (6.0 - gone) / 6, 1e-9);
        EXPECT_EQ(f.board.beyond, edge);
        EXPECT_EQ(f.board.cut(), gone >= 3);  // two thirds are enough of it
        EXPECT_NEAR(f.board.wide, kExtent / kWide, 0.01);
        EXPECT_NEAR(f.board.high, kExtent / kHigh, 0.01);
      }
    }
  }
  // In a corner: over two edges.
  const auto corner = look(drawn(-over(2), -over(2)));
  EXPECT_NEAR(corner.board.found, 16.0 / 36, 1e-9);
  EXPECT_EQ(corner.board.beyond, (Edges{true, false, true, false}));
  EXPECT_TRUE(corner.board.cut());
}

TEST(BoardInPicture, WhatIsInThePictureAndNotReadIsNotBlamedOnTheCamera) {
  Scene s = scene();
  for (const int axis : {0, 1}) {  // half of the tags left blank
    s.cover_axis = axis, s.free_to = 0.5;
    const auto f = look(drawn((kWide - kExtent) / 2, (kHigh - kExtent) / 2, false, s));
    ASSERT_TRUE(f.detected);
    EXPECT_NEAR(f.board.found, 0.5, 1e-9);
    EXPECT_DOUBLE_EQ(f.board.in_view, 1);
    EXPECT_EQ(f.board.beyond, kNone);
    EXPECT_FALSE(f.board.cut());
  }
}

TEST(BoardInPicture, TheEdgeItWentOverIsKnownForASecond) {
  const cv::Mat empty(kHigh, kWide, CV_8U, cv::Scalar(200)), part = drawn(-over(3), 60), whole = drawn(100, 60);
  auto s = CaptureSession::live(kGrid).value();
  EXPECT_FALSE(s->push(at(0, empty)).value().board.over_an_edge());
  EXPECT_EQ(s->board_lately().pictures, 0u);  // nothing seen yet
  EXPECT_TRUE(s->push(at(0.2, part)).value().board.cut());
  for (const double t : {0.4, 1.1}) {
    const auto f = s->push(at(t, empty)).value();
    EXPECT_FALSE(f.detected);
    EXPECT_EQ(f.board.beyond, kLeft) << t;
    EXPECT_TRUE(f.board.cut()) << t;
    EXPECT_DOUBLE_EQ(f.board.in_view, 0);
  }
  EXPECT_FALSE(s->push(at(1.2, empty)).value().board.over_an_edge());
  EXPECT_EQ(s->board_lately().pictures, 3u);
  EXPECT_EQ(s->board_lately().cut, 3u);
  // It was all there before: then it did not go over an edge as far as is known.
  EXPECT_EQ(s->push(at(1.4, whole)).value().board.beyond, kNone);
  EXPECT_FALSE(s->push(at(1.6, empty)).value().board.cut());
}

TEST(BoardInPicture, OftenIsAQuarterOfTheLastTenSecondsUntilItIsUnderATenth) {
  const cv::Mat part = drawn(-over(3), 60), whole = drawn(100, 60);
  auto s = CaptureSession::live(kGrid).value();
  int n = 0;  // five pictures a second: fifty in ten seconds
  const auto push = [&](const cv::Mat& picture) { return s->push(at(0.2 * n++, picture)).value(), s->board_lately(); };
  // Few pictures say nothing.
  for (int i = 0; i < 9; ++i) EXPECT_FALSE(push(part).often);
  EXPECT_TRUE(push(part).often);

  s = CaptureSession::live(kGrid).value(), n = 0;
  for (int i = 0; i < 50; ++i) EXPECT_FALSE(push(whole).often);
  BoardLately now;
  for (int i = 0; i < 12; ++i) EXPECT_FALSE((now = push(part)).often) << i;
  EXPECT_EQ(now.pictures, 50u);
  EXPECT_EQ(now.cut, 12u);
  EXPECT_TRUE(push(part).often);  // 13 of 50
  // The thirteen are among the last fifty until 37 more have come; then they go one by one.
  for (int i = 0; i < 37; ++i) EXPECT_TRUE(push(whole).often) << i;
  for (int left = 12; left >= 5; --left) {
    now = push(whole);
    EXPECT_EQ(now.cut, static_cast<std::size_t>(left));
    EXPECT_TRUE(now.often) << left;
  }
  EXPECT_FALSE(push(whole).often);  // 4 of 50
}

// Found whole or not at all.
TEST(BoardInPicture, ACheckerboardIsAllThereOrNotSeen) {
  const model::Json kSquares = {{"type", "checkerboard"}, {"rows", Scene::kRows}, {"cols", Scene::kCols}, {"square_size_m", 0.03}};
  Scene s = scene();
  s.checkerboard = true;
  const cv::Mat all = s.render(cv::Matx33d(60, 0, 60 - 60 * Scene::kBoardX, 0, 60, 60, 0, 0, 1), {kWide, kHigh}, 0.6, 1.0, 5);
  auto live = CaptureSession::live(kSquares).value();
  const auto f = live->push(at(0, all)).value();
  ASSERT_TRUE(f.detected);
  EXPECT_DOUBLE_EQ(f.board.found, 1);
  EXPECT_DOUBLE_EQ(f.board.in_view, 1);
  EXPECT_DOUBLE_EQ(f.board.needed, 1);
  EXPECT_FALSE(f.board.over_an_edge());
  // With the squares around its corners, and by the picture's sides when it lies on its own.
  const double across = 60 * Scene::kSquare * (Scene::kCols + 1), down = 60 * Scene::kSquare * (Scene::kRows + 1);
  EXPECT_NEAR(f.board.wide, across / kWide, 0.005);
  EXPECT_NEAR(f.board.high, down / kHigh, 0.005);
  cv::Mat on_its_side;
  cv::rotate(all, on_its_side, cv::ROTATE_90_CLOCKWISE);
  const auto turned = CaptureSession::live(kSquares).value()->push(at(0, on_its_side)).value();
  ASSERT_TRUE(turned.detected);
  EXPECT_NEAR(turned.board.wide, down / kHigh, 0.005);
  EXPECT_NEAR(turned.board.high, across / kWide, 0.005);
  const auto none = live->push(at(0.2, cv::Mat(kHigh, kWide, CV_8U, cv::Scalar(200)))).value();
  EXPECT_DOUBLE_EQ(none.board.found, 0);
  EXPECT_DOUBLE_EQ(none.board.in_view, 0);
  EXPECT_DOUBLE_EQ(none.board.high, 0);
  EXPECT_FALSE(none.board.cut());
}

}  // namespace
}  // namespace mscal::engine
