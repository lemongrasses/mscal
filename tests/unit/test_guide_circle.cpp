// Where to stand in step 2 and whether the picture has room for the guide's circle (PictureRoom, GuidePlace, CircleRoom): numbers only, no picture.

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <optional>
#include <vector>

#include "mscal/engine/guide_circle.hpp"

namespace mscal::engine {
namespace {

using model::Json;
constexpr double kDeg = 180 / M_PI;

Json lens(int width, int height, double f, const std::vector<double>& dist = {0, 0, 0, 0}, const char* model = "pinhole-radtan") {
  return {{"model", model}, {"width", width}, {"height", height}, {"intrinsics", {{"fx", f}, {"fy", f}, {"cx", width / 2.0}, {"cy", height / 2.0}}}, {"distortion", {{"coefficients", dist}}}};
}
Json grid(double tag_m) {
  return {{"type", "aprilgrid"}, {"tag_rows", 6}, {"tag_cols", 6}, {"tag_size_m", tag_m}, {"tag_spacing", 0.3}, {"tag_border_bits", 2}, {"separate_corners", 0}};
}
Json squares(int cols, int rows, double side_m) { return {{"type", "checkerboard"}, {"rows", rows}, {"cols", cols}, {"square_size_m", side_m}}; }
const Json kLens = lens(1920, 1200, 2410), kGrid = grid(0.0661);  // about the rig's: 0.496 m

TEST(GuideCircle, TheRoomIsWhatTheViewCanTurnUntilTheBoardMeetsAnEdge) {
  const auto room = PictureRoom::through(kLens);
  ASSERT_TRUE(room.has_value());
  EXPECT_EQ(room->width(), 1920);
  EXPECT_EQ(room->height(), 1200);
  const double half_high = kDeg * std::atan(600 / 2410.0), half_wide = kDeg * std::atan(960 / 2410.0);
  EXPECT_NEAR(room->beside(0, 0), half_high, 1e-9);  // up and down there is less
  EXPECT_NEAR(room->beside(0.2, 0.4), half_high - kDeg * std::atan(240 / 2410.0), 1e-9);
  EXPECT_NEAR(room->beside(0.8, 0.1), half_wide - kDeg * std::atan(768 / 2410.0), 1e-9);  // a wide board: left and right
  EXPECT_NEAR(room->beside(0.3, 1), 0, 1e-9);
  EXPECT_LT(room->beside(0.3, 1.2), 0);
  // And back: from where a board has that much room.
  const auto size = board_size_m(kGrid);
  EXPECT_NEAR(size[0], 0.0661 * 7.5, 1e-12);
  EXPECT_NEAR(size[1], size[0], 1e-12);
  for (const double away : {1.0, 1.83, 2.5, 4.0}) {
    const auto share = room->share(size, away);
    EXPECT_NEAR(room->distance_m(size, room->beside(share[0], share[1])), away, 1e-9);
    const auto shown = room->shown_m(away);
    EXPECT_NEAR(shown[0], away * 1920 / 2410, 1e-9);
    EXPECT_NEAR(shown[1], away * 1200 / 2410, 1e-9);
  }
  // A lens that bends the picture's edges inwards shows more than its focal length says.
  EXPECT_GT(PictureRoom::through(lens(1920, 1200, 2410, {-0.2, 0, 0, 0}))->beside(0, 0), half_high + 0.1);
  EXPECT_GT(PictureRoom::through(lens(752, 480, 380, {0, 0, 0, 0}, "pinhole-equi"))->beside(0, 0), kDeg * std::atan(240 / 380.0) + 1);
}

// The guide says 2.5 m for the rig. That is worked out from the lens and the board, so another one gets its own distance.
TEST(GuideCircle, WhereToStandFollowsFromTheLensAndTheBoard) {
  const auto rig = guide_place(kLens, kGrid);
  ASSERT_TRUE(rig.has_value());
  EXPECT_NEAR(rig->distance_m, recipe::kStandM, 1e-9);
  EXPECT_NEAR(rig->circle_m, 0.285, 0.001);  // 28 cm, just past the board's edge
  EXPECT_GT(rig->circle_m, rig->board_m[1] / 2);
  // As the guide's example has it, which stands in the program for a drawing without a lens.
  const GuidePlace example;
  EXPECT_NEAR(example.distance_m, rig->distance_m, 1e-9);
  EXPECT_NEAR(example.circle_m, rig->circle_m, 0.001);
  for (std::size_t k = 0; k < 2; ++k) {
    EXPECT_NEAR(example.board_m[k], rig->board_m[k], 0.01);
    EXPECT_NEAR(example.shown_m[k], rig->shown_m[k], 0.01);
    EXPECT_NEAR(example.board_share[k], rig->board_share[k], 0.01);
  }
  // The other two calibrations of the rig's camera, 46 px apart.
  EXPECT_NEAR(guide_place(lens(1920, 1200, 2378), kGrid)->distance_m, 2.4, 1e-9);
  EXPECT_NEAR(guide_place(lens(1920, 1200, 2424), kGrid)->distance_m, 2.5, 1e-9);
  const auto wide = guide_place(lens(752, 480, 460), kGrid), small = guide_place(kLens, squares(9, 6, 0.03));
  ASSERT_TRUE(wide && small);
  EXPECT_NEAR(wide->distance_m, 0.7, 1e-9);
  EXPECT_NEAR(small->board_m[0], 0.30, 1e-12);  // its outer squares too
  EXPECT_NEAR(small->board_m[1], 0.21, 1e-12);
  EXPECT_NEAR(small->distance_m, 1.1, 1e-9);
  for (const auto& p : {*rig, *wide, *small}) {
    EXPECT_NEAR(p.circle_m, p.distance_m * std::tan(recipe::kCircleDeg / kDeg), 1e-12);
    EXPECT_NEAR(p.board_share[1], p.board_m[1] / p.shown_m[1], 1e-9);
  }
  // From there the circle has its room, and the sign is off: also when the distance was rounded down, and near to a wide lens, where 5 cm are much.
  EXPECT_NEAR(PictureRoom::through(kLens)->beside(rig->board_share[0], rig->board_share[1]), GuidePlace::kRoomDeg, 0.1);
  for (int f = 300; f < 2600; f += 7) {
    for (const Json& board : {kGrid, squares(9, 6, 0.03), squares(6, 9, 0.02)}) {
      const auto l = lens(1920, 1200, f);
      const auto p = guide_place(l, board);
      ASSERT_TRUE(p.has_value()) << f;
      const double room = PictureRoom::through(l)->beside(p->board_share[0], p->board_share[1]), exact = PictureRoom::through(l)->distance_m(p->board_m, GuidePlace::kRoomDeg);
      EXPECT_GE(room, CircleRoom::kFarEnoughDeg) << f << " " << board.dump();
      EXPECT_LT(std::abs(p->distance_m - exact), 0.1 + 1e-9) << f << " " << board.dump();
    }
  }
}

TEST(GuideCircle, WithoutALensOrABoardNothingIsSaid) {
  const Json none = Json::object(), several = {{"type", "checkerboard_set"}, {"square_size_m", 0.03}, {"min_corners", 12}};
  for (const Json& l : {none, Json(), Json(3), Json{{"model", "pinhole-radtan"}}, lens(0, 1200, 2410), lens(1920, 1200, 0), lens(1920, 1200, std::numeric_limits<double>::quiet_NaN())}) {
    EXPECT_FALSE(PictureRoom::through(l).has_value()) << l.dump();
    EXPECT_FALSE(guide_place(l, kGrid).has_value()) << l.dump();
  }
  for (const Json& board : {none, Json(), several, grid(0), squares(0, 6, 0.03)}) {
    EXPECT_EQ(board_size_m(board)[0], 0) << board.dump();
    EXPECT_FALSE(guide_place(kLens, board).has_value()) << board.dump();
  }
  // Through a telescope no distance leaves the circle its room.
  EXPECT_FALSE(guide_place(lens(1920, 1200, 6000), kGrid).has_value());
}

constexpr std::int64_t kFrame = 200'000'000;

TEST(GuideCircle, TooNearIsSaidOfTheMiddleValueOfFiveSeconds) {
  CircleRoom r;
  std::int64_t t = 1'000'000'000;
  const auto look = [&](std::optional<double> room, int times) {
    for (int i = 0; i < times; ++i) r.look(t += kFrame, room);
  };
  look(6.8, 4);
  EXPECT_FALSE(r.deg().has_value());  // four pictures say nothing yet
  EXPECT_FALSE(r.too_near());
  look(6.8, 1);
  EXPECT_NEAR(*r.deg(), 6.8, 1e-12);
  EXPECT_TRUE(r.too_near());
  look(8.5, 12);  // five of the newest 25 were near, twelve were not: the middle one is far
  EXPECT_FALSE(r.too_near());
  // A few pictures that show it large or small change nothing.
  look(8.5, 25), look(5, 8);
  EXPECT_NEAR(*r.deg(), 8.5, 1e-12);
  EXPECT_FALSE(r.too_near());
  // It comes under 7.5 and goes from 7.8 on, so it does not flicker in between.
  look(7.6, 25);
  EXPECT_FALSE(r.too_near());
  look(7.4, 25);
  EXPECT_TRUE(r.too_near());
  look(7.7, 25);
  EXPECT_TRUE(r.too_near());
  look(7.8, 25);
  EXPECT_FALSE(r.too_near());
}

TEST(GuideCircle, WithoutTheBoardForFiveSecondsNothingIsSaid) {
  CircleRoom r;
  std::int64_t t = 1'000'000'000;
  const auto look = [&](std::optional<double> room, int times) {
    for (int i = 0; i < times; ++i) r.look(t += kFrame, room);
  };
  look(6.5, 10), look({}, 21);
  EXPECT_TRUE(r.too_near());  // of the last five seconds four pictures are left: as it was
  EXPECT_NEAR(*r.deg(), 6.5, 1e-12);
  look({}, 4);
  EXPECT_FALSE(r.too_near());
  EXPECT_FALSE(r.deg().has_value());
  look(8.5, 5);
  EXPECT_NEAR(*r.deg(), 8.5, 1e-12);  // nothing is left of before
  // A clock that is set back: what came before is not from the last five seconds.
  look(6.5, 25);
  EXPECT_TRUE(r.too_near());
  t = 500'000'000;
  look(8.5, 1);
  EXPECT_NEAR(*r.deg(), 6.5, 1e-12);  // one picture says nothing yet
  look(8.5, 4);
  EXPECT_FALSE(r.too_near());
}

}  // namespace
}  // namespace mscal::engine
