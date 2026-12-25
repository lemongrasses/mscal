#pragma once

// How much room the picture has for the circle that the guide asks for in step 2 (step2_recipe.hpp). This is for whoever holds the camera. No check, limit or
// verdict reads any of it.

#include <array>
#include <cstdint>
#include <deque>
#include <optional>
#include <utility>

#include "mscal/engine/step2_recipe.hpp"
#include "mscal/model/records.hpp"

namespace mscal::engine {

// Width and height of the print of a board (the task's target) [m]; 0: it cannot be read, or its size is not one.
std::array<double, 2> board_size_m(const model::Json& target);

// How much of its picture a camera needs for a board.
class PictureRoom {
 public:
  // From the result of a camera calibration (Run::result). None: it cannot be read as one.
  static std::optional<PictureRoom> through(const model::Json& result);
  int width() const { return width_; }  // of the pictures it holds for
  int height() const { return height_; }
  // Half of what the picture has beside a board of this size (BoardInPicture::wide, high), up and down or left and right, whichever is less [deg]: how far the view
  // can turn from where the board is in the middle until it meets an edge. Below 0: it does not fit.
  double beside(double wide, double high) const;
  // From how far away a board of this size has that much room [m]; 0: from nowhere.
  double distance_m(const std::array<double, 2>& board_m, double room_deg) const;
  std::array<double, 2> shown_m(double distance_m) const;  // width and height of what the picture shows there
  // The same board from there, straight in front, as shares of the picture's width and height.
  std::array<double, 2> share(const std::array<double, 2>& board_m, double distance_m) const;

 private:
  int width_ = 0, height_ = 0;
  double fx_ = 0, fy_ = 0;             // [px]
  double wide_deg_ = 0, high_deg_ = 0;  // all that the picture shows, through its middle
};

// Where to stand before the board, and what is seen from there. As it stands here it is the guide's example: the rig's camera and a board of 50 cm.
struct GuidePlace {
  // The room that the guide's 2.5 m leave the rig's camera (1920 x 1200, 2410 px) and board (0.496 m): the circle and 1.8 deg to spare. Another lens or board has
  // it from another distance.
  static constexpr double kRoomDeg = recipe::kCircleDeg + 1.8;
  double distance_m = recipe::kStandM;             // to 10 cm, as it is said
  std::array<double, 2> board_m{0.5, 0.5};         // width and height of the print
  std::array<double, 2> board_share{0.25, 0.40};  // the same, of the picture's
  std::array<double, 2> shown_m{1.99, 1.24};       // width and height of all that the picture shows there
  double circle_m = 0.285;                         // the circle's radius on the board
};
// For the camera calibration (Run::result) and the board (the task's target) in use. None: one of them cannot be read, or the board does not fit from anywhere.
std::optional<GuidePlace> guide_place(const model::Json& camera_result, const model::Json& target);

// Whether the circle has room, while pictures come. The lines are a sign's, not a check's limits. On the rig they are at 2.2 and 2.3 m: by geometry alone the
// circle keeps the whole board in 95 % of the pictures from 2.07 m and in 99 % from 2.3 m (docs/evidence/live_signs.md).
class CircleRoom {
 public:
  static constexpr double kTooNearDeg = recipe::kCircleDeg + 1.0, kFarEnoughDeg = recipe::kCircleDeg + 1.3;
  static constexpr std::int64_t kLatelyNs = 5'000'000'000;
  static constexpr std::size_t kLeast = 5;
  // Of every picture, in order and by its own time; `room`: PictureRoom::beside(), none where the board's size is not known.
  void look(std::int64_t t_ns, std::optional<double> room);
  // The middle value of the last five seconds [deg]. None: without a board in all of them, or in fewer than five pictures so far.
  std::optional<double> deg() const { return deg_; }
  bool too_near() const { return too_near_; }

 private:
  std::deque<std::pair<std::int64_t, double>> lately_;
  std::optional<double> deg_;
  bool too_near_ = false;
};

}  // namespace mscal::engine
