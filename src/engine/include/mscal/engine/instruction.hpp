#pragma once

// What the user is asked to do, as a name beside the sentence, so that a page can draw it without reading the words
// (docs/direction.md, rules 2 and 6). It says no more than the sentence does: it measures and decides nothing, and is not stored.

#include <optional>
#include <string>

namespace mscal::engine {

// What a turn about one of the IMU's axes is for somebody who holds the rig and looks where the camera looks.
enum class RigTurn { Unknown, Nod, LeftRight, SidewaysTilt };

enum class Ask {
  Other,  // no picture for this one: the words are shown
  PressCompute,
  // Camera: the board is moved.
  ShowBoard,        // whole, and held still
  TiltMore,         // its left side away, then its top
  IntoCorner,       // `corner`
  IntoCornerToo,    // `corner`, where it has not been
  CornerOnceMore,   // `corner`, tilted another way
  FurtherInCorner,  // `corner`, by `percent` of the picture's width, tilted another way
  TiltHere,         // where it is: a picture like this one is taken
  Closer,
  ToSide,  // `side`
  MorePlaces,
  HoldOn,  // the newest pictures are being checked
  CheckBoard,
  OtherBoard,  // a checkerboard of `in_view` inner corners is in the pictures, not one of `set`
  // Camera + IMU, LiDAR + IMU: the rig is moved.
  PointAtBoard,
  PointAtWalls,
  KeepBoardInMiddle,
  TurnMore,    // about `axis`, on the rig `turn`
  TurnLessFar,  // the same, less far and as quick: the board is lost in fast turning (docs/evidence/turning_words.md)
  TurnFaster,  // about `axis`
  OneAxisAtATime,
  ChangeSpeed,    // start and stop the turns
  MoveAlongAxes,  // push the rig, not only turn it
  KeepTurning,    // until the time is full
  KeepTurningForScans,
  KeepMoving,
  SeeBoardMore,
  MoreWithoutGaps,
  MoreScansWithoutGaps,
  // Something is not right; moving on does not mend it.
  ImuBreaksOff,
  NotTheSameMotion,
  AgreeTooLittle,
  AgreeTooLittleByArrival,  // the same when a sensor's clock failed: that is named, not how the rig was turned
  TimesApart,
  LidarTimesApart,
  NoTimes,
  CameraClockFailed,  // ENOUGH is taken back for that
  ImuClockFailed,
  CameraClockChecked,  // ENOUGH waits for it: keep turning
  ImuClockChecked,
  CameraClockCheckedStill,  // the same after ENOUGH was said, which stays
  ImuClockCheckedStill,
  CameraFirst,
};

enum class Side { Left, Right, Top, Bottom };

// Inner corners of a checkerboard, as they are set: one less than its squares, each way.
struct InnerCorners {
  int rows = 0, cols = 0;
};

struct Instruction {
  Ask ask = Ask::Other;
  std::optional<int> corner{};  // top left, top right, bottom right, bottom left: as RadialReach::quarter_px counts them
  std::optional<Side> side{};
  std::optional<int> axis{};  // of the IMU: 0 x, 1 y, 2 z
  RigTurn turn = RigTurn::Unknown;
  int percent = 0;
  std::string camera_clock{}, imu_clock{};  // why the stream is timed by arrival (data::StreamClock::reason); "": its clock did not fail
  InnerCorners in_view{}, set{};
};

// What a recording or a result is short of, by one name for each reason, so that it can be drawn with that part marked. Nothing: there is no
// drawing for it, the words are shown. Not stored, as Ask.
enum class Missing {
  Nothing,
  Tilt,            // of the board
  Corners,         // of the picture
  Area,            // of the picture
  BoardThatFits,   // its size as in Settings, and flat
  FlatBoard,
  Turning,         // about the IMU's axes
  Pushing,         // along them
  ImuWithoutGaps,
  CommonTime,      // of the two sensors
  WholeBoard,      // in every picture: seen in part it spoils what is known of the camera's motion
};
// Of what is asked for after Stop.
Missing missing_of(Ask ask);

// The one sentence for it, as the page and `mscal collect` say it. "" for Other, and for MoveAlongAxes, which so far is only a hint
// beside a recording and has its own words there.
std::string sentence(const Instruction& i);

// "The camera <is> timed by arrival<now> (its clock jumps)", or of both. At least one reason is given.
std::string by_arrival(const std::string& camera_clock, const std::string& imu_clock, bool collecting);

}  // namespace mscal::engine
