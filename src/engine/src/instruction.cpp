#include "mscal/engine/instruction.hpp"

namespace mscal::engine {
namespace {

std::string corner_of(const Instruction& i) {
  const char* corner[4] = {"top left", "top right", "bottom right", "bottom left"};
  return corner[i.corner.value_or(0) & 3];
}

std::string axis_of(const Instruction& i) {
  const char* axis[3] = {"x", "y", "z"};
  return std::string(axis[i.axis.value_or(0) % 3]) + " axis";
}

std::string side_of(const Instruction& i) {
  switch (i.side.value_or(Side::Left)) {
    case Side::Left: return "far left";
    case Side::Right: return "far right";
    case Side::Top: return "top";
    case Side::Bottom: return "bottom";
  }
  return {};
}

std::string inner_corners(const InnerCorners& c, int more = 0) { return std::to_string(c.rows + more) + " × " + std::to_string(c.cols + more); }

const char* on_the_rig(RigTurn t) {
  switch (t) {
    case RigTurn::Nod: return ": nod it up and down";
    case RigTurn::LeftRight: return ": turn it left and right";
    case RigTurn::SidewaysTilt: return ": tilt it sideways";
    case RigTurn::Unknown: break;
  }
  return "";
}

}  // namespace

std::string by_arrival(const std::string& camera, const std::string& imu, bool collecting) {
  if (!camera.empty() && !imu.empty()) {
    return "The camera (" + camera + ") and the IMU (" + imu + ") " + (collecting ? "are timed by arrival now" : "were timed by arrival");
  }
  return std::string("The ") + (camera.empty() ? "IMU " : "camera ") + (collecting ? "is timed by arrival now (" : "was timed by arrival (") + (camera.empty() ? imu : camera) + ")";
}

Missing missing_of(Ask ask) {
  switch (ask) {
    case Ask::TiltMore: return Missing::Tilt;
    case Ask::IntoCorner:
    case Ask::IntoCornerToo:
    case Ask::CornerOnceMore:
    case Ask::FurtherInCorner: return Missing::Corners;
    case Ask::MorePlaces: return Missing::Area;
    case Ask::CheckBoard: return Missing::BoardThatFits;
    case Ask::TurnMore:
    case Ask::TurnLessFar:
    case Ask::TurnFaster: return Missing::Turning;
    case Ask::MoveAlongAxes: return Missing::Pushing;
    case Ask::ImuBreaksOff:
    case Ask::MoreWithoutGaps:
    case Ask::MoreScansWithoutGaps: return Missing::ImuWithoutGaps;
    case Ask::TimesApart:
    case Ask::LidarTimesApart: return Missing::CommonTime;
    case Ask::AgreeTooLittle: return Missing::WholeBoard;
    default: return Missing::Nothing;
  }
}

// Without a default: a new name without its sentence is a compile error (-Wswitch).
std::string sentence(const Instruction& i) {
  switch (i.ask) {
    case Ask::Other:
    case Ask::MoveAlongAxes: return {};
    case Ask::PressCompute: return "Press Compute.";
    case Ask::ShowBoard: return "Show the whole board to the camera and hold it still for a moment.";
    case Ask::TiltMore: return "Tilt the board more: turn its left side, then its top, 20 to 40 degrees away from you.";
    case Ask::IntoCorner: return "Bring the board right into the " + corner_of(i) + " corner of the picture.";
    case Ask::IntoCornerToo: return "Bring the board right into the " + corner_of(i) + " corner too.";
    case Ask::CornerOnceMore: return "Bring the board into the " + corner_of(i) + " corner once more, tilted another way.";
    case Ask::FurtherInCorner:
      return "Further into the " + corner_of(i) + " corner, by about " + std::to_string(i.percent) +
             " % of the picture's width, and tilt the board another way: a picture like this one is taken already.";
    case Ask::TiltHere: return "Tilt the board differently here: a picture like this one is taken already.";
    case Ask::Closer: return "Bring the board closer, until it nearly fills the picture.";
    case Ask::ToSide: return "Move the board to the " + side_of(i) + " of the picture.";
    case Ask::MorePlaces: return "Keep going: show the board in a few more places.";
    case Ask::HoldOn: return "Nearly there: hold on while the newest pictures are checked.";
    case Ask::CheckBoard: return "The pictures do not fit together: check the board in Settings.";
    case Ask::OtherBoard:
      return "The board in the pictures has " + inner_corners(i.in_view) + " inner corners (" + inner_corners(i.in_view, 1) + " squares), not " +
             inner_corners(i.set) + ": correct the board in Settings.";
    case Ask::PointAtBoard: return "Keep the board fixed and point the camera at it.";
    case Ask::PointAtWalls: return "Point the LiDAR at walls and corners and start turning the rig.";
    case Ask::KeepBoardInMiddle: return "Keep the board in the middle of the picture while you turn the rig.";
    case Ask::TurnMore: return "Turn the rig back and forth more about the IMU's " + axis_of(i) + on_the_rig(i.turn) + ".";
    case Ask::TurnLessFar:
      return "Turn the rig less far about the IMU's " + axis_of(i) + ", but keep it quick" + (i.turn == RigTurn::Unknown ? ": " : std::string(on_the_rig(i.turn)) + ", ") +
             "there and back in a little over a second, with the whole board in the picture.";
    case Ask::TurnFaster: return "Turn the rig back and forth faster about the IMU's " + axis_of(i) + ".";
    case Ask::OneAxisAtATime: return "Turn about one axis at a time: first one, then the next.";
    case Ask::ChangeSpeed: return "Change more often how fast and which way you turn: start and stop the turns.";
    case Ask::KeepTurning: return "Good. Keep turning about every axis until the time is full.";
    case Ask::KeepTurningForScans: return "Good. Keep turning until there are enough scans.";
    case Ask::KeepMoving: return "Keep the rig moving: no scan has IMU data around it yet.";
    case Ask::SeeBoardMore: return "Keep going: the board must be seen in more pictures.";
    case Ask::MoreWithoutGaps: return "Keep going: the IMU's data broke off, more of it without a gap is needed.";
    case Ask::MoreScansWithoutGaps: return "Keep going: more scans with IMU data without a gap are needed.";
    case Ask::ImuBreaksOff: return "The IMU's data keeps breaking off. Stop, check its cable and driver, close other programs and collect again.";
    case Ask::NotTheSameMotion:
      return "The camera and the IMU do not show the same motion. Check that both are fixed to this rig, and that the right camera and the right IMU are chosen in Settings.";
    case Ask::AgreeTooLittle:
      return "The board's motion and the IMU's agree too little. Collect again. Keep the whole board in the picture all the time: turn less far, or step back.";
    case Ask::AgreeTooLittleByArrival:
      return by_arrival(i.camera_clock, i.imu_clock, false) + ", which is less exact, and the board's motion and the IMU's agree too little. Collect again.";
    case Ask::TimesApart: return "Camera and IMU times do not overlap.";
    case Ask::LidarTimesApart: return "LiDAR and IMU times do not overlap.";
    case Ask::NoTimes: return "The IMU or the scans have no times of their own: LiDAR and IMU cannot be matched.";
    case Ask::CameraClockFailed: return "The camera's clock failed, so ENOUGH is taken back. Keep turning until it returns, or stop and collect again.";
    case Ask::ImuClockFailed: return "The IMU's clock failed, so ENOUGH is taken back. Keep turning until it returns, or stop and collect again.";
    case Ask::CameraClockChecked: return "Nearly there: keep turning while the camera's clock is checked.";
    case Ask::ImuClockChecked: return "Nearly there: keep turning while the IMU's clock is checked.";
    case Ask::CameraClockCheckedStill: return "Keep turning about 10 s more while the camera's clock is checked, then press Compute.";
    case Ask::ImuClockCheckedStill: return "Keep turning about 10 s more while the IMU's clock is checked, then press Compute.";
    case Ask::CameraFirst: return "Stop here and calibrate the camera first: only then can the turning be counted.";
  }
  return {};
}

}  // namespace mscal::engine
