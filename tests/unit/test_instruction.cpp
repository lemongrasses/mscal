// The name of what is asked for goes with its sentence in every case the verdicts know, and every sentence is word for word what the
// page and `mscal collect` say.

#include <gtest/gtest.h>

#include <functional>
#include <map>
#include <set>

#include "mscal/engine/collect.hpp"

namespace mscal::engine {
namespace {

const TrialFit kGood{24, true, 8.0, 0.3};
std::set<Ask> seen;

void expect(const CollectVerdict& v, Ask ask, const std::string& words) {
  EXPECT_EQ(static_cast<int>(v.ask.ask), static_cast<int>(ask)) << v.next;
  EXPECT_EQ(v.next, words);
  EXPECT_EQ(sentence(v.ask), v.next);
  seen.insert(ask);
}

void camera() {
  CaptureCoverage c;
  c.x = c.y = c.size = c.skew = 1, c.accepted = 30;
  RadialReach r;
  r.width = 640, r.height = 480, r.centre_x = 322, r.centre_y = 238;
  r.state = RadialReach::State::Tolerated, r.area_px = 400, r.cell_px = 80, r.supported_px = 325, r.spare_px = 325, r.covered = 0.8;
  r.quarter_px = {330, 340, 350, 345};
  const auto now = [&] { return judge_intrinsics(c, r, kGood); };
  expect(judge_intrinsics({}, {}, {}), Ask::ShowBoard, "Show the whole board to the camera and hold it still for a moment.");
  expect(now(), Ask::PressCompute, "Press Compute.");
  expect(judge_intrinsics(c, r, {24, true, 3.0, 0.3}), Ask::TiltMore, "Tilt the board more: turn its left side, then its top, 20 to 40 degrees away from you.");
  expect(judge_intrinsics(c, r, {24, true, 8.0, 1.4}), Ask::CheckBoard, "The pictures do not fit together: check the board in Settings.");
  CollectVerdict other;  // CaptureSession::other_board() instead of the verdict's own
  other.ask = {Ask::OtherBoard}, other.ask.in_view = {9, 8}, other.ask.set = {9, 9}, other.next = sentence(other.ask);
  expect(other, Ask::OtherBoard, "The board in the pictures has 9 × 8 inner corners (10 × 9 squares), not 9 × 9: correct the board in Settings.");
  RadialReach twice = r;
  twice.visits = {3, 3, 3, 3}, twice.support_visits = 9;
  expect(judge_intrinsics_live(c, twice, twice, kGood, {}, false, false), Ask::HoldOn, "Nearly there: hold on while the newest pictures are checked.");

  c.accepted = 12;  // of 15: something is still asked for
  expect(now(), Ask::MorePlaces, "Keep going: show the board in a few more places.");
  c.size = 0.5;
  expect(now(), Ask::Closer, "Bring the board closer, until it nearly fills the picture.");
  c.size = 1;
  const auto side = [&](double CaptureCoverage::*share, double CaptureCoverage::*lo, double CaptureCoverage::*hi, double from, double to, Side s, const char* words) {
    CaptureCoverage part = c;
    part.*share = 0.5, part.*lo = from, part.*hi = to;
    const auto v = judge_intrinsics(part, r, kGood);
    expect(v, Ask::ToSide, std::string("Move the board to the ") + words + " of the picture.");
    EXPECT_EQ(v.ask.side, s);
  };
  side(&CaptureCoverage::x, &CaptureCoverage::x_min, &CaptureCoverage::x_max, 0.3, 0.8, Side::Left, "far left");
  side(&CaptureCoverage::x, &CaptureCoverage::x_min, &CaptureCoverage::x_max, 0.2, 0.7, Side::Right, "far right");
  side(&CaptureCoverage::y, &CaptureCoverage::y_min, &CaptureCoverage::y_max, 0.3, 0.8, Side::Top, "top");
  side(&CaptureCoverage::y, &CaptureCoverage::y_min, &CaptureCoverage::y_max, 0.2, 0.7, Side::Bottom, "bottom");

  const char* corner[4] = {"top left", "top right", "bottom right", "bottom left"};
  for (std::size_t q = 0; q < 4; ++q) {
    const int at = static_cast<int>(q);
    const auto here = [&](const CollectVerdict& v) {
      EXPECT_EQ(v.ask.corner, at);
      EXPECT_EQ(v.corner, at) << "the arrow goes elsewhere";
    };
    RadialReach far = r;
    far.state = RadialReach::State::Short, far.supported_px = 300, far.quarter_px[q] = 150;
    auto v = judge_intrinsics(c, far, kGood);
    expect(v, Ask::IntoCorner, std::string("Bring the board right into the ") + corner[q] + " corner of the picture."), here(v);
    r.visits = {3, 3, 3, 3}, r.support_visits = 9, r.visits[q] = 0;
    v = now();
    expect(v, Ask::IntoCornerToo, std::string("Bring the board right into the ") + corner[q] + " corner too."), here(v);
    r.visits[q] = 1;
    v = now();
    expect(v, Ask::CornerOnceMore, std::string("Bring the board into the ") + corner[q] + " corner once more, tilted another way."), here(v);

    // A picture refused there, as like one taken before.
    const double sx = q == 1 || q == 2 ? 1 : -1, sy = q >= 2 ? 1 : -1;
    const auto refused = [&](double px) {
      CaptureFrame f;
      f.detected = true, f.corners = {{static_cast<float>(r.centre_x + 0.8 * sx * px), static_cast<float>(r.centre_y + 0.6 * sy * px)}};
      return f;
    };
    auto there = v;
    ASSERT_TRUE(ask_for_another_pose(there, refused(321)));
    expect(there, Ask::TiltHere, "Tilt the board differently here: a picture like this one is taken already.");
    auto nearly = v;
    ASSERT_TRUE(ask_for_another_pose(nearly, refused(300)));  // 20 px of 640 short
    expect(nearly, Ask::FurtherInCorner, std::string("Further into the ") + corner[q] +
           " corner, by about 4 % of the picture's width, and tilt the board another way: a picture like this one is taken already.");
    EXPECT_EQ(nearly.ask.corner, at);
  }

  // The advice beside ENOUGH is the same sentence.
  c.accepted = 30, r.visits = {0, 3, 3, 3};
  const auto v = now();
  ASSERT_EQ(v.notes.size(), 1u);
  EXPECT_EQ(v.notes[0], "For an even better result: " + sentence({Ask::IntoCornerToo, 0}));
}

void camera_imu() {
  CameraImuCaptureStatus s;
  s.rate_rms = {0.5, 0.5, 0.5}, s.excitation = {0.4, 0.4, 0.5};
  s.imu_pairs = 90, s.imu_support = 1, s.overlap_s = 70, s.intrinsics_adopted = true, s.accel_dynamic_rms = 1, s.enough = true;
  expect(judge_camera_imu(s, 0), Ask::PointAtBoard, "Keep the board fixed and point the camera at it.");
  s.frames_seen = 100, s.frames_detected = s.frames_in_area = 90;
  expect(judge_camera_imu(s, 70), Ask::PressCompute, "Press Compute.");
  expect(judge_camera_imu(s, 30), Ask::KeepTurning, "Good. Keep turning about every axis until the time is full.");
  // Turned but hardly pushed: ENOUGH all the same, with a note and the name of what it is about.
  for (const double accel : {0.1, 1.0}) {
    auto o = s;
    o.accel_dynamic_rms = accel;
    const auto v = judge_camera_imu(o, 70), early = judge_camera_imu(o, 30);
    EXPECT_TRUE(v.enough);
    EXPECT_EQ(v.notes.size(), accel < 0.2 ? 1u : 0u);
    EXPECT_EQ(static_cast<int>(v.short_of), static_cast<int>(accel < 0.2 ? Missing::Pushing : Missing::Nothing));
    EXPECT_EQ(static_cast<int>(early.short_of), static_cast<int>(Missing::Nothing));
  }
  const auto but = [&](const std::function<void(CameraImuCaptureStatus&)>& change) {
    auto other = s;
    change(other);
    return judge_camera_imu(other, 70);
  };
  expect(but([](auto& o) { o.frames_in_area = 30; }), Ask::KeepBoardInMiddle, "Keep the board in the middle of the picture while you turn the rig.");
  expect(but([](auto& o) { o.imu_support = 0.2; }), Ask::ImuBreaksOff,
         "The IMU's data keeps breaking off. Stop, check its cable and driver, close other programs and collect again.");
  expect(but([](auto& o) { o.imu_pairs = 10, o.imu_support = 0.2; }), Ask::MoreWithoutGaps, "Keep going: the IMU's data broke off, more of it without a gap is needed.");
  expect(but([](auto& o) { o.enough = false, o.overlap_s = 0; }), Ask::TimesApart, "Camera and IMU times do not overlap.");
  expect(but([](auto& o) { o.enough = false; }), Ask::SeeBoardMore, "Keep going: the board must be seen in more pictures.");
  expect(but([](auto& o) { o.intrinsics_adopted = false; }), Ask::CameraFirst, "Stop here and calibrate the camera first: only then can the turning be counted.");
  expect(but([](auto& o) { o.excitation[0] = 0.05; }), Ask::OneAxisAtATime, "Turn about one axis at a time: first one, then the next.");
  expect(but([](auto& o) { o.camera_unsure = true; }), Ask::CameraClockChecked, "Nearly there: keep turning while the camera's clock is checked.");
  expect(but([](auto& o) { o.imu_unsure = true; }), Ask::ImuClockChecked, "Nearly there: keep turning while the IMU's clock is checked.");
  const auto after_enough = [&](bool camera, bool imu) {
    auto o = s;
    o.camera_unsure = camera, o.imu_unsure = imu;
    return judge_camera_imu(o, 70, true);
  };
  expect(after_enough(true, false), Ask::CameraClockCheckedStill, "Keep turning about 10 s more while the camera's clock is checked, then press Compute.");
  expect(after_enough(false, true), Ask::ImuClockCheckedStill, "Keep turning about 10 s more while the IMU's clock is checked, then press Compute.");
  expect(after_enough(true, true), Ask::CameraClockCheckedStill, "Keep turning about 10 s more while the camera's clock is checked, then press Compute.");
  expect(after_enough(false, false), Ask::PressCompute, "Press Compute.");
  for (const bool camera_fails : {true, false}) {
    auto ran = s;
    ran.camera_clock.timed_by = "ros_header", ran.imu_clock.timed_by = "own";
    auto failed = ran;
    (camera_fails ? failed.camera_clock : failed.imu_clock).timed_by = "arrival";
    failed.as_the_run = true, failed.pairs_looked_at = 80, failed.correlation = 0.3;
    ClockWatch watch;
    auto v = judge_camera_imu(ran, 70);
    watch.watch(ran, false, v);
    EXPECT_TRUE(v.enough);
    v = judge_camera_imu(failed, 70, true);
    watch.watch(failed, true, v);
    expect(v, camera_fails ? Ask::CameraClockFailed : Ask::ImuClockFailed,
           std::string(camera_fails ? "The camera's" : "The IMU's") + " clock failed, so ENOUGH is taken back. Keep turning until it returns, or stop and collect again.");
  }
  const auto differ = [](double correlation) { return [=](CameraImuCaptureStatus& o) { o.as_the_run = true, o.pairs_looked_at = 80, o.correlation = correlation; }; };
  expect(but(differ(0.3)), Ask::NotTheSameMotion,
         "The camera and the IMU do not show the same motion. Check that both are fixed to this rig, and that the right camera and the right IMU are chosen in Settings.");
  expect(but(differ(0.7)), Ask::AgreeTooLittle,
         "The board's motion and the IMU's agree too little. Collect again. Keep the whole board in the picture all the time: turn less far, or step back.");
  // A clock that failed is named instead. Below 0.5 it is still another motion: a clock alone does not do that.
  const auto fails = [&](const char* camera, const char* imu, double correlation) {
    return but([&](auto& o) {
      differ(correlation)(o);
      if (*camera) o.camera_clock.timed_by = "arrival", o.camera_clock.failed = true, o.camera_clock.reason = camera;
      if (*imu) o.imu_clock.timed_by = "arrival", o.imu_clock.failed = true, o.imu_clock.reason = imu;
    });
  };
  const std::string little = ", which is less exact, and the board's motion and the IMU's agree too little. Collect again.";
  expect(fails("its clock jumps", "", 0.8), Ask::AgreeTooLittleByArrival, "The camera was timed by arrival (its clock jumps)" + little);
  expect(fails("", "its ROS stamp stands still", 0.8), Ask::AgreeTooLittleByArrival, "The IMU was timed by arrival (its ROS stamp stands still)" + little);
  expect(fails("its clock jumps", "its clock stands still", 0.8), Ask::AgreeTooLittleByArrival,
         "The camera (its clock jumps) and the IMU (its clock stands still) were timed by arrival" + little);
  expect(fails("its clock jumps", "", 0.3), Ask::NotTheSameMotion,
         "The camera and the IMU do not show the same motion. Check that both are fixed to this rig, and that the right camera and the right IMU are chosen in Settings.");
  expect(fails("its clock jumps", "", 0.92), Ask::PressCompute, "Press Compute.");

  const char* axis[3] = {"x", "y", "z"};
  const std::pair<RigTurn, const char*> turns[4] = {{RigTurn::Unknown, ""}, {RigTurn::Nod, ": nod it up and down"},
                                                    {RigTurn::LeftRight, ": turn it left and right"}, {RigTurn::SidewaysTilt, ": tilt it sideways"}};
  for (std::size_t a = 0; a < 3; ++a) {
    for (const auto& [turn, on_the_rig] : turns) {
      for (const bool lost : {false, true}) {
        const RigTurn t = turn;
        const auto v = but([&](auto& o) { o.rate_rms[a] = o.excitation[0] = 0.05, o.turn[a] = t, o.fast_turns_lost = lost; });
        // The board is lost in fast turning: less far and as quick, never slower or longer. While it is not known which turn an axis is, the same without a
        // name for it: two of the three are such turns. The third, the sideways tilt, hardly takes the board out of the picture: once it is known, more is asked.
        if (lost && t != RigTurn::SidewaysTilt) {
          expect(v, Ask::TurnLessFar, std::string("Turn the rig less far about the IMU's ") + axis[a] + " axis, but keep it quick" + (*on_the_rig ? on_the_rig + std::string(", ") : ": ") +
                                          "there and back in a little over a second, with the whole board in the picture.");
        } else {
          expect(v, Ask::TurnMore, std::string("Turn the rig back and forth more about the IMU's ") + axis[a] + " axis" + on_the_rig + ".");
        }
        EXPECT_EQ(v.ask.axis, static_cast<int>(a));
        ASSERT_TRUE(v.turns.has_value());
        EXPECT_EQ(v.turns->next, v.ask.axis);
        EXPECT_EQ(static_cast<int>(v.ask.turn), static_cast<int>(t));
      }
    }
  }
}

void lidar_imu() {
  LidarImuCaptureStatus s;
  expect(judge_lidar_imu(s), Ask::PointAtWalls, "Point the LiDAR at walls and corners and start turning the rig.");
  s.scans = 80, s.scan_index = 79, s.pairs = 60, s.overlap_s = 8, s.enough = true;
  s.rate_rms = {0.5, 0.5, 0.5}, s.excitation = {0.4, 0.45, 0.5}, s.angular_acceleration = {0.5, 0.6, 0.7};
  expect(judge_lidar_imu(s), Ask::PressCompute, "Press Compute.");
  const auto but = [&](const std::function<void(LidarImuCaptureStatus&)>& change) {
    auto other = s;
    change(other);
    return judge_lidar_imu(other);
  };
  expect(but([](auto& o) { o.clocks_known = false; }), Ask::NoTimes, "The IMU or the scans have no times of their own: LiDAR and IMU cannot be matched.");
  expect(but([](auto& o) { o.overlap_s = 0; }), Ask::LidarTimesApart, "LiDAR and IMU times do not overlap.");
  expect(but([](auto& o) { o.gap_pairs = 600; }), Ask::ImuBreaksOff,
         "The IMU's data keeps breaking off. Stop, check its cable and driver, close other programs and collect again.");
  expect(but([](auto& o) { o.pairs = 0; }), Ask::KeepMoving, "Keep the rig moving: no scan has IMU data around it yet.");
  expect(but([](auto& o) { o.rate_rms[1] = o.excitation[0] = 0.05; }), Ask::TurnFaster, "Turn the rig back and forth faster about the IMU's y axis.");
  expect(but([](auto& o) { o.excitation[0] = 0.05; }), Ask::OneAxisAtATime, "Turn about one axis at a time: first one, then the next.");
  expect(but([](auto& o) { o.angular_acceleration[0] = 0.05; }), Ask::ChangeSpeed, "Change more often how fast and which way you turn: start and stop the turns.");
  expect(but([](auto& o) { o.pairs = 30, o.enough = false; }), Ask::KeepTurningForScans, "Good. Keep turning until there are enough scans.");
  expect(but([](auto& o) { o.enough = false; }), Ask::MoreScansWithoutGaps, "Keep going: more scans with IMU data without a gap are needed.");
}

TEST(Instruction, EverySentenceHasItsName) {
  seen.clear();
  camera(), camera_imu(), lidar_imu();
  // Every name was asked for once, so that none stands there without a case.
  for (int a = 0; a <= static_cast<int>(Ask::CameraFirst); ++a) {
    const auto ask = static_cast<Ask>(a);
    const bool words_only = ask == Ask::Other || ask == Ask::MoveAlongAxes;
    EXPECT_EQ(sentence({ask}).empty(), words_only) << a;
    EXPECT_EQ(seen.count(ask), words_only ? 0u : 1u) << a;
  }
  // What is missing has a name only where moving the board or the rig, or the data itself, is the matter.
  const std::map<Ask, Missing> missing{{Ask::TiltMore, Missing::Tilt}, {Ask::IntoCorner, Missing::Corners}, {Ask::IntoCornerToo, Missing::Corners},
      {Ask::CornerOnceMore, Missing::Corners}, {Ask::FurtherInCorner, Missing::Corners}, {Ask::MorePlaces, Missing::Area}, {Ask::CheckBoard, Missing::BoardThatFits},
      {Ask::TurnMore, Missing::Turning}, {Ask::TurnLessFar, Missing::Turning}, {Ask::TurnFaster, Missing::Turning}, {Ask::MoveAlongAxes, Missing::Pushing},
      {Ask::ImuBreaksOff, Missing::ImuWithoutGaps}, {Ask::MoreWithoutGaps, Missing::ImuWithoutGaps}, {Ask::MoreScansWithoutGaps, Missing::ImuWithoutGaps},
      {Ask::TimesApart, Missing::CommonTime}, {Ask::LidarTimesApart, Missing::CommonTime}, {Ask::AgreeTooLittle, Missing::WholeBoard}};
  for (int a = 0; a <= static_cast<int>(Ask::CameraFirst); ++a) {
    const auto it = missing.find(static_cast<Ask>(a));
    EXPECT_EQ(static_cast<int>(missing_of(static_cast<Ask>(a))), static_cast<int>(it == missing.end() ? Missing::Nothing : it->second)) << a;
  }
  // Nothing said: no picture either.
  EXPECT_EQ(static_cast<int>(CollectVerdict().ask.ask), static_cast<int>(Ask::Other));
}

}  // namespace
}  // namespace mscal::engine
