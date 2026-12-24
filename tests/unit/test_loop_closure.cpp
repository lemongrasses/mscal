// The three results that hold a mounting, compared round the loop (synthetic: read off a made-up rig, never seen on real data).

#include <gtest/gtest.h>

#include <algorithm>
#include <fstream>

#include "loop_scene.hpp"
#include "mscal/engine/loop_closure.hpp"
#include "mscal/engine/workflow.hpp"

namespace mscal::engine {
namespace {

using namespace mscal::testing;
namespace fs = std::filesystem;

Mounting mounting(const OnRig& of, const OnRig& in) {
  const auto j = held(of, in);
  Mounting m;
  for (std::size_t r = 0; r < 3; ++r) {
    m.t[r] = j["translation"][r].get<double>();
    for (std::size_t c = 0; c < 3; ++c) m.R[r][c] = j["rotation"][r][c].get<double>();
  }
  return m;
}
double apart(const Mounting& a, const Mounting& b) {
  double most = 0;
  for (std::size_t r = 0; r < 3; ++r) {
    most = std::max(most, std::abs(a.t[r] - b.t[r]));
    for (std::size_t c = 0; c < 3; ++c) most = std::max(most, std::abs(a.R[r][c] - b.R[r][c]));
  }
  return most;
}

const Rig kRig;
const Mounting kCi = mounting(kRig.camera, kRig.imu), kLi = mounting(kRig.lidar, kRig.imu), kCl = mounting(kRig.camera, kRig.lidar);

TEST(LoopGap, ThreeThatAgreeHaveNone) {
  const auto g = loop_gap(kCi, kCl, kLi);
  EXPECT_NEAR(g.turn_deg, 0, 1e-9);
  EXPECT_NEAR(g.distance_m, 0, 1e-12);
  const V3 there = kRig.imu.seen(kRig.camera.origin);  // where the camera is for the IMU, by the rig itself
  for (std::size_t i = 0; i < 3; ++i) {
    EXPECT_NEAR(g.direct[i], there[i], 1e-12);
    EXPECT_NEAR(g.through_lidar[i], there[i], 1e-12);
  }
}

// Each held the other way round, and each in the place of another, has to show. On a symmetric rig some of these would pass.
TEST(LoopGap, EveryDirectionAndTheOrderCount) {
  const auto wrong = [](const Mounting& ci, const Mounting& cl, const Mounting& li) {
    const auto g = loop_gap(ci, cl, li);
    EXPECT_GT(g.turn_deg, 5);
    EXPECT_GT(g.distance_m, 0.05);
  };
  wrong(turned_round(kCi), kCl, kLi), wrong(kCi, turned_round(kCl), kLi), wrong(kCi, kCl, turned_round(kLi));
  wrong(kCi, kLi, kCl);  // the two of the way round the LiDAR, in the wrong order
  wrong(kLi, kCl, kCi), wrong(kCl, kCi, kLi);
}

TEST(LoopGap, OnePairTurnedByADegreeGivesThatTurn) {
  for (std::size_t a = 0; a < 3; ++a) {
    SCOPED_TRACE(a);
    const auto camera = kRig.camera.turned(a, 1);  // about its own origin: it stays where it is
    const auto g = loop_gap(mounting(camera, kRig.imu), kCl, kLi);
    EXPECT_NEAR(g.turn_deg, 1, 1e-9);
    EXPECT_NEAR(g.distance_m, 0, 1e-12);
    EXPECT_NEAR(loop_gap(kCi, mounting(camera, kRig.lidar), kLi).turn_deg, 1, 1e-9);
    // The LiDAR turned in one of its two results only: the camera swings round it.
    const auto l = loop_gap(kCi, kCl, mounting(kRig.lidar.turned(a, 1), kRig.imu));
    EXPECT_NEAR(l.turn_deg, 1, 1e-9);
    const V3 from_lidar = kRig.lidar.seen(kRig.camera.origin);
    const double arm = std::hypot(from_lidar[(a + 1) % 3], from_lidar[(a + 2) % 3]);
    EXPECT_NEAR(l.distance_m, 2 * arm * std::sin(0.5 * M_PI / 180), 1e-12);
  }
}

TEST(LoopGap, OnePairMovedGivesThatDistance) {
  for (const V3& by : {V3{0.02, 0, 0}, V3{0, -0.02, 0}, V3{0, 0, 0.02}, V3{0.012, 0, -0.016}}) {
    for (const auto& g : {loop_gap(mounting(kRig.camera.moved(by), kRig.imu), kCl, kLi), loop_gap(kCi, mounting(kRig.camera.moved(by), kRig.lidar), kLi),
                          loop_gap(kCi, kCl, mounting(kRig.lidar.moved(by), kRig.imu))}) {
      EXPECT_NEAR(g.distance_m, 0.02, 1e-12);
      EXPECT_NEAR(g.turn_deg, 0, 1e-9);
    }
  }
  // And which way: the camera of camera + IMU moved along the IMU's own y, the other stays.
  const auto g = loop_gap(mounting(kRig.camera.moved({0.02 * kRig.imu.axes[1][0], 0.02 * kRig.imu.axes[1][1], 0.02 * kRig.imu.axes[1][2]}), kRig.imu), kCl, kLi);
  EXPECT_NEAR(g.direct[1] - g.through_lidar[1], 0.02, 1e-12);
  EXPECT_NEAR(g.direct[0] - g.through_lidar[0], 0, 1e-12);
}

TEST(LoopGap, SmallAndLargeTurnsAreBothRight) {
  for (const double deg : {1e-6, 0.01, 30.0, 90.0, 179.0}) EXPECT_NEAR(loop_gap(mounting(kRig.camera.turned(1, deg), kRig.imu), kCl, kLi).turn_deg, deg, 1e-9) << deg;
}

// What the loop is blind to, as the words say: another place for the LiDAR's own origin and axes, the same in both of its results.
TEST(LoopGap, TheLidarsOwnOriginGoesOut) {
  const auto lidar = kRig.lidar.moved({0.05, -0.1, 0.08}).turned(0, 4);
  const auto g = loop_gap(kCi, mounting(kRig.camera, lidar), mounting(lidar, kRig.imu));
  EXPECT_NEAR(g.turn_deg, 0, 1e-9);
  EXPECT_NEAR(g.distance_m, 0, 1e-12);
}

class Loop : public ::testing::Test {
 protected:
  void SetUp() override {
    root_ = fs::temp_directory_path() / new_id("mscal_loop");
    s_ = loop_scene(root_ / "ws");
  }
  void TearDown() override { s_.e.reset(), fs::remove_all(root_); }
  std::vector<LoopClosure> adopted() { return loop_closures(*s_.e, s_.e->active_slots(false)); }
  LoopClosure only() {
    const auto all = adopted();
    EXPECT_EQ(all.size(), 1u);
    return all.empty() ? LoopClosure{} : all[0];
  }
  static std::string joined(const LoopClosure& c) {
    std::string s = c.sentence;
    for (const auto& n : c.numbers) s += "\n" + n;
    return s;
  }
  static bool says(const LoopClosure& c, const std::string& words) { return joined(c).find(words) != std::string::npos; }
  fs::path root_;
  LoopScene s_;
};

TEST_F(Loop, TheAdoptedOnesAreCompared) {
  EXPECT_TRUE(adopted().empty());
  adopt_from(s_, "camera_imu");
  EXPECT_TRUE(adopted().empty());  // one alone: nothing to say
  adopt_from(s_, "lidar_imu");
  Rig off;
  off.camera = off.camera.turned(0, 1).moved({0, 0.02, 0});
  adopt_from(s_, "lidar_camera", off);
  const auto c = only();
  ASSERT_EQ(c.state, LoopState::Compared);
  EXPECT_NEAR(c.gap->turn_deg, 1, 1e-6);
  EXPECT_NEAR(c.gap->distance_m, 0.02, 1e-9);
  EXPECT_EQ(c.sentence, std::string("The camera from its own result and the camera through the LiDAR are 1.00° and 20.0 mm apart. ") + kLoopMeaning);
  ASSERT_EQ(c.results.size(), 3u);
  // As drawn: each where the rig has it, seen from the IMU, and with its own axes.
  ASSERT_EQ(c.sensors.size(), 3u);
  const std::array<const OnRig*, 3> there{&kRig.lidar, &kRig.camera, &off.camera};
  for (std::size_t k = 0; k < 3; ++k) {
    const V3 place = kRig.imu.seen(there[k]->origin);
    for (std::size_t a = 0; a < 3; ++a) {
      V3 end = there[k]->origin;
      for (std::size_t i = 0; i < 3; ++i) end[i] += there[k]->axes[a][i];
      const V3 tip = kRig.imu.seen(end);
      for (std::size_t i = 0; i < 3; ++i) {
        // Through the LiDAR of its own result, which is where it is, the camera of LiDAR + camera is found.
        EXPECT_NEAR(c.sensors[k].place[i], place[i], 1e-9) << k;
        EXPECT_NEAR(c.sensors[k].axes[a][i], tip[i] - place[i], 1e-9) << k << a;
      }
    }
  }
  EXPECT_TRUE(says(c, "camera + IMU (cam0, imu0): passed its checks, computed 2026-12-20; its two halves differ by 0.31° and 12.1 mm")) << joined(c);
  EXPECT_TRUE(says(c, "LiDAR + IMU (lidar0, imu0): passed its checks, a candidate, computed 2026-12-21; its two halves differ by 0.42° and 18.3 mm")) << joined(c);
  EXPECT_TRUE(says(c, "LiDAR + camera (cam0, lidar0): passed its checks, a candidate, computed 2026-12-22; its standard deviation is 0.05° and 3.4 mm, which is optimistic"))
      << joined(c);
  EXPECT_FALSE(c.limits.empty());
  // t_imu = t_cam + 12.5 ms = t_lidar − 4 ms.
  EXPECT_NEAR(*c.lidar_after_camera_s, 0.0165, 1e-12);
  EXPECT_TRUE(says(c, "Time, worked out and not checked: t_lidar = t_cam +16.5 ms")) << joined(c);
}

// The three parts, along the IMU's axes and from the direct camera to the other.
TEST_F(Loop, TheGapIsGivenInItsParts) {
  Rig off;
  off.camera = off.camera.moved({0.02 * off.imu.axes[2][0], 0.02 * off.imu.axes[2][1], 0.02 * off.imu.axes[2][2]});
  adopt_from(s_, "camera_imu"), adopt_from(s_, "lidar_imu"), adopt_from(s_, "lidar_camera", off);
  const auto c = only();
  const auto line = std::find_if(c.numbers.begin(), c.numbers.end(), [](const auto& n) { return n.rfind("Along the IMU's axes", 0) == 0; });
  ASSERT_NE(line, c.numbers.end());
  EXPECT_NE(line->find("z +20.0 mm"), std::string::npos) << *line;
}

TEST_F(Loop, NothingIsStoredAndNoStandingChanges) {
  adopt_from(s_, "camera_imu"), adopt_from(s_, "lidar_imu"), adopt_from(s_, "lidar_camera");
  const auto files = [&] {
    std::map<std::string, std::string> all;
    for (const auto& f : fs::recursive_directory_iterator(root_ / "ws")) {
      if (!f.is_regular_file()) continue;
      std::ifstream in(f.path(), std::ios::binary);
      all[f.path().string()] = std::string(std::istreambuf_iterator<char>(in), {});
    }
    return all;
  };
  const auto before = files();
  const auto labels = [&] {
    std::vector<std::string> l;
    for (const auto& s : s_.e->active_slots(false)) l.push_back(describe_slot(*s_.e, s).label);
    return l;
  };
  const auto was = labels();
  EXPECT_EQ(only().state, LoopState::Compared);
  EXPECT_EQ(files(), before);
  EXPECT_EQ(labels(), was);
}

TEST_F(Loop, TheThirdIsWorkedOutFromTwoAndSaysSo) {
  const std::map<std::string, Mounting> truth{{"camera_imu", kCi}, {"lidar_imu", kLi}, {"lidar_camera", kCl}};
  for (const auto& [missing, there] : truth) {
    SCOPED_TRACE(missing);
    s_.e.reset();
    s_ = loop_scene(root_ / missing);
    for (const auto& [kind, m] : truth) {
      if (kind != missing) adopt_from(s_, kind);
    }
    const auto c = only();
    EXPECT_EQ(c.state, LoopState::TwoOfThree);
    EXPECT_EQ(c.missing_kind, missing);
    EXPECT_FALSE(c.gap.has_value());
    ASSERT_TRUE(c.worked_out.has_value());
    EXPECT_LT(apart(*c.worked_out, there), 1e-12);
    // Drawn where the rig has them, whichever of the two is the one worked out.
    ASSERT_EQ(c.sensors.size(), 2u);
    for (std::size_t k = 0; k < 2; ++k) {
      const OnRig& on = k == 0 ? kRig.lidar : kRig.camera;
      const V3 place = kRig.imu.seen(on.origin);
      EXPECT_EQ(c.sensors[k].name, k == 0 ? "LiDAR" : "camera");
      EXPECT_EQ(c.sensors[k].worked_out, c.missing_kind == (k == 0 ? "lidar_imu" : "camera_imu"));
      for (std::size_t a = 0; a < 3; ++a) {
        V3 end = on.origin;
        for (std::size_t i = 0; i < 3; ++i) end[i] += on.axes[a][i];
        const V3 tip = kRig.imu.seen(end);
        for (std::size_t i = 0; i < 3; ++i) {
          EXPECT_NEAR(c.sensors[k].place[i], place[i], 1e-9) << c.missing_kind << k;
          EXPECT_NEAR(c.sensors[k].axes[a][i], tip[i] - place[i], 1e-9) << c.missing_kind << k << a;
        }
      }
    }
    EXPECT_TRUE(says(c, "Worked out from the other two, not measured")) << joined(c);
    EXPECT_EQ(c.sentence.rfind("Two of three. No ", 0), 0u) << c.sentence;
    EXPECT_NE(c.sentence.find("worked out from the other two, not measured"), std::string::npos) << c.sentence;
    EXPECT_EQ(c.sentence.find("cannot"), std::string::npos) << c.sentence;
  }
}

TEST_F(Loop, OutOfDateIsSaidBesideTheGap) {
  adopt_from(s_, "camera_imu"), adopt_from(s_, "lidar_camera");
  // Computed with a camera calibration that was replaced since.
  const auto first = in_use(*s_.e, camera_run(s_.cam, "camera_intrinsics.opencv"));
  auto r = rig_run("lidar_imu", {});
  r.sensors = {s_.lidar, s_.imu};
  model::InputBinding b;
  b.name = "intrinsics", b.source = "active", b.slot_key = first.slot_key, b.run_id = first.run_id, b.validation_id = first.validation_id;
  r.inputs = {b};
  in_use(*s_.e, r), in_use(*s_.e, camera_run(s_.cam, "camera_intrinsics.opencv"));
  const auto c = only();
  ASSERT_EQ(c.state, LoopState::Compared);
  EXPECT_NEAR(c.gap->distance_m, 0, 1e-9);
  EXPECT_TRUE(c.results.at(1).out_of_date && !c.results.at(0).out_of_date);
  EXPECT_NE(c.sentence.find("Out of date: LiDAR + IMU."), std::string::npos) << c.sentence;
}

TEST_F(Loop, NoGapWithAResultThatMayNotBeUsed) {
  adopt_from(s_, "camera_imu"), adopt_from(s_, "lidar_imu");
  const auto ev = adopt_from(s_, "lidar_camera");
  const auto run = need(s_.e->store().run(ev.run_id));
  const auto val = need(s_.e->store().validation(ev.validation_id));
  const auto slots = s_.e->active_slots(false);
  const auto of = [&](const std::string& kind) {
    for (const auto& s : slots) {
      if (s.run.kind == kind) return loop_result(*s_.e, s.run, &s.validation, s.issues);
    }
    return LoopResult{};
  };
  const auto ci = of("camera_imu"), li = of("lidar_imu");
  const auto check = [&](const model::Validation* v, const std::vector<SlotIssue>& issues, const std::string& why) {
    const auto c = loop_closure(ci, li, loop_result(*s_.e, run, v, issues));
    EXPECT_EQ(c.state, LoopState::NotUsable) << why;
    EXPECT_FALSE(c.gap.has_value() || c.worked_out.has_value());
    EXPECT_NE(c.sentence.find("The LiDAR + camera result cannot be used: " + why), std::string::npos) << c.sentence;
    EXPECT_EQ(joined(c).find("Gap"), std::string::npos);
  };
  EXPECT_EQ(loop_closure(ci, li, loop_result(*s_.e, run, &val, {})).state, LoopState::Compared);
  auto failed = val;
  failed.outcome = model::Outcome::Failed;
  check(&failed, {}, "did not pass");
  check(&val, {SlotIssue::FailedReevaluation}, "did not pass");
  check(&val, {SlotIssue::NotReevaluated}, "not checked with the limits that now apply");
  check(&val, {SlotIssue::Changed}, "its record was changed after it was sealed");
  check(&val, {SlotIssue::Unreadable}, "cannot be read");
  check(nullptr, {}, "not checked yet");
}

TEST_F(Loop, ARecordThatIsGoneOrChangedGivesNoGap) {
  adopt_from(s_, "camera_imu"), adopt_from(s_, "lidar_imu");
  const auto ev = adopt_from(s_, "lidar_camera");
  fs::path record;
  for (const auto& f : fs::recursive_directory_iterator(root_ / "ws")) {
    if (f.is_regular_file() && f.path().string().find(ev.run_id) != std::string::npos && f.path().extension() == ".json") record = f.path();
  }
  ASSERT_FALSE(record.empty());
  std::ifstream in(record);
  std::string text((std::istreambuf_iterator<char>(in)), {});
  in.close();
  fs::permissions(record, fs::perms::owner_write, fs::perm_options::add);
  const auto at = text.find("2026-12-22");
  ASSERT_NE(at, std::string::npos);
  std::ofstream(record) << text.replace(at, 10, "2026-12-23");
  EXPECT_EQ(only().state, LoopState::NotUsable);
  std::ofstream(record) << "{";
  const auto c = only();
  EXPECT_EQ(c.state, LoopState::NotUsable);
  EXPECT_TRUE(says(c, "LiDAR + camera (cam0, lidar0): cannot be read")) << joined(c);
}

TEST_F(Loop, OnlyWhatBelongsTogether) {
  const std::string cam1 = need(s_.e->add_sensor("cam1", model::SensorRole::Camera)).id, lidar1 = need(s_.e->add_sensor("lidar1", model::SensorRole::Lidar)).id;
  adopt_from(s_, "camera_imu"), adopt_from(s_, "lidar_camera", {}, {cam1, lidar1});
  auto c = only();
  EXPECT_EQ(c.state, LoopState::OtherSensors);
  EXPECT_FALSE(c.gap.has_value() || c.worked_out.has_value());
  EXPECT_TRUE(says(c, "(cam0, imu0)") && says(c, "(cam1, lidar1)")) << joined(c);
  // Two that fit, and a third of another camera: no check, and it is named.
  adopt_from(s_, "lidar_imu");
  c = only();
  EXPECT_EQ(c.state, LoopState::TwoOfThree);
  EXPECT_FALSE(c.gap.has_value());
  EXPECT_TRUE(says(c, "the one in use is of others: LiDAR + camera (cam1, lidar1)")) << joined(c);
  // The right one beside it: one check, of the three that fit.
  adopt_from(s_, "lidar_camera");
  std::size_t compared = 0;
  for (const auto& one : adopted()) compared += one.state == LoopState::Compared;
  EXPECT_EQ(compared, 1u);
}

}  // namespace
}  // namespace mscal::engine
