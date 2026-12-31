// Two focal lengths of step 1 compared (KI-63), on made-up results. It is advice: what it says of two that agree is tested as well.

#include <gtest/gtest.h>

#include <functional>
#include <map>

#include "focal_scene.hpp"
#include "mscal/engine/focal_twice.hpp"

namespace mscal::engine {
namespace {

using namespace mscal::testing;
using State = FocalTwice::State;
namespace fs = std::filesystem;

std::optional<FocalTwice> both(const MadeUpLens& a, const MadeUpLens& b, bool other_board = false) { return focal_twice(lens_result(a), lens_result(b), other_board); }
MadeUpLens lens(double fx, double fy) {
  MadeUpLens l;
  l.fx = fx, l.fy = fy;
  return l;
}

TEST(FocalTwice, TheLimitIsAShareOfTheFocalLengthSoItHoldsForAnotherLens) {
  EXPECT_NEAR(both(lens(2400, 2400), lens(2400, 2400))->limit_px, 9.6, 1e-9);  // the rig's: about 10 px
  EXPECT_NEAR(both(lens(500, 500), lens(500, 500))->limit_px, 2, 1e-9);
  for (const double f : {500.0, 2400.0}) {
    EXPECT_EQ(both(lens(f, f), lens(1.0039 * f, f))->state, State::Near);
    EXPECT_EQ(both(lens(f, f), lens(1.0041 * f, f))->state, State::Far);
    EXPECT_EQ(both(lens(1.0041 * f, f), lens(f, f))->state, State::Far);
  }
}

// An average would hide it when one goes up and the other down.
TEST(FocalTwice, TheOneOfFxAndFyThatDiffersMoreCounts) {
  const auto y = both(lens(2410, 2425), lens(2411, 2400));
  ASSERT_TRUE(y);
  EXPECT_DOUBLE_EQ(y->this_px, 2425);
  EXPECT_DOUBLE_EQ(y->other_px, 2400);
  EXPECT_DOUBLE_EQ(y->apart_px, 25);
  EXPECT_EQ(both(lens(2420, 2380), lens(2400, 2400))->state, State::Far);
}

TEST(FocalTwice, WhatItSaysAndNeverThatAResultIsConfirmed) {
  const auto near = both(lens(2410.4, 2410), lens(2405.2, 2406)), far = both(lens(2410.4, 2410), lens(2383.1, 2384)), boards = both(lens(2410.4, 2410), lens(2383.1, 2384), true);
  EXPECT_EQ(near->title, "Focal length: 5.2 px apart");
  EXPECT_EQ(near->advice, "No proof that it is right: two recordings can share a fault.");
  EXPECT_EQ(far->title, "Focal length: 27.3 px apart");
  EXPECT_EQ(far->advice, "More than 9.6 px: at least one of the two is off. Record step 1 again.");
  EXPECT_EQ(boards->advice, "More than 9.6 px, but the boards differ too. Record step 1 again with the same board and compare.");
  for (const auto& f : {near, far, boards}) {
    ASSERT_FALSE(f->details.empty());
    EXPECT_NE(f->details.back().find("Calculated, not measured"), std::string::npos);
    std::string all = f->title + f->advice;
    for (const auto& d : f->details) all += d;
    for (const char* never : {"onfirm", "agree", "correct", "✓"}) EXPECT_EQ(all.find(never), std::string::npos) << never;
  }
}

TEST(FocalTwice, AnotherPictureSizeOrLensModelIsNotSubtracted) {
  MadeUpLens a, half, other;
  half.width = 960, half.height = 600, half.fx = half.fy = 1205;
  other.model = "pinhole-equi";
  const auto size = both(a, half), model = both(a, other);
  EXPECT_EQ(size->state, State::OtherSize);
  EXPECT_EQ(size->advice, "The pictures are 1920 × 1200 here and were 960 × 600 then.");
  EXPECT_EQ(model->state, State::OtherModel);
  EXPECT_EQ(model->advice, "The lens model is pinhole-radtan here and was pinhole-equi then.");
  for (const auto& f : {size, model}) {
    EXPECT_EQ(f->apart_px, 0);
    EXPECT_EQ(f->title, "Focal length: cannot be compared");
  }
  EXPECT_FALSE(focal_twice(lens_result(a), Json::object()));
  EXPECT_FALSE(focal_twice(Json(), lens_result(a)));
}

class FocalOfAFolder : public ::testing::Test {
 protected:
  void SetUp() override {
    root_ = fs::temp_directory_path() / new_id("mscal_focal");
    e_ = stored(Engine::create_workspace(root_ / "ws", "ws", model::WorkspaceKind::Project));
    cam_ = stored(e_->add_sensor("cam0", model::SensorRole::Camera)).id;
  }
  void TearDown() override { e_.reset(), fs::remove_all(root_); }
  Stored add(double f, const std::string& recording, const std::string& at, const std::function<void(MadeUpLens&)>& also = {}) {
    MadeUpLens l;
    l.fx = l.fy = f, l.recording = recording, l.finished_at = at;
    if (also) also(l);
    return store_lens(*e_, cam_, l);
  }
  std::optional<FocalTwice> of(const Stored& s) { return focal_twice(*e_, s.run, s.validation); }
  fs::path root_;
  std::unique_ptr<Engine> e_;
  std::string cam_;
};

TEST_F(FocalOfAFolder, TheNewestOtherRecordingThatPassedIsTaken) {
  const auto first = add(2390, "a", "2026-12-28T01:00:00Z", [](auto& l) { l.adopt = true; });
  EXPECT_FALSE(of(first));  // alone
  const auto second = add(2400, "b", "2026-12-29T01:00:00Z");
  const auto newest = add(2410, "c", "2026-12-30T01:00:00Z");
  ASSERT_TRUE(of(newest));
  EXPECT_EQ(of(newest)->other_run_id, second.run.id);  // the last one before it, not the one in use
  EXPECT_EQ(of(newest)->other_finished_at, "2026-12-29T01:00:00Z");
  EXPECT_EQ(of(first)->other_run_id, newest.run.id);   // asked about later, a newer one counts too
}

TEST_F(FocalOfAFolder, WhatSaysNothingAboutItIsPassedOver) {
  const auto good = add(2390, "a", "2026-12-20T01:00:00Z");
  const auto now = add(2410, "b", "2026-12-30T01:00:00Z");
  add(2411, "b", "2026-12-30T02:00:00Z");  // the same recording with other pictures left out
  add(2412, "c", "2026-12-30T03:00:00Z", [](auto& l) { l.outcome = model::Outcome::Failed; });
  add(2413, "", "2026-12-30T04:00:00Z");   // from no recording that is known
  const auto elsewhere = stored(e_->add_sensor("cam1", model::SensorRole::Camera)).id;
  MadeUpLens l;
  l.fx = l.fy = 2414, l.recording = "d";
  store_lens(*e_, elsewhere, l);
  ASSERT_TRUE(of(now));
  EXPECT_EQ(of(now)->other_run_id, good.run.id);
  EXPECT_FALSE(of(now)->other_board);
  const auto failed = add(2415, "e", "2026-12-30T05:00:00Z", [](auto& x) { x.outcome = model::Outcome::Failed; });
  EXPECT_FALSE(of(failed));  // it has its own advice
  add(2389, "f", "2026-12-30T06:00:00Z", [](auto& x) { x.rows = 7; });
  EXPECT_TRUE(of(now)->other_board);
}

TEST_F(FocalOfAFolder, OnlyReadsAndStandsInNoOnesWay) {
  add(2300, "a", "2026-12-28T01:00:00Z");
  const auto now = add(2410, "b", "2026-12-30T01:00:00Z");
  const auto files = [&] {
    std::map<std::string, std::pair<std::uintmax_t, fs::file_time_type>> out;
    for (const auto& f : fs::recursive_directory_iterator(root_)) if (f.is_regular_file()) out[f.path().string()] = {f.file_size(), f.last_write_time()};
    return out;
  };
  const auto before = files();
  ASSERT_EQ(of(now)->state, State::Far);
  EXPECT_EQ(files(), before);
  EXPECT_EQ(stored(e_->store().run(now.run.id)).content_sha256, now.run.content_sha256);
}

}  // namespace
}  // namespace mscal::engine
