// Samples that never arrived, told from the device's own stamps (KI-54). Synthetic stamps.
#include <gtest/gtest.h>

#include "mscal/data/stamp_gaps.hpp"

namespace mscal::data {
namespace {

constexpr std::int64_t kPeriod = 50'000'000;

TEST(StampGaps, NothingMissing) {
  StampGaps g;
  for (int k = 0; k < 100; ++k) g.add(k * kPeriod + (k % 3) * 1'000'000);  // up to 2 ms of jitter
  const auto m = g.count();
  ASSERT_TRUE(m);
  EXPECT_EQ(m->missing, 0u);
  EXPECT_EQ(m->gaps, 0u);
  EXPECT_EQ(m->of, 100u);
  EXPECT_NEAR(static_cast<double>(m->period_ns), 50e6, 1.1e6);
}

// As on the rig: about every twelfth picture, now and then two in a row.
TEST(StampGaps, CountsPicturesAndPlaces) {
  StampGaps g;
  for (int k = 0; k <= 200; ++k) {
    if (k % 20 == 7 || k == 48) continue;  // 10 places, one of them (47, 48) two in a row
    g.add(k * kPeriod);
  }
  const auto m = g.count();
  ASSERT_TRUE(m);
  EXPECT_EQ(m->missing, 11u);
  EXPECT_EQ(m->gaps, 10u);
  EXPECT_EQ(m->of, 201u);
  EXPECT_NEAR(m->ratio(), 11.0 / 201, 1e-12);
}

TEST(StampGaps, OfTheLastOnesOnly) {
  StampGaps g;
  for (int k = 0; k <= 300; ++k) {
    if (k < 100 && k % 10 == 5) continue;  // all of it in the first third
    g.add(k * kPeriod);
  }
  EXPECT_EQ(g.count()->missing, 10u);
  EXPECT_EQ(g.count(100)->missing, 0u);
  EXPECT_EQ(g.count(100)->of, 101u);
}

TEST(StampGaps, SaysWhenTheStampsCannotTell) {
  StampGaps few, without, still, uneven;
  for (int k = 0; k < 10; ++k) few.add(k * kPeriod);
  EXPECT_FALSE(few.count());
  for (int k = 0; k < 50; ++k) without.add(k == 30 ? std::optional<std::int64_t>() : k * kPeriod);
  EXPECT_FALSE(without.count());
  for (int k = 0; k < 50; ++k) still.add(std::min(k, 30) * kPeriod);
  EXPECT_FALSE(still.count());
  for (int k = 0; k < 50; ++k) uneven.add(k * kPeriod + (k % 2) * 15'000'000);  // e.g. stamped on arrival by a busy driver
  EXPECT_FALSE(uneven.count());
}

}  // namespace
}  // namespace mscal::data
