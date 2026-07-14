// M8b: deterministic timestamp selection, precedence, and monotonic repair.

#include "check_macros.hpp"

#include <cstdint>
#include <limits>
#include <optional>

#include "mscal/sources/live_common/live_timestamp.hpp"

using namespace mscal::sources::live_common;

namespace {
constexpr std::optional<std::int64_t> kNone = std::nullopt;
}

int main() {
  // --- precedence: sync > device > host --------------------------------
  {
    LiveTimestampSelector sel{LiveTimestampSelectorOptions{10}};
    const auto a = sel.select(300, 200, 100);
    MSCAL_CHECK_EQ(a.source, LiveTimestampSource::Synchronized);
    MSCAL_CHECK_EQ(a.selected_ns, 300);
    MSCAL_CHECK_EQ(a.original_selected_ns, 300);
    MSCAL_CHECK(!a.repaired);
    MSCAL_CHECK_EQ(a.anomaly, LiveTimestampAnomaly::None);

    const auto b = sel.select(kNone, 400, 350);
    MSCAL_CHECK_EQ(b.source, LiveTimestampSource::Device);
    MSCAL_CHECK_EQ(b.selected_ns, 400);

    const auto c = sel.select(kNone, kNone, 500);
    MSCAL_CHECK_EQ(c.source, LiveTimestampSource::HostReceive);
    MSCAL_CHECK_EQ(c.selected_ns, 500);

    MSCAL_CHECK_EQ(sel.repaired_count(), std::uint64_t{0});
  }

  // --- repeated timestamp: repaired, original preserved -----------------
  {
    LiveTimestampSelector sel{LiveTimestampSelectorOptions{10}};
    (void)sel.select(kNone, 1000, 1);
    const auto r = sel.select(kNone, 1000, 2);
    MSCAL_CHECK_EQ(r.anomaly, LiveTimestampAnomaly::Repeated);
    MSCAL_CHECK(r.repaired);
    MSCAL_CHECK_EQ(r.original_selected_ns, 1000);  // never overwritten
    MSCAL_CHECK_EQ(r.selected_ns, 1010);           // prev + interval
    MSCAL_CHECK(!r.reason.empty());
    MSCAL_CHECK_EQ(sel.repeated_count(), std::uint64_t{1});
    MSCAL_CHECK_EQ(sel.repaired_count(), std::uint64_t{1});
    MSCAL_CHECK_EQ(sel.regressed_count(), std::uint64_t{0});
  }

  // --- regressing timestamp: repaired against previous SELECTED ---------
  {
    LiveTimestampSelector sel{LiveTimestampSelectorOptions{10}};
    (void)sel.select(kNone, 1000, 1);
    const auto r = sel.select(kNone, 900, 2);
    MSCAL_CHECK_EQ(r.anomaly, LiveTimestampAnomaly::Regressed);
    MSCAL_CHECK(r.repaired);
    MSCAL_CHECK_EQ(r.original_selected_ns, 900);
    MSCAL_CHECK_EQ(r.selected_ns, 1010);
    MSCAL_CHECK_EQ(sel.regressed_count(), std::uint64_t{1});

    // The repaired value becomes the monotonic reference: a followup at
    // 1005 (< 1010) is also a regression.
    const auto r2 = sel.select(kNone, 1005, 3);
    MSCAL_CHECK_EQ(r2.anomaly, LiveTimestampAnomaly::Regressed);
    MSCAL_CHECK_EQ(r2.selected_ns, 1020);
    MSCAL_CHECK_EQ(sel.repaired_count(), std::uint64_t{2});
  }

  // --- overflow boundary: clamped and flagged ---------------------------
  {
    const std::int64_t max_ns = std::numeric_limits<std::int64_t>::max();
    LiveTimestampSelector sel{LiveTimestampSelectorOptions{10}};
    (void)sel.select(kNone, max_ns - 5, 1);
    const auto r = sel.select(kNone, max_ns - 5, 2);  // repeat near max
    MSCAL_CHECK_EQ(r.anomaly, LiveTimestampAnomaly::Overflow);
    MSCAL_CHECK(r.repaired);
    MSCAL_CHECK_EQ(r.selected_ns, max_ns - 5);  // clamped, not wrapped
    MSCAL_CHECK_EQ(r.original_selected_ns, max_ns - 5);
    MSCAL_CHECK_EQ(sel.overflow_count(), std::uint64_t{1});
  }

  // --- nominal interval is clamped to >= 1 ------------------------------
  {
    LiveTimestampSelector sel{LiveTimestampSelectorOptions{0}};
    (void)sel.select(kNone, 100, 1);
    const auto r = sel.select(kNone, 100, 2);
    MSCAL_CHECK_EQ(r.selected_ns, 101);  // repaired by clamped interval 1
  }

  // --- deterministic: identical input sequences → identical outputs -----
  {
    LiveTimestampSelector s1{LiveTimestampSelectorOptions{7}};
    LiveTimestampSelector s2{LiveTimestampSelectorOptions{7}};
    const std::int64_t devs[] = {50, 60, 60, 40, 70};
    for (const std::int64_t d : devs) {
      const auto a = s1.select(kNone, d, 0);
      const auto b = s2.select(kNone, d, 0);
      MSCAL_CHECK_EQ(a.selected_ns, b.selected_ns);
      MSCAL_CHECK_EQ(a.repaired, b.repaired);
      MSCAL_CHECK_EQ(a.anomaly, b.anomaly);
    }
  }

  // --- reset() forgets previous state and counters -----------------------
  {
    LiveTimestampSelector sel{LiveTimestampSelectorOptions{10}};
    (void)sel.select(kNone, 100, 1);
    (void)sel.select(kNone, 100, 2);
    MSCAL_CHECK_EQ(sel.repaired_count(), std::uint64_t{1});
    sel.reset();
    MSCAL_CHECK(!sel.has_previous());
    MSCAL_CHECK_EQ(sel.repaired_count(), std::uint64_t{0});
    const auto r = sel.select(kNone, 5, 1);  // 5 < old last; fine after reset
    MSCAL_CHECK(!r.repaired);
    MSCAL_CHECK_EQ(r.selected_ns, 5);
  }

  // --- name/parse helpers round-trip -------------------------------------
  MSCAL_CHECK(parse_live_timestamp_source("sync") ==
              LiveTimestampSource::Synchronized);
  MSCAL_CHECK(parse_live_timestamp_source("device") ==
              LiveTimestampSource::Device);
  MSCAL_CHECK(parse_live_timestamp_source("host") ==
              LiveTimestampSource::HostReceive);
  MSCAL_CHECK(!parse_live_timestamp_source("wall").has_value());
  MSCAL_CHECK(parse_live_clock_domain("device_monotonic") ==
              LiveClockDomain::DeviceMonotonic);
  MSCAL_CHECK(parse_live_clock_domain("external_sync") ==
              LiveClockDomain::ExternalSync);
  MSCAL_CHECK(!parse_live_clock_domain("gps").has_value());

  MSCAL_TEST_REPORT("unit_live_timestamp");
}
