// Timestamp and TimeUnit conversion.

#include "check_macros.hpp"

#include "mscal/time/time_unit.hpp"
#include "mscal/time/timestamp.hpp"

using namespace mscal;

int main() {
  // Round-trip through every TimeUnit.
  const double seconds = 1.234567890;
  const auto t = Timestamp::from_seconds(seconds);

  MSCAL_CHECK_NEAR(t.seconds(), seconds, 1e-9);
  MSCAL_CHECK_NEAR(t.to_value(TimeUnit::Seconds), seconds, 1e-9);
  MSCAL_CHECK_NEAR(t.to_value(TimeUnit::Milliseconds), seconds * 1.0e3, 1e-6);
  MSCAL_CHECK_NEAR(t.to_value(TimeUnit::Microseconds), seconds * 1.0e6, 1e-3);
  MSCAL_CHECK_NEAR(t.to_value(TimeUnit::Nanoseconds),  seconds * 1.0e9, 1.0);

  // from_value should be the inverse of to_value at integral nanoseconds.
  const auto from_us = Timestamp::from_value(1234567.890, TimeUnit::Microseconds);
  MSCAL_CHECK_NEAR(from_us.seconds(), 1.234567890, 1e-6);

  // Comparison and subtraction.
  const auto t0 = Timestamp::from_nanoseconds(1000);
  const auto t1 = Timestamp::from_nanoseconds(1500);
  MSCAL_CHECK(t0 < t1);
  MSCAL_CHECK(t1 > t0);
  MSCAL_CHECK_EQ(t1 - t0, static_cast<long long>(500));

  // Sentinel: default-constructed Timestamp is the zero timestamp.
  Timestamp zero;
  MSCAL_CHECK_EQ(zero.nanoseconds(), static_cast<long long>(0));

  // Unit names.
  MSCAL_CHECK(time_unit_name(TimeUnit::Seconds)      == std::string_view{"s"});
  MSCAL_CHECK(time_unit_name(TimeUnit::Milliseconds) == std::string_view{"ms"});
  MSCAL_CHECK(time_unit_name(TimeUnit::Microseconds) == std::string_view{"us"});
  MSCAL_CHECK(time_unit_name(TimeUnit::Nanoseconds)  == std::string_view{"ns"});

  MSCAL_TEST_REPORT("time");
}
