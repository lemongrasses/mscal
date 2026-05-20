// TimeUnit — the units the IMU CSV parser may infer from the data. Records
// the unit it actually chose so downstream code can audit the inference.

#pragma once

#include <string_view>

namespace mscal {

enum class TimeUnit {
  Seconds,
  Milliseconds,
  Microseconds,
  Nanoseconds,
};

constexpr std::string_view time_unit_name(TimeUnit u) noexcept {
  switch (u) {
    case TimeUnit::Seconds:      return "s";
    case TimeUnit::Milliseconds: return "ms";
    case TimeUnit::Microseconds: return "us";
    case TimeUnit::Nanoseconds:  return "ns";
  }
  return "unknown";
}

}  // namespace mscal
