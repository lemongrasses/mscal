// Timestamp — canonical timestamp type used everywhere in mscal_core.
//
// Stored as signed nanoseconds-since-arbitrary-epoch. The epoch is not
// fixed in core; adapters may interpret the value relative to whatever
// epoch the dataset uses (POSIX, monotonic, or relative to record start).
// Diagnostics record the chosen interpretation.
//
// Use int64_t so signed differences are well-defined and so we can carry
// roughly +/- 292 years of nanoseconds.

#pragma once

#include <cstdint>
#include <cmath>

#include "mscal/time/time_unit.hpp"

namespace mscal {

class Timestamp {
 public:
  constexpr Timestamp() noexcept = default;
  constexpr explicit Timestamp(std::int64_t ns) noexcept : ns_{ns} {}

  static constexpr Timestamp from_nanoseconds(std::int64_t ns) noexcept {
    return Timestamp{ns};
  }

  static constexpr Timestamp from_seconds(double s) noexcept {
    return Timestamp{static_cast<std::int64_t>(s * 1.0e9)};
  }

  static Timestamp from_value(double value, TimeUnit unit) noexcept {
    // For large timestamps (e.g. 13-digit posix milliseconds), multiplying
    // by 1e6/1e3 in double precision overflows the 53-bit mantissa and
    // loses microsecond resolution. Split into integer + fractional parts
    // and apply the scale in int64 arithmetic.
    auto scale_split = [](double v, std::int64_t mul) noexcept -> std::int64_t {
      const double whole = (v >= 0.0) ? std::floor(v) : std::ceil(v);
      const double frac  = v - whole;
      return static_cast<std::int64_t>(whole) * mul +
             static_cast<std::int64_t>(frac * static_cast<double>(mul));
    };
    switch (unit) {
      case TimeUnit::Seconds:      return Timestamp{scale_split(value, 1000000000LL)};
      case TimeUnit::Milliseconds: return Timestamp{scale_split(value,    1000000LL)};
      case TimeUnit::Microseconds: return Timestamp{scale_split(value,       1000LL)};
      case TimeUnit::Nanoseconds:  return Timestamp{static_cast<std::int64_t>(value)};
    }
    return Timestamp{};
  }

  constexpr std::int64_t nanoseconds() const noexcept { return ns_; }

  constexpr double seconds() const noexcept {
    return static_cast<double>(ns_) * 1.0e-9;
  }

  constexpr double to_value(TimeUnit unit) const noexcept {
    switch (unit) {
      case TimeUnit::Seconds:      return static_cast<double>(ns_) * 1.0e-9;
      case TimeUnit::Milliseconds: return static_cast<double>(ns_) * 1.0e-6;
      case TimeUnit::Microseconds: return static_cast<double>(ns_) * 1.0e-3;
      case TimeUnit::Nanoseconds:  return static_cast<double>(ns_);
    }
    return 0.0;
  }

  friend constexpr bool operator==(Timestamp a, Timestamp b) noexcept {
    return a.ns_ == b.ns_;
  }
  friend constexpr bool operator!=(Timestamp a, Timestamp b) noexcept {
    return a.ns_ != b.ns_;
  }
  friend constexpr bool operator<(Timestamp a, Timestamp b) noexcept {
    return a.ns_ < b.ns_;
  }
  friend constexpr bool operator<=(Timestamp a, Timestamp b) noexcept {
    return a.ns_ <= b.ns_;
  }
  friend constexpr bool operator>(Timestamp a, Timestamp b) noexcept {
    return a.ns_ > b.ns_;
  }
  friend constexpr bool operator>=(Timestamp a, Timestamp b) noexcept {
    return a.ns_ >= b.ns_;
  }

 private:
  std::int64_t ns_{0};
};

constexpr std::int64_t operator-(Timestamp a, Timestamp b) noexcept {
  return a.nanoseconds() - b.nanoseconds();
}

}  // namespace mscal
