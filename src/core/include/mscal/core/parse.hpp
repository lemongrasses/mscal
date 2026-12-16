#pragma once

// Numbers parsed out of data: a value that does not fit is an input problem, never a crash.
//
// std::stoll and its siblings throw std::out_of_range on a number too large for the type. On a
// string that came from a file that is not a caught mistake but std::terminate: a 20-digit image
// file name, an npy header claiming 1e23 rows and a record whose schema version has 20 digits each
// aborted mscal (KI-10). These return nothing instead, so the caller decides what the input means.

#include <charconv>
#include <cmath>
#include <cstdint>
#include <optional>
#include <string_view>

namespace mscal {

// The whole string must be a decimal integer that fits: no spaces, no sign for the unsigned form,
// no trailing text, no 0x. An empty string is nothing.
inline std::optional<std::int64_t> parse_int64(std::string_view s) {
  std::int64_t v = 0;
  const auto* end = s.data() + s.size();
  const auto r = std::from_chars(s.data(), end, v);
  if (r.ec != std::errc() || r.ptr != end) return std::nullopt;
  return v;
}

inline std::optional<std::uint64_t> parse_uint64(std::string_view s) {
  std::uint64_t v = 0;
  const auto* end = s.data() + s.size();
  const auto r = std::from_chars(s.data(), end, v);
  if (r.ec != std::errc() || r.ptr != end) return std::nullopt;
  return v;
}

// A finite decimal number, the whole string: "1e9" and "-0.5" yes, "1,0", "nan", "inf", "1 " and
// "0x1p3" no. Callers that read a number out of a file want a number, so a non-finite one is nothing.
inline std::optional<double> parse_double(std::string_view s) {
  double v = 0;
  const auto* end = s.data() + s.size();
  const auto r = std::from_chars(s.data(), end, v, std::chars_format::general);
  if (r.ec != std::errc() || r.ptr != end || !std::isfinite(v)) return std::nullopt;
  return v;
}

}  // namespace mscal
