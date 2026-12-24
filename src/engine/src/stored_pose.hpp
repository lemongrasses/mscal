#pragma once

// How a result holds a mounting, read once for the drawing and for the loop.

#include <array>
#include <cmath>
#include <optional>

#include "mscal/model/records.hpp"

namespace mscal::engine {

// (R, t) as stored; nothing when it is not a rotation. t is absent when the result has no position.
struct StoredPose {
  std::array<std::array<double, 3>, 3> R{};
  std::optional<std::array<double, 3>> t;
};
inline std::optional<StoredPose> stored_pose(const Json& result, const char* key) {
  if (!result.is_object() || !result.contains(key) || !result[key].is_object()) return std::nullopt;
  const Json& T = result[key];
  const auto vec = [](const Json& j) -> std::optional<std::array<double, 3>> {
    if (!j.is_array() || j.size() != 3) return std::nullopt;
    std::array<double, 3> v{};
    for (std::size_t i = 0; i < 3; ++i) {
      if (!j[i].is_number() || !std::isfinite(j[i].get<double>())) return std::nullopt;
      v[i] = j[i].get<double>();
    }
    return v;
  };
  const Json rows = T.value("rotation", Json());
  if (!rows.is_array() || rows.size() != 3) return std::nullopt;
  StoredPose s;
  for (std::size_t r = 0; r < 3; ++r) {
    const auto row = vec(rows[r]);
    if (!row) return std::nullopt;
    s.R[r] = *row;
  }
  const auto& R = s.R;
  const double det = R[0][0] * (R[1][1] * R[2][2] - R[1][2] * R[2][1]) - R[0][1] * (R[1][0] * R[2][2] - R[1][2] * R[2][0]) +
                     R[0][2] * (R[1][0] * R[2][1] - R[1][1] * R[2][0]);
  if (std::abs(det - 1) > 1e-3) return std::nullopt;  // a mirrored or scaled one would be drawn wrong, not refused
  for (std::size_t a = 0; a < 3; ++a) {
    for (std::size_t b = a; b < 3; ++b) {
      const double dot = R[a][0] * R[b][0] + R[a][1] * R[b][1] + R[a][2] * R[b][2];
      if (std::abs(dot - (a == b ? 1 : 0)) > 1e-3) return std::nullopt;
    }
  }
  s.t = vec(T.value("translation", Json()));
  return s;
}

}  // namespace mscal::engine
