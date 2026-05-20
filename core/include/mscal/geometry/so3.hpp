// SO3 — lightweight rotation built on Eigen::Quaterniond.
//
// Stored as a unit quaternion. We deliberately do not depend on Sophus to
// keep mscal_core permissive (Sophus has historically had MPL/license
// debate). If a backend needs Sophus internally, that is fine; the public
// API just exchanges this struct.

#pragma once

#include "mscal/geometry/vec.hpp"

namespace mscal {

struct SO3 {
  Quat q{Quat::Identity()};

  static SO3 identity() noexcept {
    return SO3{Quat::Identity()};
  }

  Mat3 to_matrix() const { return q.normalized().toRotationMatrix(); }

  static SO3 from_matrix(const Mat3& R) {
    return SO3{Quat{R}.normalized()};
  }

  Vec3 operator*(const Vec3& v) const { return q * v; }

  SO3 operator*(const SO3& other) const {
    return SO3{(q * other.q).normalized()};
  }

  SO3 inverse() const { return SO3{q.conjugate()}; }
};

}  // namespace mscal
