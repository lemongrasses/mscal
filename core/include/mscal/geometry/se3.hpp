// SE3 — rigid-body transform, composed of an SO3 rotation and a Vec3
// translation. Convention: p_a = R_ab * p_b + t_ab.

#pragma once

#include "mscal/geometry/so3.hpp"
#include "mscal/geometry/vec.hpp"

namespace mscal {

struct SE3 {
  SO3  r{};
  Vec3 t{Vec3::Zero()};

  static SE3 identity() noexcept { return SE3{SO3::identity(), Vec3::Zero()}; }

  Vec3 operator*(const Vec3& p) const { return r * p + t; }

  SE3 operator*(const SE3& other) const {
    return SE3{r * other.r, r * other.t + t};
  }

  SE3 inverse() const {
    SO3 r_inv = r.inverse();
    return SE3{r_inv, -(r_inv * t)};
  }
};

}  // namespace mscal
