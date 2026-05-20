// Geometry primitives — Eigen aliases used everywhere in mscal_core.
//
// Eigen is the only third-party header allowed in core public headers
// (MPL2, header-only). Sophus is NOT allowed in public headers; SO3/SE3
// are minimal in-tree types under geometry/so3.hpp and geometry/se3.hpp.

#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace mscal {

using Vec2 = Eigen::Vector2d;
using Vec3 = Eigen::Vector3d;
using Vec4 = Eigen::Vector4d;
using VecX = Eigen::VectorXd;

using Mat2 = Eigen::Matrix2d;
using Mat3 = Eigen::Matrix3d;
using Mat4 = Eigen::Matrix4d;
using MatX = Eigen::MatrixXd;

using Quat = Eigen::Quaterniond;

}  // namespace mscal
