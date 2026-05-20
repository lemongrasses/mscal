// Vec aliases, SO3, SE3.

#include "check_macros.hpp"

#include "mscal/geometry/se3.hpp"
#include "mscal/geometry/so3.hpp"
#include "mscal/geometry/vec.hpp"

#include <cmath>

using namespace mscal;

int main() {
  // Vec aliases are Eigen typedefs we can use as such.
  Vec3 v{1.0, 2.0, 3.0};
  MSCAL_CHECK_NEAR(v.norm(), std::sqrt(14.0), 1e-12);

  Mat3 m = Mat3::Identity();
  Vec3 m_v = m * v;
  MSCAL_CHECK_NEAR(m_v.x(), 1.0, 1e-12);
  MSCAL_CHECK_NEAR(m_v.y(), 2.0, 1e-12);
  MSCAL_CHECK_NEAR(m_v.z(), 3.0, 1e-12);

  // SO3 identity rotates vectors to themselves.
  SO3 r = SO3::identity();
  Vec3 rv = r * v;
  MSCAL_CHECK_NEAR((rv - v).norm(), 0.0, 1e-12);

  // Round-trip through to_matrix / from_matrix preserves rotation.
  const double a = 0.123;
  Quat q{Eigen::AngleAxisd{a, Vec3::UnitZ()}};
  SO3 r2{q};
  SO3 r3 = SO3::from_matrix(r2.to_matrix());
  Vec3 v_via_r2 = r2 * v;
  Vec3 v_via_r3 = r3 * v;
  MSCAL_CHECK_NEAR((v_via_r2 - v_via_r3).norm(), 0.0, 1e-9);

  // SO3 inverse cancels a rotation.
  Vec3 round = r2.inverse() * (r2 * v);
  MSCAL_CHECK_NEAR((round - v).norm(), 0.0, 1e-9);

  // SE3 identity is a no-op transform.
  SE3 T = SE3::identity();
  Vec3 Tv = T * v;
  MSCAL_CHECK_NEAR((Tv - v).norm(), 0.0, 1e-12);

  // SE3 composition: T1 * T2 should produce R1 * R2 and R1 * t2 + t1.
  SE3 T1{r2, Vec3{0.1, 0.2, 0.3}};
  SE3 T2{r,  Vec3{1.0, 0.0, 0.0}};
  SE3 T12 = T1 * T2;
  Vec3 expected = r2 * Vec3{1.0, 0.0, 0.0} + Vec3{0.1, 0.2, 0.3};
  MSCAL_CHECK_NEAR((T12.t - expected).norm(), 0.0, 1e-9);

  // SE3 inverse cancels.
  Vec3 round_T = T1.inverse() * (T1 * v);
  MSCAL_CHECK_NEAR((round_T - v).norm(), 0.0, 1e-9);

  MSCAL_TEST_REPORT("geometry");
}
