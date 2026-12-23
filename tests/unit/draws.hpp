#pragma once
// Random numbers in one order on every compiler. The order in which the arguments of a call are evaluated is the compiler's choice:
// cv::Vec3d(d(rng), d(rng), d(rng)) draws z first with GCC on x86-64 and x first on ARM64, so one seed gave two different inputs.
// Draw into variables, or here: the last one first, as x86-64 always did. (Braces and << chains have a fixed order.)

#include <opencv2/core.hpp>

namespace mscal::testing {

template <class Distribution, class Generator>
cv::Vec3d draw_vec3(Distribution& d, Generator& rng) {
  const double z = d(rng);
  const double y = d(rng);
  const double x = d(rng);
  return cv::Vec3d(x, y, z);
}

}  // namespace mscal::testing
