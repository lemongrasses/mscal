// mscal version anchor. Kept tiny so Wave 0a builds with no dependencies.
// The actual version string lives in mscal/capabilities.hpp (generated).
#pragma once

namespace mscal {

constexpr int version_major() noexcept { return 0; }
constexpr int version_minor() noexcept { return 0; }
constexpr int version_patch() noexcept { return 0; }

}  // namespace mscal
