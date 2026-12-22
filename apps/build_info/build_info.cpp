#include "build_info.hpp"

#include "mscal/core/version.hpp"

namespace mscal {

std::string version_line(const std::string& program) { return program + " " + kVersion + " (" + build_commit() + ")"; }

}  // namespace mscal
