#pragma once

#include <string>

namespace mscal {

// "4922a9b", "4922a9b, modified" or "unknown commit" (cmake/BuildCommit.cmake). For people; no stored record has it.
const char* build_commit();

// What --version prints: "mscal 0.2.0~rc1 (4922a9b)".
std::string version_line(const std::string& program);

}  // namespace mscal
