#pragma once

#include <string>
#include <string_view>

namespace mscal {

// Returns "<prefix>_<ULID>", e.g. "run_01JB6Q2Z8K3M4N5P6Q7R8S9T0V".
// ULIDs sort by creation time (millisecond resolution) and carry 80 random bits.
std::string new_id(std::string_view prefix);

// True if `id` has the form "<prefix>_<26 Crockford base32 chars>".
bool is_valid_id(std::string_view id, std::string_view prefix);

}  // namespace mscal
