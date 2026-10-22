#pragma once

#include <string>

namespace mscal {

// Current UTC wall-clock time as ISO 8601 with milliseconds, e.g. "2026-10-22T05:31:12.123Z".
// Informational only: record ordering uses sequence numbers, never wall-clock time.
std::string utc_now_iso8601();

}  // namespace mscal
