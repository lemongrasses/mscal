#include "mscal/sources/live_common/live_source_state.hpp"

namespace mscal::sources::live_common {

bool is_legal_live_source_transition(LiveSourceState from,
                                     LiveSourceState to) noexcept {
  using S = LiveSourceState;
  switch (from) {
    case S::Unconfigured:
      return to == S::Configured;
    case S::Configured:
      // Reconfiguring while Configured is legal (Configured → Configured).
      return to == S::Configured || to == S::Opening;
    case S::Opening:
      return to == S::Ready || to == S::Error;
    case S::Ready:
      // close() from Ready goes straight to Stopped (no capture ran).
      return to == S::Capturing || to == S::Stopped;
    case S::Capturing:
      return to == S::Stopping || to == S::Error;
    case S::Stopping:
      return to == S::Stopped || to == S::Error;
    case S::Stopped:
      return to == S::Configured;
    case S::Error:
      // Only an explicit reset() leaves Error, and only to Configured.
      return to == S::Configured;
  }
  return false;
}

}  // namespace mscal::sources::live_common
