// LiveSourceState — deterministic lifecycle for live capture sources (M8b).
//
// One state machine per live source instance, exactly as designed in
// docs/architecture/live_source_architecture.md §3:
//
//   Unconfigured → Configured → Opening → Ready → Capturing → Stopping →
//   Stopped, with Error reachable from Opening / Capturing / Stopping and
//   recoverable only through an explicit reset() back to Configured.
//
// Sources enforce the machine per operation and return structured Status
// errors for illegal requests; they never silently succeed. stop() and
// close() are idempotent by contract and therefore not "transitions" from
// every state — see is_legal_live_source_transition() for the strict edge
// set and the source implementations for the idempotence rules.

#pragma once

#include <string_view>

namespace mscal::sources::live_common {

enum class LiveSourceState {
  Unconfigured,
  Configured,
  Opening,
  Ready,
  Capturing,
  Stopping,
  Stopped,
  Error,
};

constexpr std::string_view live_source_state_name(LiveSourceState s) noexcept {
  switch (s) {
    case LiveSourceState::Unconfigured: return "unconfigured";
    case LiveSourceState::Configured:   return "configured";
    case LiveSourceState::Opening:      return "opening";
    case LiveSourceState::Ready:        return "ready";
    case LiveSourceState::Capturing:    return "capturing";
    case LiveSourceState::Stopping:     return "stopping";
    case LiveSourceState::Stopped:      return "stopped";
    case LiveSourceState::Error:        return "error";
  }
  return "unknown";
}

// Strict edge set of the M8a lifecycle diagram. Idempotent no-op calls
// (stop() while Stopped, close() while never opened) are handled by the
// sources and are not edges here.
bool is_legal_live_source_transition(LiveSourceState from,
                                     LiveSourceState to) noexcept;

}  // namespace mscal::sources::live_common
