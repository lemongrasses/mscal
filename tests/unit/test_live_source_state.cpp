// M8b: live-source lifecycle state machine edge set.

#include "check_macros.hpp"

#include "mscal/sources/live_common/live_source_state.hpp"

using namespace mscal::sources::live_common;
using S = LiveSourceState;

int main() {
  // Names are stable identifiers (manifests and error messages use them).
  MSCAL_CHECK(live_source_state_name(S::Unconfigured) == "unconfigured");
  MSCAL_CHECK(live_source_state_name(S::Configured) == "configured");
  MSCAL_CHECK(live_source_state_name(S::Opening) == "opening");
  MSCAL_CHECK(live_source_state_name(S::Ready) == "ready");
  MSCAL_CHECK(live_source_state_name(S::Capturing) == "capturing");
  MSCAL_CHECK(live_source_state_name(S::Stopping) == "stopping");
  MSCAL_CHECK(live_source_state_name(S::Stopped) == "stopped");
  MSCAL_CHECK(live_source_state_name(S::Error) == "error");

  // Legal edges (M8a §3 diagram).
  MSCAL_CHECK(is_legal_live_source_transition(S::Unconfigured, S::Configured));
  MSCAL_CHECK(is_legal_live_source_transition(S::Configured, S::Configured));
  MSCAL_CHECK(is_legal_live_source_transition(S::Configured, S::Opening));
  MSCAL_CHECK(is_legal_live_source_transition(S::Opening, S::Ready));
  MSCAL_CHECK(is_legal_live_source_transition(S::Opening, S::Error));
  MSCAL_CHECK(is_legal_live_source_transition(S::Ready, S::Capturing));
  MSCAL_CHECK(is_legal_live_source_transition(S::Ready, S::Stopped));
  MSCAL_CHECK(is_legal_live_source_transition(S::Capturing, S::Stopping));
  MSCAL_CHECK(is_legal_live_source_transition(S::Capturing, S::Error));
  MSCAL_CHECK(is_legal_live_source_transition(S::Stopping, S::Stopped));
  MSCAL_CHECK(is_legal_live_source_transition(S::Stopping, S::Error));
  MSCAL_CHECK(is_legal_live_source_transition(S::Stopped, S::Configured));
  MSCAL_CHECK(is_legal_live_source_transition(S::Error, S::Configured));

  // Illegal edges: capture cannot be entered or left arbitrarily.
  MSCAL_CHECK(!is_legal_live_source_transition(S::Unconfigured, S::Capturing));
  MSCAL_CHECK(!is_legal_live_source_transition(S::Unconfigured, S::Opening));
  MSCAL_CHECK(!is_legal_live_source_transition(S::Configured, S::Ready));
  MSCAL_CHECK(!is_legal_live_source_transition(S::Configured, S::Capturing));
  MSCAL_CHECK(!is_legal_live_source_transition(S::Opening, S::Capturing));
  MSCAL_CHECK(!is_legal_live_source_transition(S::Ready, S::Configured));
  MSCAL_CHECK(!is_legal_live_source_transition(S::Ready, S::Error));
  MSCAL_CHECK(!is_legal_live_source_transition(S::Capturing, S::Stopped));
  MSCAL_CHECK(!is_legal_live_source_transition(S::Capturing, S::Ready));
  MSCAL_CHECK(!is_legal_live_source_transition(S::Capturing, S::Configured));
  MSCAL_CHECK(!is_legal_live_source_transition(S::Stopping, S::Capturing));
  MSCAL_CHECK(!is_legal_live_source_transition(S::Stopped, S::Capturing));
  MSCAL_CHECK(!is_legal_live_source_transition(S::Stopped, S::Ready));
  MSCAL_CHECK(!is_legal_live_source_transition(S::Error, S::Ready));
  MSCAL_CHECK(!is_legal_live_source_transition(S::Error, S::Capturing));
  MSCAL_CHECK(!is_legal_live_source_transition(S::Error, S::Stopped));

  MSCAL_TEST_REPORT("unit_live_source_state");
}
