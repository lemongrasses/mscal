// LiveSourceStats / LiveSourceInfo — per-source accounting and metadata
// (M8b).
//
// The M8a buffering policy forbids silent data loss: every rejected or
// missing item must be observable AND attributable. This struct therefore
// keeps loss causes separate instead of one ambiguous "dropped" count.
// Sources return a consistent snapshot from stats(); the acquisition
// thread is the only writer.

#pragma once

#include <cstdint>
#include <optional>
#include <string>

#include "mscal/sources/live_common/live_timestamp.hpp"

namespace mscal::sources::live_common {

struct LiveSourceStats {
  // Envelopes the backend handed to the source delivery stage (including
  // ones later rejected as invalid).
  std::uint64_t received_from_backend{0};

  // Loss-sensitive recording path.
  std::uint64_t recording_accepted{0};
  std::uint64_t recording_rejected_overflow{0};  // bounded queue full
  std::uint64_t recording_rejected_invalid{0};   // payload/value validation
  std::uint64_t recording_rejected_closed{0};    // consumer closed the queue

  // Lossy preview/advisory seams (replacement is normal, not an error).
  std::uint64_t preview_published{0};
  std::uint64_t preview_replaced{0};
  std::uint64_t advisory_published{0};
  std::uint64_t advisory_replaced{0};

  // Continuity and timing anomalies.
  std::uint64_t sequence_gaps{0};        // missing items inferred from seq
  std::uint64_t timestamp_repeated{0};
  std::uint64_t timestamp_regressed{0};
  std::uint64_t timestamp_repaired{0};
  std::uint64_t timestamp_overflow{0};

  // Losses the backend itself reported (e.g. driver ring overruns).
  std::uint64_t backend_reported_drops{0};
};

// Backend/source metadata surfaced to consumers and manifests.
struct LiveSourceInfo {
  std::string backend_name;
  std::string source_id;            // user-supplied sensor id; never invented
  std::string device_description;   // backend-defined device selector/label
  LiveClockDomain device_clock_domain{LiveClockDomain::None};
  // Negotiated (actual) rate when the backend knows it; frames/s or
  // samples/s depending on sensor.
  std::optional<double> negotiated_rate_hz;
};

}  // namespace mscal::sources::live_common
