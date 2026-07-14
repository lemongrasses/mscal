// Live-source timestamp vocabulary and deterministic selection (M8b).
//
// Terminology follows docs/architecture/live_source_architecture.md §5:
//
//   t_sync      — externally synchronized timestamp (reserved; no backend
//                 in the M8 roadmap produces one),
//   t_device    — device/driver timestamp in the device clock domain,
//   t_host_recv — host CLOCK_MONOTONIC at acquisition hand-off (always
//                 present; supplied by the backend, scripted in fakes),
//   selected    — the normalized value downstream recording consumes.
//
// Precedence: sync > device > host receive. Every original timestamp is
// preserved on the envelope; selection NEVER overwrites an input. When the
// selected value repeats or regresses against the previous selected value,
// the selector repairs it to previous + nominal_interval_ns and reports the
// original value, the repair flag, the anomaly kind, and a reason.
//
// The selector is a pure function of its inputs plus retained previous
// state — no wall clock — so tests are fully deterministic. No PTP, no
// clock synchronization, no cross-sensor alignment.

#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <string_view>

namespace mscal::sources::live_common {

// Clock domain the device timestamp (if any) belongs to.
enum class LiveClockDomain {
  None,               // no device timestamps
  DeviceMonotonic,    // device-internal monotonic clock
  DeviceEpochUnknown, // device clock with unknown epoch semantics
  HostMapped,         // driver already maps device time onto the host clock
  ExternalSync,       // externally synchronized (reserved; PTP-class)
};

constexpr std::string_view live_clock_domain_name(LiveClockDomain d) noexcept {
  switch (d) {
    case LiveClockDomain::None:               return "none";
    case LiveClockDomain::DeviceMonotonic:    return "device_monotonic";
    case LiveClockDomain::DeviceEpochUnknown: return "device_epoch_unknown";
    case LiveClockDomain::HostMapped:         return "host_mapped";
    case LiveClockDomain::ExternalSync:       return "external_sync";
  }
  return "unknown";
}

std::optional<LiveClockDomain> parse_live_clock_domain(std::string_view name);

// Which input the selected/normalized timestamp came from.
enum class LiveTimestampSource {
  Synchronized,
  Device,
  HostReceive,
};

// Manifest/GUI-facing policy name: "sync" | "device" | "host".
constexpr std::string_view live_timestamp_source_name(
    LiveTimestampSource s) noexcept {
  switch (s) {
    case LiveTimestampSource::Synchronized: return "sync";
    case LiveTimestampSource::Device:       return "device";
    case LiveTimestampSource::HostReceive:  return "host";
  }
  return "unknown";
}

std::optional<LiveTimestampSource> parse_live_timestamp_source(
    std::string_view name);

enum class LiveTimestampAnomaly {
  None,
  Repeated,   // equal to the previous selected value
  Regressed,  // less than the previous selected value
  Overflow,   // repair would overflow int64 nanoseconds
};

constexpr std::string_view live_timestamp_anomaly_name(
    LiveTimestampAnomaly a) noexcept {
  switch (a) {
    case LiveTimestampAnomaly::None:      return "none";
    case LiveTimestampAnomaly::Repeated:  return "repeated";
    case LiveTimestampAnomaly::Regressed: return "regressed";
    case LiveTimestampAnomaly::Overflow:  return "overflow";
  }
  return "unknown";
}

struct LiveTimestampSelection {
  // Normalized value downstream consumers use (repaired when needed).
  std::int64_t selected_ns{0};
  // The chosen source's original value, before any repair.
  std::int64_t original_selected_ns{0};
  LiveTimestampSource  source{LiveTimestampSource::HostReceive};
  bool                 repaired{false};
  LiveTimestampAnomaly anomaly{LiveTimestampAnomaly::None};
  // Human-readable explanation when repaired != false; empty otherwise.
  std::string reason;
};

struct LiveTimestampSelectorOptions {
  // Repair step applied on repeat/regression: previous selected value plus
  // this interval. Must be >= 1; the constructor clamps smaller values.
  // The M8a per-sensor defaults are provisional policy values.
  std::int64_t nominal_interval_ns{1};
};

// Stateful per-capture-run selector. Not thread-safe by itself: exactly one
// acquisition thread feeds it, matching the source threading contract.
class LiveTimestampSelector {
 public:
  LiveTimestampSelector() = default;
  explicit LiveTimestampSelector(LiveTimestampSelectorOptions options);

  LiveTimestampSelection select(std::optional<std::int64_t> t_sync_ns,
                                std::optional<std::int64_t> t_device_ns,
                                std::int64_t                t_host_recv_ns);

  bool          has_previous()     const noexcept { return has_previous_; }
  std::int64_t  last_selected_ns() const noexcept { return last_selected_ns_; }

  std::uint64_t repeated_count()  const noexcept { return repeated_count_; }
  std::uint64_t regressed_count() const noexcept { return regressed_count_; }
  std::uint64_t repaired_count()  const noexcept { return repaired_count_; }
  std::uint64_t overflow_count()  const noexcept { return overflow_count_; }

  // Forget previous state and counters (new capture run).
  void reset() noexcept;

 private:
  LiveTimestampSelectorOptions options_{};
  bool          has_previous_{false};
  std::int64_t  last_selected_ns_{0};
  std::uint64_t repeated_count_{0};
  std::uint64_t regressed_count_{0};
  std::uint64_t repaired_count_{0};
  std::uint64_t overflow_count_{0};
};

}  // namespace mscal::sources::live_common
