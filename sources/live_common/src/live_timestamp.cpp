#include "mscal/sources/live_common/live_timestamp.hpp"

#include <limits>

namespace mscal::sources::live_common {

std::optional<LiveClockDomain> parse_live_clock_domain(std::string_view name) {
  if (name == "none")                 return LiveClockDomain::None;
  if (name == "device_monotonic")     return LiveClockDomain::DeviceMonotonic;
  if (name == "device_epoch_unknown") return LiveClockDomain::DeviceEpochUnknown;
  if (name == "host_mapped")          return LiveClockDomain::HostMapped;
  if (name == "external_sync")        return LiveClockDomain::ExternalSync;
  return std::nullopt;
}

std::optional<LiveTimestampSource> parse_live_timestamp_source(
    std::string_view name) {
  if (name == "sync")   return LiveTimestampSource::Synchronized;
  if (name == "device") return LiveTimestampSource::Device;
  if (name == "host")   return LiveTimestampSource::HostReceive;
  return std::nullopt;
}

LiveTimestampSelector::LiveTimestampSelector(
    LiveTimestampSelectorOptions options)
    : options_{options} {
  if (options_.nominal_interval_ns < 1) {
    options_.nominal_interval_ns = 1;
  }
}

LiveTimestampSelection LiveTimestampSelector::select(
    std::optional<std::int64_t> t_sync_ns,
    std::optional<std::int64_t> t_device_ns,
    std::int64_t                t_host_recv_ns) {
  LiveTimestampSelection out;

  // Precedence: sync > device > host receive.
  if (t_sync_ns.has_value()) {
    out.source = LiveTimestampSource::Synchronized;
    out.original_selected_ns = *t_sync_ns;
  } else if (t_device_ns.has_value()) {
    out.source = LiveTimestampSource::Device;
    out.original_selected_ns = *t_device_ns;
  } else {
    out.source = LiveTimestampSource::HostReceive;
    out.original_selected_ns = t_host_recv_ns;
  }
  out.selected_ns = out.original_selected_ns;

  if (has_previous_ && out.original_selected_ns <= last_selected_ns_) {
    const bool repeated = out.original_selected_ns == last_selected_ns_;
    out.anomaly = repeated ? LiveTimestampAnomaly::Repeated
                           : LiveTimestampAnomaly::Regressed;
    if (repeated) {
      ++repeated_count_;
    } else {
      ++regressed_count_;
    }

    // Repair: previous selected + nominal interval, guarded against int64
    // overflow. On would-be overflow the value is clamped to the previous
    // selected value and flagged; downstream treats the run as suspect.
    const std::int64_t max_ns = std::numeric_limits<std::int64_t>::max();
    if (last_selected_ns_ > max_ns - options_.nominal_interval_ns) {
      out.anomaly     = LiveTimestampAnomaly::Overflow;
      out.selected_ns = last_selected_ns_;
      out.repaired    = true;
      out.reason      = "monotonic repair would overflow int64 nanoseconds; "
                        "clamped to previous selected value";
      ++overflow_count_;
      ++repaired_count_;
    } else {
      out.selected_ns = last_selected_ns_ + options_.nominal_interval_ns;
      out.repaired    = true;
      out.reason      = std::string{"selected timestamp "} +
                        (repeated ? "repeated" : "regressed") +
                        "; repaired to previous + nominal interval";
      ++repaired_count_;
    }
  }

  has_previous_     = true;
  last_selected_ns_ = out.selected_ns;
  return out;
}

void LiveTimestampSelector::reset() noexcept {
  has_previous_     = false;
  last_selected_ns_ = 0;
  repeated_count_   = 0;
  regressed_count_  = 0;
  repaired_count_   = 0;
  overflow_count_   = 0;
}

}  // namespace mscal::sources::live_common
