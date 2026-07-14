// LiveSourceManifest — additive model for source_manifest.yaml (M8b).
//
// Schema: mscal.live_source_manifest.v1
//
// The manifest is the provenance record a live recording carries alongside
// its data files (docs/architecture/live_source_architecture.md §7). It is
// a NEW, additive artifact: no existing schema (gui_session, artifact
// bundles, diagnostics, CLI outputs) changes shape, and no existing reader
// consumes it.
//
// M8b provides the model, a DETERMINISTIC serializer (fixed field order,
// stable formatting — byte-identical output for equal inputs), and a
// parser/loader. The recording writers that create manifests on disk —
// including the atomic .tmp + rename finalization — belong to M8c/M8d.

#pragma once

#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "mscal/core/expected.hpp"
#include "mscal/sources/live_common/live_source_stats.hpp"

namespace mscal::sources::live_common {

inline constexpr std::string_view kLiveSourceManifestSchema =
    "mscal.live_source_manifest.v1";

// Recording completion state (§7.3–§7.4): "recording" while in progress
// (recoverable-partial marker after a crash), "complete" after a clean
// stop, "partial" after disconnect/interrupted capture, "failed" when the
// writer itself failed (encode/sidecar error); partial and failed data
// stays on disk for inspection and is never silently overwritten.
inline constexpr std::string_view kManifestStatusRecording = "recording";
inline constexpr std::string_view kManifestStatusComplete  = "complete";
inline constexpr std::string_view kManifestStatusPartial   = "partial";
inline constexpr std::string_view kManifestStatusFailed    = "failed";

// Writer-side accounting (M8c+ recording pipelines). Optional block:
// manifests written before a recording wave simply omit it.
struct LiveRecordingWriterCounters {
  std::uint64_t writer_consumed{0};   // envelopes popped from the queue
  std::uint64_t items_written{0};     // image files / CSV rows on disk
  std::uint64_t invalid_payloads{0};  // writer-side validation rejections
  std::uint64_t encode_failures{0};   // payload → file encoding failures
  std::uint64_t sidecar_failures{0};  // sidecar/index write failures

  friend bool operator==(const LiveRecordingWriterCounters&,
                         const LiveRecordingWriterCounters&) = default;
};

struct LiveSourceManifest {
  std::string schema{kLiveSourceManifestSchema};
  std::string source_type;   // "camera" | "imu"
  std::string source_id;
  std::string backend_name;
  std::string status{kManifestStatusRecording};

  // Timestamp policy actually used for the recording: "sync" | "device" |
  // "host" (live_timestamp_source_name), fixed for the whole recording.
  std::string timestamp_policy{"host"};
  std::string device_clock_domain{"none"};  // live_clock_domain_name

  // Capability report of the producing backend, in emission order.
  std::vector<std::pair<std::string, bool>> capabilities;

  // Recording window, in selected/session time (§5.1).
  std::optional<std::int64_t> recording_started_ns;
  std::optional<std::int64_t> recording_ended_ns;
  std::optional<std::int64_t> first_selected_timestamp_ns;
  std::optional<std::int64_t> last_selected_timestamp_ns;

  // Full loss/continuity accounting (no single ambiguous "dropped" count).
  LiveSourceStats counters;

  // Writer-side accounting, present once a recording pipeline produced
  // this manifest (M8c camera, M8d IMU).
  std::optional<LiveRecordingWriterCounters> writer_counters;

  // Source configuration summary, in emission order (values are strings so
  // camera and IMU configs share one manifest shape).
  std::vector<std::pair<std::string, std::string>> config_summary;
};

// Deterministic YAML serialization: fixed field order, stable integer and
// boolean formatting, minimal quoting. Equal manifests produce
// byte-identical strings.
std::string serialize_live_source_manifest(const LiveSourceManifest& manifest);

// Parse from a YAML string. Fails with SchemaMismatch on a wrong/missing
// schema id and ParseError on malformed documents or fields.
::mscal::Expected<LiveSourceManifest> parse_live_source_manifest(
    const std::string& yaml_text);

// Load from a file (IoError when unreadable, then parse rules above).
::mscal::Expected<LiveSourceManifest> load_live_source_manifest(
    const std::filesystem::path& path);

}  // namespace mscal::sources::live_common
