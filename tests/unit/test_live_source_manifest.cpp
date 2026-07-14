// M8b: source_manifest.yaml model — deterministic serialization and
// round-trip parsing (schema mscal.live_source_manifest.v1).

#include "check_macros.hpp"

#include <cstdio>
#include <filesystem>
#include <fstream>
#include <string>

#include "mscal/sources/live_common/live_source_manifest.hpp"

using namespace mscal::sources::live_common;

namespace {

LiveSourceManifest sample_manifest() {
  LiveSourceManifest m;
  m.source_type      = "camera";
  m.source_id        = "cam0";
  m.backend_name     = "fake_live_camera";
  m.status           = std::string{kManifestStatusComplete};
  m.timestamp_policy = "device";
  m.device_clock_domain = "device_monotonic";
  m.capabilities = {
      {"device_timestamps", true},
      {"synchronized_timestamps", false},
      {"device_discovery", false},
      {"reconnect", false},
  };
  m.recording_started_ns        = 1'000'000'000;
  m.recording_ended_ns          = 1'990'000'000;
  m.first_selected_timestamp_ns = 1'000'000'000;
  m.last_selected_timestamp_ns  = 1'957'000'000;
  m.counters.received_from_backend       = 30;
  m.counters.recording_accepted          = 28;
  m.counters.recording_rejected_overflow = 1;
  m.counters.recording_rejected_invalid  = 1;
  m.counters.preview_published           = 29;
  m.counters.preview_replaced            = 12;
  m.counters.advisory_published          = 29;
  m.counters.advisory_replaced           = 20;
  m.counters.sequence_gaps               = 2;
  m.counters.timestamp_repeated          = 1;
  m.counters.timestamp_regressed         = 1;
  m.counters.timestamp_repaired          = 2;
  m.counters.backend_reported_drops      = 3;
  m.config_summary = {
      {"sensor_id", "cam0"},
      {"device", "fake:0"},
      {"pixel_format", "gray8"},
      {"recording_queue_capacity", "64"},
  };
  return m;
}

}  // namespace

int main() {
  // --- deterministic serialization ---------------------------------------
  const LiveSourceManifest m = sample_manifest();
  const std::string text_a   = serialize_live_source_manifest(m);
  const std::string text_b   = serialize_live_source_manifest(m);
  MSCAL_CHECK(text_a == text_b);  // byte-identical for equal inputs

  // Fixed field order and stable formatting.
  MSCAL_CHECK(text_a.rfind("schema: mscal.live_source_manifest.v1\n", 0) == 0);
  MSCAL_CHECK(text_a.find("source_type: camera\n") != std::string::npos);
  MSCAL_CHECK(text_a.find("status: complete\n") != std::string::npos);
  MSCAL_CHECK(text_a.find("timestamp_policy: device\n") != std::string::npos);
  MSCAL_CHECK(text_a.find("device_timestamps: true\n") != std::string::npos);
  MSCAL_CHECK(text_a.find("originals_preserved: true\n") != std::string::npos);
  MSCAL_CHECK(text_a.find("recording_rejected_overflow: 1\n") !=
              std::string::npos);
  MSCAL_CHECK(text_a.find("backend_reported_drops: 3\n") !=
              std::string::npos);
  // Loss causes are separate fields, not one ambiguous count.
  MSCAL_CHECK(text_a.find("sequence_gaps: 2\n") != std::string::npos);
  MSCAL_CHECK(text_a.find("recording_rejected_invalid: 1\n") !=
              std::string::npos);

  // --- round-trip ---------------------------------------------------------
  {
    const auto parsed = parse_live_source_manifest(text_a);
    MSCAL_CHECK(parsed.ok());
    const LiveSourceManifest& p = parsed.value();
    MSCAL_CHECK(p.schema == m.schema);
    MSCAL_CHECK(p.source_type == m.source_type);
    MSCAL_CHECK(p.source_id == m.source_id);
    MSCAL_CHECK(p.backend_name == m.backend_name);
    MSCAL_CHECK(p.status == m.status);
    MSCAL_CHECK(p.timestamp_policy == m.timestamp_policy);
    MSCAL_CHECK(p.device_clock_domain == m.device_clock_domain);
    MSCAL_CHECK(p.capabilities == m.capabilities);
    MSCAL_CHECK(p.recording_started_ns == m.recording_started_ns);
    MSCAL_CHECK(p.recording_ended_ns == m.recording_ended_ns);
    MSCAL_CHECK(p.first_selected_timestamp_ns ==
                m.first_selected_timestamp_ns);
    MSCAL_CHECK(p.last_selected_timestamp_ns ==
                m.last_selected_timestamp_ns);
    MSCAL_CHECK_EQ(p.counters.received_from_backend,
                   m.counters.received_from_backend);
    MSCAL_CHECK_EQ(p.counters.recording_accepted,
                   m.counters.recording_accepted);
    MSCAL_CHECK_EQ(p.counters.recording_rejected_overflow,
                   m.counters.recording_rejected_overflow);
    MSCAL_CHECK_EQ(p.counters.recording_rejected_invalid,
                   m.counters.recording_rejected_invalid);
    MSCAL_CHECK_EQ(p.counters.preview_replaced, m.counters.preview_replaced);
    MSCAL_CHECK_EQ(p.counters.advisory_replaced,
                   m.counters.advisory_replaced);
    MSCAL_CHECK_EQ(p.counters.sequence_gaps, m.counters.sequence_gaps);
    MSCAL_CHECK_EQ(p.counters.timestamp_repaired,
                   m.counters.timestamp_repaired);
    MSCAL_CHECK_EQ(p.counters.backend_reported_drops,
                   m.counters.backend_reported_drops);
    MSCAL_CHECK(p.config_summary == m.config_summary);

    // Serializing the parsed manifest reproduces the exact bytes.
    MSCAL_CHECK(serialize_live_source_manifest(p) == text_a);
  }

  // --- partial-state manifest without recording window --------------------
  {
    LiveSourceManifest partial = sample_manifest();
    partial.status = std::string{kManifestStatusPartial};
    partial.recording_ended_ns.reset();
    partial.last_selected_timestamp_ns.reset();
    const std::string text = serialize_live_source_manifest(partial);
    MSCAL_CHECK(text.find("ended_ns") == std::string::npos);
    const auto parsed = parse_live_source_manifest(text);
    MSCAL_CHECK(parsed.ok());
    MSCAL_CHECK(parsed.value().status == kManifestStatusPartial);
    MSCAL_CHECK(!parsed.value().recording_ended_ns.has_value());
    MSCAL_CHECK(parsed.value().recording_started_ns.has_value());
  }

  // --- writer counters (M8c) and failed status round-trip ------------------
  {
    LiveSourceManifest w = sample_manifest();
    w.status = std::string{kManifestStatusFailed};
    LiveRecordingWriterCounters wc;
    wc.writer_consumed  = 9;
    wc.items_written    = 7;
    wc.invalid_payloads = 1;
    wc.encode_failures  = 1;
    wc.sidecar_failures = 0;
    w.writer_counters = wc;
    const std::string text = serialize_live_source_manifest(w);
    MSCAL_CHECK(text.find("writer:\n") != std::string::npos);
    MSCAL_CHECK(text.find("items_written: 7\n") != std::string::npos);
    MSCAL_CHECK(text.find("status: failed\n") != std::string::npos);
    const auto parsed = parse_live_source_manifest(text);
    MSCAL_CHECK(parsed.ok());
    MSCAL_CHECK(parsed.value().status == kManifestStatusFailed);
    MSCAL_CHECK(parsed.value().writer_counters.has_value());
    MSCAL_CHECK(parsed.value().writer_counters == w.writer_counters);
    MSCAL_CHECK(serialize_live_source_manifest(parsed.value()) == text);
    // Manifests without a writer block still parse (M8b compatibility).
    MSCAL_CHECK(!parse_live_source_manifest(text_a).value()
                     .writer_counters.has_value());
  }

  // --- schema and validation failures -------------------------------------
  {
    std::string wrong = text_a;
    const std::string from{"mscal.live_source_manifest.v1"};
    wrong.replace(wrong.find(from), from.size(),
                  "mscal.live_source_manifest.v9");
    const auto parsed = parse_live_source_manifest(wrong);
    MSCAL_CHECK(!parsed.ok());
    MSCAL_CHECK_EQ(parsed.code(), mscal::ErrorCode::SchemaMismatch);
  }
  {
    const auto parsed = parse_live_source_manifest("not: [valid");
    MSCAL_CHECK(!parsed.ok());
  }
  {
    // Missing counters block is a parse error, not a silent default.
    const auto parsed = parse_live_source_manifest(
        "schema: mscal.live_source_manifest.v1\n"
        "source_type: imu\n"
        "source_id: imu0\n"
        "backend_name: fake_live_imu\n"
        "status: recording\n"
        "timestamp_policy: host\n"
        "device_clock_domain: none\n");
    MSCAL_CHECK(!parsed.ok());
    MSCAL_CHECK_EQ(parsed.code(), mscal::ErrorCode::ParseError);
  }
  {
    // Invalid enumerations are rejected.
    std::string bad = text_a;
    const std::string from{"timestamp_policy: device"};
    bad.replace(bad.find(from), from.size(), "timestamp_policy: wall");
    MSCAL_CHECK(!parse_live_source_manifest(bad).ok());
  }

  // --- file loader ---------------------------------------------------------
  {
    const std::filesystem::path path =
        std::filesystem::temp_directory_path() /
        "mscal_m8b_source_manifest_test.yaml";
    {
      std::ofstream out(path);
      out << text_a;
    }
    const auto loaded = load_live_source_manifest(path);
    MSCAL_CHECK(loaded.ok());
    MSCAL_CHECK(loaded.value().source_id == "cam0");
    std::error_code ec;
    std::filesystem::remove(path, ec);

    const auto missing = load_live_source_manifest(
        std::filesystem::temp_directory_path() /
        "mscal_m8b_source_manifest_missing.yaml");
    MSCAL_CHECK(!missing.ok());
    MSCAL_CHECK_EQ(missing.code(), mscal::ErrorCode::IoError);
  }

  MSCAL_TEST_REPORT("unit_live_source_manifest");
}
