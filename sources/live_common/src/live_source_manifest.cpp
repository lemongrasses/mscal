#include "mscal/sources/live_common/live_source_manifest.hpp"

#include <fstream>
#include <sstream>

#include <yaml-cpp/yaml.h>

#include "mscal/core/status.hpp"

namespace mscal::sources::live_common {
namespace {

// Minimal deterministic scalar quoting: bare identifiers stay bare; empty
// strings and strings with YAML-significant characters get double quotes.
bool needs_quoting(const std::string& s) {
  if (s.empty()) return true;
  if (s.front() == ' ' || s.back() == ' ') return true;
  for (const char c : s) {
    if (c == ':' || c == '#' || c == '"' || c == '\'' || c == '\n' ||
        c == '{' || c == '}' || c == '[' || c == ']' || c == ',' ||
        c == '&' || c == '*' || c == '%' || c == '@' || c == '`') {
      return true;
    }
  }
  return false;
}

std::string yaml_scalar(const std::string& s) {
  if (!needs_quoting(s)) return s;
  std::string out{"\""};
  for (const char c : s) {
    if (c == '"' || c == '\\') out.push_back('\\');
    if (c == '\n') {
      out += "\\n";
      continue;
    }
    out.push_back(c);
  }
  out.push_back('"');
  return out;
}

void emit_optional_i64(std::ostringstream& out, const char* key,
                       const std::optional<std::int64_t>& value) {
  if (value.has_value()) {
    out << "  " << key << ": " << *value << "\n";
  }
}

::mscal::Status parse_error(const std::string& message) {
  return ::mscal::Status::fail(::mscal::ErrorCode::ParseError,
                               "live_source_manifest: " + message);
}

bool read_u64(const YAML::Node& node, const char* key, std::uint64_t& out,
              std::string& error) {
  const YAML::Node v = node[key];
  if (!v || !v.IsScalar()) {
    error = std::string{"missing counter: "} + key;
    return false;
  }
  try {
    out = v.as<std::uint64_t>();
  } catch (const YAML::Exception&) {
    error = std::string{"invalid counter value for: "} + key;
    return false;
  }
  return true;
}

std::optional<std::int64_t> read_optional_i64(const YAML::Node& node,
                                              const char* key) {
  const YAML::Node v = node[key];
  if (!v || !v.IsScalar()) return std::nullopt;
  try {
    return v.as<std::int64_t>();
  } catch (const YAML::Exception&) {
    return std::nullopt;
  }
}

}  // namespace

std::string serialize_live_source_manifest(
    const LiveSourceManifest& manifest) {
  std::ostringstream out;
  out << "schema: " << yaml_scalar(manifest.schema) << "\n";
  out << "source_type: " << yaml_scalar(manifest.source_type) << "\n";
  out << "source_id: " << yaml_scalar(manifest.source_id) << "\n";
  out << "backend_name: " << yaml_scalar(manifest.backend_name) << "\n";
  out << "status: " << yaml_scalar(manifest.status) << "\n";
  out << "timestamp_policy: " << yaml_scalar(manifest.timestamp_policy)
      << "\n";
  out << "device_clock_domain: "
      << yaml_scalar(manifest.device_clock_domain) << "\n";

  // Originals are always preserved next to the normalized value; recorded
  // here so a reader of the manifest alone knows the convention (§5.4).
  out << "timestamp_convention:\n";
  out << "  selected_field: selected_ns\n";
  out << "  selected_unit: nanoseconds\n";
  out << "  originals_preserved: true\n";

  out << "capabilities:";
  if (manifest.capabilities.empty()) {
    out << " {}\n";
  } else {
    out << "\n";
    for (const auto& [name, supported] : manifest.capabilities) {
      out << "  " << yaml_scalar(name) << ": "
          << (supported ? "true" : "false") << "\n";
    }
  }

  out << "recording:\n";
  out << "  status: " << yaml_scalar(manifest.status) << "\n";
  emit_optional_i64(out, "started_ns", manifest.recording_started_ns);
  emit_optional_i64(out, "ended_ns", manifest.recording_ended_ns);
  emit_optional_i64(out, "first_selected_timestamp_ns",
                    manifest.first_selected_timestamp_ns);
  emit_optional_i64(out, "last_selected_timestamp_ns",
                    manifest.last_selected_timestamp_ns);

  const LiveSourceStats& c = manifest.counters;
  out << "counters:\n";
  out << "  received_from_backend: " << c.received_from_backend << "\n";
  out << "  recording_accepted: " << c.recording_accepted << "\n";
  out << "  recording_rejected_overflow: " << c.recording_rejected_overflow
      << "\n";
  out << "  recording_rejected_invalid: " << c.recording_rejected_invalid
      << "\n";
  out << "  recording_rejected_closed: " << c.recording_rejected_closed
      << "\n";
  out << "  preview_published: " << c.preview_published << "\n";
  out << "  preview_replaced: " << c.preview_replaced << "\n";
  out << "  advisory_published: " << c.advisory_published << "\n";
  out << "  advisory_replaced: " << c.advisory_replaced << "\n";
  out << "  sequence_gaps: " << c.sequence_gaps << "\n";
  out << "  timestamp_repeated: " << c.timestamp_repeated << "\n";
  out << "  timestamp_regressed: " << c.timestamp_regressed << "\n";
  out << "  timestamp_repaired: " << c.timestamp_repaired << "\n";
  out << "  timestamp_overflow: " << c.timestamp_overflow << "\n";
  out << "  backend_reported_drops: " << c.backend_reported_drops << "\n";

  if (manifest.writer_counters.has_value()) {
    const LiveRecordingWriterCounters& w = *manifest.writer_counters;
    out << "writer:\n";
    out << "  writer_consumed: " << w.writer_consumed << "\n";
    out << "  items_written: " << w.items_written << "\n";
    out << "  invalid_payloads: " << w.invalid_payloads << "\n";
    out << "  encode_failures: " << w.encode_failures << "\n";
    out << "  sidecar_failures: " << w.sidecar_failures << "\n";
  }

  out << "config:";
  if (manifest.config_summary.empty()) {
    out << " {}\n";
  } else {
    out << "\n";
    for (const auto& [key, value] : manifest.config_summary) {
      out << "  " << yaml_scalar(key) << ": " << yaml_scalar(value) << "\n";
    }
  }
  return out.str();
}

::mscal::Expected<LiveSourceManifest> parse_live_source_manifest(
    const std::string& yaml_text) {
  YAML::Node root;
  try {
    root = YAML::Load(yaml_text);
  } catch (const YAML::Exception& e) {
    return parse_error(std::string{"malformed YAML: "} + e.what());
  }
  if (!root.IsMap()) {
    return parse_error("document root is not a mapping");
  }

  const YAML::Node schema = root["schema"];
  if (!schema || !schema.IsScalar()) {
    return ::mscal::Status::fail(::mscal::ErrorCode::SchemaMismatch,
                                 "live_source_manifest: missing schema field");
  }
  if (schema.as<std::string>() != kLiveSourceManifestSchema) {
    return ::mscal::Status::fail(
        ::mscal::ErrorCode::SchemaMismatch,
        "live_source_manifest: unsupported schema: " +
            schema.as<std::string>());
  }

  LiveSourceManifest m;
  m.schema = schema.as<std::string>();

  const auto read_string = [&root](const char* key,
                                   std::string& out) -> bool {
    const YAML::Node v = root[key];
    if (!v || !v.IsScalar()) return false;
    out = v.as<std::string>();
    return true;
  };

  if (!read_string("source_type", m.source_type)) {
    return parse_error("missing source_type");
  }
  if (m.source_type != "camera" && m.source_type != "imu") {
    return parse_error("source_type must be camera or imu, got: " +
                       m.source_type);
  }
  if (!read_string("source_id", m.source_id)) {
    return parse_error("missing source_id");
  }
  if (!read_string("backend_name", m.backend_name)) {
    return parse_error("missing backend_name");
  }
  if (!read_string("status", m.status)) {
    return parse_error("missing status");
  }
  if (m.status != kManifestStatusRecording &&
      m.status != kManifestStatusComplete &&
      m.status != kManifestStatusPartial &&
      m.status != kManifestStatusFailed) {
    return parse_error(
        "status must be recording, complete, partial, or failed");
  }
  if (!read_string("timestamp_policy", m.timestamp_policy)) {
    return parse_error("missing timestamp_policy");
  }
  if (!parse_live_timestamp_source(m.timestamp_policy).has_value()) {
    return parse_error("timestamp_policy must be sync, device, or host");
  }
  if (!read_string("device_clock_domain", m.device_clock_domain)) {
    return parse_error("missing device_clock_domain");
  }
  if (!parse_live_clock_domain(m.device_clock_domain).has_value()) {
    return parse_error("unknown device_clock_domain: " +
                       m.device_clock_domain);
  }

  const YAML::Node caps = root["capabilities"];
  if (caps && caps.IsMap()) {
    for (const auto& kv : caps) {
      m.capabilities.emplace_back(kv.first.as<std::string>(),
                                  kv.second.as<bool>(false));
    }
  }

  const YAML::Node rec = root["recording"];
  if (rec && rec.IsMap()) {
    m.recording_started_ns = read_optional_i64(rec, "started_ns");
    m.recording_ended_ns   = read_optional_i64(rec, "ended_ns");
    m.first_selected_timestamp_ns =
        read_optional_i64(rec, "first_selected_timestamp_ns");
    m.last_selected_timestamp_ns =
        read_optional_i64(rec, "last_selected_timestamp_ns");
  }

  const YAML::Node counters = root["counters"];
  if (!counters || !counters.IsMap()) {
    return parse_error("missing counters block");
  }
  std::string err;
  LiveSourceStats& c = m.counters;
  if (!read_u64(counters, "received_from_backend", c.received_from_backend,
                err) ||
      !read_u64(counters, "recording_accepted", c.recording_accepted, err) ||
      !read_u64(counters, "recording_rejected_overflow",
                c.recording_rejected_overflow, err) ||
      !read_u64(counters, "recording_rejected_invalid",
                c.recording_rejected_invalid, err) ||
      !read_u64(counters, "recording_rejected_closed",
                c.recording_rejected_closed, err) ||
      !read_u64(counters, "preview_published", c.preview_published, err) ||
      !read_u64(counters, "preview_replaced", c.preview_replaced, err) ||
      !read_u64(counters, "advisory_published", c.advisory_published, err) ||
      !read_u64(counters, "advisory_replaced", c.advisory_replaced, err) ||
      !read_u64(counters, "sequence_gaps", c.sequence_gaps, err) ||
      !read_u64(counters, "timestamp_repeated", c.timestamp_repeated, err) ||
      !read_u64(counters, "timestamp_regressed", c.timestamp_regressed,
                err) ||
      !read_u64(counters, "timestamp_repaired", c.timestamp_repaired, err) ||
      !read_u64(counters, "timestamp_overflow", c.timestamp_overflow, err) ||
      !read_u64(counters, "backend_reported_drops", c.backend_reported_drops,
                err)) {
    return parse_error(err);
  }

  const YAML::Node writer = root["writer"];
  if (writer && writer.IsMap()) {
    LiveRecordingWriterCounters w;
    if (!read_u64(writer, "writer_consumed", w.writer_consumed, err) ||
        !read_u64(writer, "items_written", w.items_written, err) ||
        !read_u64(writer, "invalid_payloads", w.invalid_payloads, err) ||
        !read_u64(writer, "encode_failures", w.encode_failures, err) ||
        !read_u64(writer, "sidecar_failures", w.sidecar_failures, err)) {
      return parse_error(err);
    }
    m.writer_counters = w;
  }

  const YAML::Node config = root["config"];
  if (config && config.IsMap()) {
    for (const auto& kv : config) {
      m.config_summary.emplace_back(kv.first.as<std::string>(),
                                    kv.second.as<std::string>(""));
    }
  }

  return m;
}

::mscal::Expected<LiveSourceManifest> load_live_source_manifest(
    const std::filesystem::path& path) {
  std::ifstream in(path);
  if (!in) {
    return ::mscal::Status::fail(
        ::mscal::ErrorCode::IoError,
        "live_source_manifest: cannot open: " + path.string());
  }
  std::ostringstream text;
  text << in.rdbuf();
  return parse_live_source_manifest(text.str());
}

}  // namespace mscal::sources::live_common
