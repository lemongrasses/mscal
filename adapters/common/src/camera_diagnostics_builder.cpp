#include "mscal/adapters/common/camera_diagnostics_builder.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <filesystem>
#include <string>

namespace mscal::adapters::common {
namespace {

constexpr const char* kPlaceholderWarning     = "timestamps_not_provided";
constexpr const char* kDiagnosticsPlaceholder = "timestamps_are_placeholder";

std::string to_lower(std::string s) {
  for (auto& c : s) {
    c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  }
  return s;
}

bool warning_list_contains(const std::vector<std::string>& warnings,
                           const char*                      needle) {
  return std::find(warnings.begin(), warnings.end(), needle) != warnings.end();
}

bool timestamps_are_real(const CameraAdapterMetadata& metadata) {
  if (!metadata.timestamp_source) return false;
  const std::string& src = *metadata.timestamp_source;
  return src == "sidecar_csv" || src == "euroc_data_csv";
}

std::string extension_key(const std::string& path) {
  const auto ext = std::filesystem::path{path}.extension().string();
  if (ext.empty()) return {};
  return to_lower(ext);
}

void append_unique_warning(std::vector<std::string>& warnings,
                           const std::string&        msg) {
  if (!warning_list_contains(warnings, msg.c_str())) {
    warnings.push_back(msg);
  }
}

}  // namespace

CameraDatasetDiagnostics build_camera_diagnostics(
    const CameraDataset&         dataset,
    const CameraAdapterMetadata& metadata,
    double                       gap_threshold_factor) {
  CameraDatasetDiagnostics d;

  d.input_path       = metadata.input_path.empty() ? dataset.metadata.input_path
                                                   : metadata.input_path;
  d.sensor_id        = dataset.sensor_id;
  d.adapter_name     = metadata.adapter_name;
  d.detected_format  = metadata.detected_format;
  d.warnings         = metadata.warnings;
  d.rejection_reasons = metadata.rejection_reasons;

  if (metadata.timestamp_file) {
    d.timestamp_file = *metadata.timestamp_file;
  }
  if (metadata.timestamp_unit_inferred) {
    d.timestamp_unit_inferred = *metadata.timestamp_unit_inferred;
  }

  const std::int64_t n = static_cast<std::int64_t>(dataset.frames.size());
  d.frame_count          = metadata.frame_count.value_or(n);
  d.accepted_frame_count = n;

  if (dataset.frames.empty()) {
    d.timestamp_source        = "none";
    d.timestamps_provided     = false;
    d.timestamps_placeholder  = true;
    append_unique_warning(d.warnings, "empty camera dataset");
    append_unique_warning(d.warnings, kDiagnosticsPlaceholder);
    return d;
  }

  d.first_frame_path = dataset.frames.front().image.path;
  d.last_frame_path  = dataset.frames.back().image.path;

  for (const auto& frame : dataset.frames) {
    const std::string ext = extension_key(frame.image.path);
    if (!ext.empty()) {
      ++d.image_extension_counts[ext];
    }
  }

  const bool real_ts =
      timestamps_are_real(metadata) &&
      !warning_list_contains(metadata.warnings, kPlaceholderWarning);

  d.timestamps_provided    = real_ts;
  d.timestamps_placeholder = !real_ts;

  if (real_ts) {
    d.timestamp_source = *metadata.timestamp_source;
  } else if (metadata.timestamp_source && !metadata.timestamp_source->empty()) {
    d.timestamp_source = *metadata.timestamp_source;
  } else {
    d.timestamp_source = "none";
  }

  if (!real_ts) {
    append_unique_warning(d.warnings, kDiagnosticsPlaceholder);
    d.first_timestamp_ns = dataset.frames.front().t.nanoseconds();
    d.last_timestamp_ns  = dataset.frames.back().t.nanoseconds();
    return d;
  }

  // ---- Real timestamp statistics --------------------------------------------
  const std::int64_t first_ns = dataset.frames.front().t.nanoseconds();
  const std::int64_t last_ns  = dataset.frames.back().t.nanoseconds();
  d.first_timestamp_ns = first_ns;
  d.last_timestamp_ns  = last_ns;
  d.duration_s =
      static_cast<double>(last_ns - first_ns) * 1.0e-9;

  std::vector<double> dts;
  dts.reserve(dataset.frames.size() > 1 ? dataset.frames.size() - 1 : 0);
  std::int64_t non_mono = 0;
  std::int64_t dups     = 0;
  double       max_dt   = 0.0;

  for (std::size_t i = 1; i < dataset.frames.size(); ++i) {
    const std::int64_t dt_ns =
        dataset.frames[i].t.nanoseconds() -
        dataset.frames[i - 1].t.nanoseconds();
    const double dt = static_cast<double>(dt_ns) * 1.0e-9;
    if (dt_ns < 0) {
      ++non_mono;
    } else if (dt_ns == 0) {
      ++dups;
    } else {
      dts.push_back(dt);
      if (dt > max_dt) max_dt = dt;
    }
  }

  d.non_monotonic_count       = non_mono;
  d.duplicate_timestamp_count = dups;
  d.timestamp_monotonic       = (non_mono == 0 && dups == 0);
  d.max_gap_s                 = max_dt;

  double median_dt = 0.0;
  double mean_dt   = 0.0;
  if (!dts.empty()) {
    const std::size_t mid = dts.size() / 2;
    std::nth_element(dts.begin(),
                     dts.begin() + static_cast<std::ptrdiff_t>(mid),
                     dts.end());
    median_dt = dts[mid];
    double sum = 0.0;
    for (double v : dts) sum += v;
    mean_dt = sum / static_cast<double>(dts.size());
  }

  d.median_dt_s    = median_dt;
  d.mean_dt_s      = mean_dt;
  d.sample_rate_hz = (median_dt > 0.0) ? (1.0 / median_dt) : 0.0;

  const double gap_threshold =
      (median_dt > 0.0) ? gap_threshold_factor * median_dt : 0.0;
  d.gap_threshold_s = gap_threshold;

  std::int64_t gap_count = 0;
  if (gap_threshold > 0.0) {
    for (double dt : dts) {
      if (dt > gap_threshold) ++gap_count;
    }
  }
  d.gap_count = gap_count;

  if (d.duration_s <= 0.0 && n > 1) {
    append_unique_warning(d.warnings,
                        "non-positive duration from timestamps");
  }

  return d;
}

}  // namespace mscal::adapters::common
