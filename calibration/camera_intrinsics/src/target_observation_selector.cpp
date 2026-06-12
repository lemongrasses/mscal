#include "mscal/calibration/camera_intrinsics/target_observation_selector.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <sstream>

#include "mscal/core/error_codes.hpp"

namespace mscal::calibration::camera_intrinsics {
namespace {

using ::mscal::ErrorCode;
using ::mscal::Expected;
using ::mscal::Status;

Expected<std::string> emit(const YAML::Node& root) {
  try {
    std::ostringstream ss;
    ss << root;
    return ss.str();
  } catch (const std::exception& e) {
    return Status::fail(ErrorCode::IoError,
                        std::string{"YAML emit failed: "} + e.what());
  }
}

Status write_file(const std::filesystem::path& path, const std::string& contents) {
  std::ofstream out{path};
  if (!out) {
    return Status::fail(ErrorCode::IoError,
                        "cannot open file for write: " + path.string());
  }
  out << contents;
  return out.good() ? Status{}
                    : Status::fail(ErrorCode::IoError,
                                   "write failed: " + path.string());
}

std::size_t count_corners(const TargetObservationsYamlDocument& doc) {
  std::size_t n = 0;
  for (const auto& obs : doc.observations) {
    n += obs.point_count();
  }
  return n;
}

TargetObservationsYamlDocument subset_document(
    const TargetObservationsYamlDocument& input,
    const std::vector<std::size_t>& indices) {
  TargetObservationsYamlDocument out = input;
  out.observations.clear();
  out.observation_frame_indices.clear();
  out.observation_frame_paths.clear();

  for (const auto idx : indices) {
    out.observations.push_back(input.observations[idx]);
    out.observation_frame_indices.push_back(input.observation_frame_indices[idx]);
    out.observation_frame_paths.push_back(input.observation_frame_paths[idx]);
  }

  out.successful_frame_count = static_cast<int>(out.observations.size());
  return out;
}

struct IndexedView {
  std::size_t original_index{0};
  int         frame_index{0};
  std::int64_t timestamp_ns{0};
};

Expected<std::vector<std::size_t>> indices_for_strategy(
    const TargetObservationsYamlDocument& input,
    TargetObservationSelectionStrategy strategy,
    std::size_t max_views) {
  const std::size_t count = input.observations.size();
  if (count != input.observation_frame_indices.size() ||
      count != input.observation_frame_paths.size()) {
    return Status::fail(ErrorCode::InvalidArgument,
                        "input observations metadata size mismatch");
  }

  auto sampled = uniform_sample_indices(count, max_views);
  if (!sampled.ok()) return sampled.error();

  if (strategy == TargetObservationSelectionStrategy::UniformByObservationOrder) {
    return sampled.value();
  }

  std::vector<IndexedView> views;
  views.reserve(count);
  for (std::size_t i = 0; i < count; ++i) {
    IndexedView v;
    v.original_index = i;
    v.frame_index    = input.observation_frame_indices[i];
    v.timestamp_ns   = input.observations[i].t.nanoseconds();
    views.push_back(v);
  }

  if (strategy == TargetObservationSelectionStrategy::UniformByFrameIndex) {
    std::stable_sort(views.begin(), views.end(),
                     [](const IndexedView& a, const IndexedView& b) {
                       return a.frame_index < b.frame_index;
                     });
  } else if (strategy == TargetObservationSelectionStrategy::UniformByTimestamp) {
    std::stable_sort(views.begin(), views.end(),
                     [](const IndexedView& a, const IndexedView& b) {
                       return a.timestamp_ns < b.timestamp_ns;
                     });
  }

  std::vector<std::size_t> sorted_indices;
  sorted_indices.reserve(views.size());
  for (const auto& v : views) {
    sorted_indices.push_back(v.original_index);
  }

  auto sorted_sampled = uniform_sample_indices(sorted_indices.size(), max_views);
  if (!sorted_sampled.ok()) return sorted_sampled.error();

  std::vector<std::size_t> selected;
  selected.reserve(sorted_sampled.value().size());
  for (const auto pos : sorted_sampled.value()) {
    selected.push_back(sorted_indices[pos]);
  }
  return selected;
}

}  // namespace

Expected<TargetObservationSelectionStrategy> parse_target_observation_selection_strategy(
    std::string_view name) {
  if (name == "uniform_by_observation_order") {
    return TargetObservationSelectionStrategy::UniformByObservationOrder;
  }
  if (name == "uniform_by_frame_index") {
    return TargetObservationSelectionStrategy::UniformByFrameIndex;
  }
  if (name == "uniform_by_timestamp") {
    return TargetObservationSelectionStrategy::UniformByTimestamp;
  }
  return Status::fail(ErrorCode::InvalidArgument,
                      "unsupported selection strategy: " + std::string{name});
}

Expected<std::string> selection_strategy_name(
    TargetObservationSelectionStrategy strategy) {
  switch (strategy) {
    case TargetObservationSelectionStrategy::UniformByObservationOrder:
      return std::string{"uniform_by_observation_order"};
    case TargetObservationSelectionStrategy::UniformByFrameIndex:
      return std::string{"uniform_by_frame_index"};
    case TargetObservationSelectionStrategy::UniformByTimestamp:
      return std::string{"uniform_by_timestamp"};
  }
  return Status::fail(ErrorCode::InvalidArgument, "unknown selection strategy");
}

Expected<std::vector<std::size_t>> uniform_sample_indices(std::size_t count,
                                                          std::size_t max_views) {
  if (max_views == 0) {
    return Status::fail(ErrorCode::InvalidArgument, "max_views must be > 0");
  }
  if (count == 0) {
    return Status::fail(ErrorCode::InvalidArgument, "no observations to select from");
  }
  if (max_views >= count) {
    std::vector<std::size_t> all(count);
    for (std::size_t i = 0; i < count; ++i) {
      all[i] = i;
    }
    return all;
  }
  if (max_views == 1) {
    return std::vector<std::size_t>{0};
  }

  std::vector<std::size_t> indices;
  indices.reserve(max_views);
  for (std::size_t k = 0; k < max_views; ++k) {
    const double pos =
        static_cast<double>(k) * static_cast<double>(count - 1) /
        static_cast<double>(max_views - 1);
    indices.push_back(static_cast<std::size_t>(std::llround(pos)));
  }

  std::vector<std::size_t> unique;
  unique.reserve(indices.size());
  for (const auto idx : indices) {
    if (unique.empty() || unique.back() != idx) {
      unique.push_back(idx);
    }
  }

  for (std::size_t j = 0; unique.size() < max_views && j < count; ++j) {
    if (std::find(unique.begin(), unique.end(), j) == unique.end()) {
      unique.push_back(j);
    }
  }

  if (unique.size() > max_views) {
    unique.resize(max_views);
  }
  return unique;
}

Expected<TargetObservationSelectionResult> select_target_observations(
    const TargetObservationsYamlDocument& input,
    const TargetObservationSelectionOptions& options) {
  if (input.observations.empty()) {
    return Status::fail(ErrorCode::InvalidArgument, "input has no observations");
  }

  auto indices =
      indices_for_strategy(input, options.strategy, options.max_views);
  if (!indices.ok()) return indices.error();

  TargetObservationSelectionResult result;
  result.document = subset_document(input, indices.value());

  auto strategy_name = selection_strategy_name(options.strategy);
  if (!strategy_name.ok()) return strategy_name.error();

  result.report.strategy            = strategy_name.value();
  result.report.requested_max_views = options.max_views;
  result.report.input_view_count    = input.observations.size();
  result.report.selected_view_count = result.document.observations.size();
  result.report.dropped_view_count =
      result.report.input_view_count - result.report.selected_view_count;
  result.report.input_corner_count    = count_corners(input);
  result.report.selected_corner_count = count_corners(result.document);
  result.report.selected_original_indices = indices.value();
  result.report.selected_frame_indices.clear();
  result.report.selected_frame_indices.reserve(indices.value().size());

  std::int64_t ts_min = std::numeric_limits<std::int64_t>::max();
  std::int64_t ts_max = std::numeric_limits<std::int64_t>::min();
  for (const auto idx : indices.value()) {
    result.report.selected_frame_indices.push_back(
        input.observation_frame_indices[idx]);
    const auto ts = input.observations[idx].t.nanoseconds();
    ts_min        = std::min(ts_min, ts);
    ts_max        = std::max(ts_max, ts);
  }
  result.report.selected_timestamp_min_ns = ts_min;
  result.report.selected_timestamp_max_ns = ts_max;
  result.report.deterministic             = true;

  return result;
}

Status save_target_observation_selection_report(
    const TargetObservationSelectionReport& report,
    const std::filesystem::path& path) {
  YAML::Node root;
  root["schema"]                   = report.schema;
  root["input_path"]               = report.input_path;
  root["output_observations_path"] = report.output_observations_path;
  root["strategy"]                 = report.strategy;
  root["requested_max_views"]      = report.requested_max_views;
  root["input_view_count"]         = report.input_view_count;
  root["selected_view_count"]      = report.selected_view_count;
  root["dropped_view_count"]       = report.dropped_view_count;
  root["input_corner_count"]       = report.input_corner_count;
  root["selected_corner_count"]    = report.selected_corner_count;

  YAML::Node orig{YAML::NodeType::Sequence};
  for (const auto idx : report.selected_original_indices) {
    orig.push_back(static_cast<int>(idx));
  }
  root["selected_original_indices"] = orig;

  YAML::Node frames{YAML::NodeType::Sequence};
  for (const auto fi : report.selected_frame_indices) {
    frames.push_back(fi);
  }
  root["selected_frame_indices"] = frames;

  YAML::Node ts_range;
  ts_range["min"] = report.selected_timestamp_min_ns;
  ts_range["max"] = report.selected_timestamp_max_ns;
  root["selected_timestamp_range_ns"] = ts_range;

  YAML::Node warnings{YAML::NodeType::Sequence};
  for (const auto& w : report.warnings) {
    warnings.push_back(w);
  }
  root["warnings"] = warnings;

  YAML::Node repro;
  repro["deterministic"] = report.deterministic;
  repro["seed"]          = YAML::Node(YAML::NodeType::Null);
  root["reproducibility"] = repro;

  auto txt = emit(root);
  if (!txt.ok()) return txt.error();
  return write_file(path, txt.value());
}

}  // namespace mscal::calibration::camera_intrinsics
