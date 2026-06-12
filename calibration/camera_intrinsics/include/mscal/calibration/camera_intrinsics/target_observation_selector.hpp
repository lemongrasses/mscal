// target_observation_selector — deterministic pre-calibration view selection (M5aq).

#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "mscal/calibration/camera_intrinsics/target_observations_reader.hpp"
#include "mscal/core/expected.hpp"

namespace mscal::calibration::camera_intrinsics {

enum class TargetObservationSelectionStrategy {
  UniformByObservationOrder,
  UniformByFrameIndex,
  UniformByTimestamp,
};

struct TargetObservationSelectionOptions {
  TargetObservationSelectionStrategy strategy{
      TargetObservationSelectionStrategy::UniformByObservationOrder};
  std::size_t max_views{0};
};

struct TargetObservationSelectionReport {
  std::string schema{"mscal.target_observation_selection_report.v1"};
  std::string input_path;
  std::string output_observations_path;
  std::string strategy;
  std::size_t requested_max_views{0};
  std::size_t input_view_count{0};
  std::size_t selected_view_count{0};
  std::size_t dropped_view_count{0};
  std::size_t input_corner_count{0};
  std::size_t selected_corner_count{0};
  std::vector<std::size_t> selected_original_indices;
  std::vector<int>         selected_frame_indices;
  std::int64_t             selected_timestamp_min_ns{0};
  std::int64_t             selected_timestamp_max_ns{0};
  std::vector<std::string> warnings;
  bool                     deterministic{true};
};

struct TargetObservationSelectionResult {
  TargetObservationsYamlDocument document;
  TargetObservationSelectionReport report;
};

::mscal::Expected<TargetObservationSelectionStrategy>
parse_target_observation_selection_strategy(std::string_view name);

::mscal::Expected<std::string> selection_strategy_name(
    TargetObservationSelectionStrategy strategy);

::mscal::Expected<std::vector<std::size_t>> uniform_sample_indices(
    std::size_t count, std::size_t max_views);

::mscal::Expected<TargetObservationSelectionResult> select_target_observations(
    const TargetObservationsYamlDocument& input,
    const TargetObservationSelectionOptions& options);

Status save_target_observation_selection_report(
    const TargetObservationSelectionReport& report,
    const std::filesystem::path& path);

}  // namespace mscal::calibration::camera_intrinsics
