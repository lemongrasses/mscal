// Unit tests for M5aq target observation selector.

#include "check_macros.hpp"

#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include "mscal/calibration/camera_intrinsics/target_observation_selector.hpp"
#include "mscal/calibration/camera_intrinsics/target_observations_reader.hpp"
#include "mscal/calibration/camera_intrinsics/target_observations_writer.hpp"
#include "mscal/core/error_codes.hpp"

using mscal::ErrorCode;
using mscal::calibration::camera_intrinsics::TargetObservationSelectionOptions;
using mscal::calibration::camera_intrinsics::TargetObservationSelectionStrategy;
using mscal::calibration::camera_intrinsics::TargetObservationsYamlDocument;
using mscal::calibration::camera_intrinsics::parse_target_observation_selection_strategy;
using mscal::calibration::camera_intrinsics::read_target_observations_yaml;
using mscal::calibration::camera_intrinsics::read_target_observations_yaml_from_string;
using mscal::calibration::camera_intrinsics::save_target_observations_yaml;
using mscal::calibration::camera_intrinsics::select_target_observations;
using mscal::calibration::camera_intrinsics::uniform_sample_indices;

namespace {

#ifndef MSCAL_TEST_FIXTURE_ROOT
#define MSCAL_TEST_FIXTURE_ROOT "tests/fixtures"
#endif

std::filesystem::path fixture_path(const char* name) {
  return std::filesystem::path{MSCAL_TEST_FIXTURE_ROOT} / "target_observations" /
         name;
}

std::string make_multi_view_yaml(int view_count) {
  std::string yaml = R"(
schema: mscal.target_observations.v1
sensor_id: camera:cam0
detector_name: test_fixture
target_type: checkerboard
target_config:
  checkerboard_rows: 7
  checkerboard_cols: 10
  square_size: 0.04
frame_count: )";
  yaml += std::to_string(view_count);
  yaml += R"(
successful_frame_count: )";
  yaml += std::to_string(view_count);
  yaml += R"(
failed_frame_count: 0
observations:
)";
  for (int i = 0; i < view_count; ++i) {
    const int frame = 100 + i * 10;
    const long long ts = 1403709000000000000LL + static_cast<long long>(i) * 1000000000LL;
    yaml += "  - frame_index: " + std::to_string(frame) + "\n";
    yaml += "    frame_path: /tmp/frame_" + std::to_string(i) + ".png\n";
    yaml += "    timestamp_ns: " + std::to_string(ts) + "\n";
    yaml += R"(    target_type: checkerboard
    success: true
    corner_count: 1
    corners:
      - id: 0
        image_x: 10.0
        image_y: 20.0
        object_x: 0.0
        object_y: 0.0
        object_z: 0.0
)";
  }
  return yaml;
}

}  // namespace

int main() {
  {
    auto idx = uniform_sample_indices(10, 3);
    MSCAL_CHECK(idx.ok());
    MSCAL_CHECK_EQ(idx.value().size(), static_cast<std::size_t>(3));
    MSCAL_CHECK_EQ(idx.value()[0], static_cast<std::size_t>(0));
    MSCAL_CHECK_EQ(idx.value()[1], static_cast<std::size_t>(5));
    MSCAL_CHECK_EQ(idx.value()[2], static_cast<std::size_t>(9));
  }

  {
    auto all = uniform_sample_indices(10, 10);
    MSCAL_CHECK(all.ok());
    MSCAL_CHECK_EQ(all.value().size(), static_cast<std::size_t>(10));
    auto more = uniform_sample_indices(10, 20);
    MSCAL_CHECK(more.ok());
    MSCAL_CHECK_EQ(more.value().size(), static_cast<std::size_t>(10));
  }

  {
    MSCAL_CHECK(!uniform_sample_indices(10, 0).ok());
    MSCAL_CHECK_EQ(uniform_sample_indices(10, 0).code(), ErrorCode::InvalidArgument);
  }

  {
    auto doc = read_target_observations_yaml_from_string(make_multi_view_yaml(10));
    MSCAL_CHECK(doc.ok());

    TargetObservationSelectionOptions opts;
    opts.strategy  = TargetObservationSelectionStrategy::UniformByObservationOrder;
    opts.max_views = 3;
    auto a = select_target_observations(doc.value(), opts);
    auto b = select_target_observations(doc.value(), opts);
    MSCAL_CHECK(a.ok() && b.ok());
    MSCAL_CHECK(a.value().report.selected_original_indices ==
                b.value().report.selected_original_indices);
  }

  {
    auto doc = read_target_observations_yaml_from_string(make_multi_view_yaml(10));
    MSCAL_CHECK(doc.ok());
    TargetObservationSelectionOptions opts;
    opts.strategy  = TargetObservationSelectionStrategy::UniformByFrameIndex;
    opts.max_views = 3;
    auto sel = select_target_observations(doc.value(), opts);
    MSCAL_CHECK(sel.ok());
    MSCAL_CHECK_EQ(sel.value().report.selected_frame_indices.size(),
                   static_cast<std::size_t>(3));
    MSCAL_CHECK(sel.value().report.selected_frame_indices[0] == 100);
    MSCAL_CHECK(sel.value().report.selected_frame_indices[2] == 190);
  }

  {
    auto doc = read_target_observations_yaml(
        fixture_path("checkerboard_large_timestamp_ns.yaml"));
    MSCAL_CHECK(doc.ok());
    TargetObservationSelectionOptions opts;
    opts.strategy  = TargetObservationSelectionStrategy::UniformByTimestamp;
    opts.max_views = 1;
    auto sel = select_target_observations(doc.value(), opts);
    MSCAL_CHECK(sel.ok());
    MSCAL_CHECK(sel.value().document.observations[0].t.nanoseconds() ==
                1403708994187836928LL);
  }

  {
    auto parsed = parse_target_observation_selection_strategy(
        "uniform_by_observation_order");
    MSCAL_CHECK(parsed.ok());
    MSCAL_CHECK(!parse_target_observation_selection_strategy("invalid_strategy").ok());
  }

  {
    auto doc = read_target_observations_yaml_from_string(make_multi_view_yaml(5));
    MSCAL_CHECK(doc.ok());
    TargetObservationSelectionOptions opts;
    opts.strategy  = TargetObservationSelectionStrategy::UniformByObservationOrder;
    opts.max_views = 2;
    auto sel = select_target_observations(doc.value(), opts);
    MSCAL_CHECK(sel.ok());
    MSCAL_CHECK_EQ(sel.value().document.observations.size(), static_cast<std::size_t>(2));
    MSCAL_CHECK_EQ(sel.value().report.input_view_count, static_cast<std::size_t>(5));
    MSCAL_CHECK_EQ(sel.value().report.selected_view_count, static_cast<std::size_t>(2));
    MSCAL_CHECK_EQ(sel.value().report.dropped_view_count, static_cast<std::size_t>(3));
    MSCAL_CHECK_EQ(sel.value().report.input_corner_count, static_cast<std::size_t>(5));
    MSCAL_CHECK_EQ(sel.value().document.observation_frame_paths[1],
                   std::string{"/tmp/frame_4.png"});
    MSCAL_CHECK_EQ(sel.value().document.observations[0].point_count(),
                   static_cast<std::size_t>(1));
    MSCAL_CHECK(doc.value().sensor_id.to_string() ==
                sel.value().document.sensor_id.to_string());
    MSCAL_CHECK(sel.value().document.checkerboard_rows == 7);
  }

  {
    const auto path =
        std::filesystem::temp_directory_path() / "mscal_sel_writer_test.yaml";
    auto doc = read_target_observations_yaml_from_string(make_multi_view_yaml(3));
    MSCAL_CHECK(doc.ok());
    TargetObservationSelectionOptions opts;
    opts.max_views = 2;
    auto sel = select_target_observations(doc.value(), opts);
    MSCAL_CHECK(sel.ok());
    MSCAL_CHECK(save_target_observations_yaml(sel.value().document, path).ok());
    auto roundtrip = read_target_observations_yaml(path);
    std::filesystem::remove(path);
    MSCAL_CHECK(roundtrip.ok());
    MSCAL_CHECK_EQ(roundtrip.value().observations.size(), static_cast<std::size_t>(2));
    MSCAL_CHECK(roundtrip.value().observations[0].t.nanoseconds() ==
                sel.value().document.observations[0].t.nanoseconds());
  }

  MSCAL_TEST_REPORT("target_observation_selector");
}
