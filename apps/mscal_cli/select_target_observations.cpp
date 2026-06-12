// select-target-observations — deterministic subset of target_observations.yaml.

#include "select_target_observations.hpp"

#include <filesystem>
#include <iostream>
#include <string>

#include <mscal/calibration/camera_intrinsics/target_observation_selector.hpp>
#include <mscal/calibration/camera_intrinsics/target_observations_reader.hpp>
#include <mscal/calibration/camera_intrinsics/target_observations_writer.hpp>
#include <mscal/core/error_codes.hpp>
#include <mscal/io/yaml_io.hpp>
#include <mscal/reports/artifact_index.hpp>

namespace mscal::cli {
namespace {

namespace ci = mscal::calibration::camera_intrinsics;
namespace fs = std::filesystem;

constexpr const char* kCmd = "select-target-observations";

enum class ExitCode : int {
  Ok           = 0,
  UserError    = 1,
  DatasetError = 2,
};

void log_error(const char* phase, const std::string& message) {
  std::cerr << kCmd << " (" << phase << "): " << message << "\n";
}

ExitCode exit_code_for(mscal::ErrorCode c) {
  using mscal::ErrorCode;
  switch (c) {
    case ErrorCode::Ok:
      return ExitCode::Ok;
    case ErrorCode::InvalidArgument:
    case ErrorCode::SchemaMismatch:
    case ErrorCode::TargetTypeUnsupported:
    case ErrorCode::TargetConfigInvalid:
      return ExitCode::UserError;
    case ErrorCode::ParseError:
    case ErrorCode::IoError:
      return ExitCode::DatasetError;
    default:
      return ExitCode::DatasetError;
  }
}

}  // namespace

int run_select_target_observations(const std::string& observations_path,
                                   const std::string& out_dir,
                                   const std::string& strategy_name,
                                   std::size_t max_views) {
  if (observations_path.empty()) {
    log_error("arguments", "--observations is required");
    return static_cast<int>(ExitCode::UserError);
  }
  if (out_dir.empty()) {
    log_error("arguments", "--out is required");
    return static_cast<int>(ExitCode::UserError);
  }
  if (max_views == 0) {
    log_error("arguments", "--max-views must be > 0");
    return static_cast<int>(ExitCode::UserError);
  }

  auto strategy = ci::parse_target_observation_selection_strategy(strategy_name);
  if (!strategy.ok()) {
    log_error("arguments", strategy.error().message());
    return static_cast<int>(exit_code_for(strategy.error().code()));
  }

  std::error_code ec;
  fs::create_directories(out_dir, ec);
  if (ec) {
    log_error("output", "cannot create --out directory: " + out_dir);
    return static_cast<int>(ExitCode::DatasetError);
  }

  auto doc = ci::read_target_observations_yaml(observations_path);
  if (!doc.ok()) {
    log_error("observations", doc.error().message());
    return static_cast<int>(exit_code_for(doc.error().code()));
  }

  ci::TargetObservationSelectionOptions options;
  options.strategy  = strategy.value();
  options.max_views = max_views;

  auto selected = ci::select_target_observations(doc.value(), options);
  if (!selected.ok()) {
    log_error("selection", selected.error().message());
    return static_cast<int>(exit_code_for(selected.error().code()));
  }

  const auto obs_path = (fs::path{out_dir} / "target_observations.yaml").string();
  const auto report_path =
      (fs::path{out_dir} / "selection_report.yaml").string();
  const auto art_path = (fs::path{out_dir} / "artifacts.yaml").string();

  if (auto st = ci::save_target_observations_yaml(selected.value().document,
                                                  obs_path);
      !st.ok()) {
    log_error("write", st.message());
    return static_cast<int>(ExitCode::DatasetError);
  }

  auto report = selected.value().report;
  report.input_path               = observations_path;
  report.output_observations_path = obs_path;
  if (auto st = ci::save_target_observation_selection_report(report, report_path);
      !st.ok()) {
    log_error("write", st.message());
    return static_cast<int>(ExitCode::DatasetError);
  }

  mscal::ArtifactIndex artifacts;
  artifacts.schema  = "mscal.artifacts.v1";
  artifacts.out_dir = fs::absolute(out_dir).string();
  artifacts.named["target_observations"] = "target_observations.yaml";
  artifacts.named["selection_report"]    = "selection_report.yaml";
  if (auto st = mscal::io::save_artifact_index_to_file(artifacts, art_path); !st.ok()) {
    log_error("write", st.message());
    return static_cast<int>(ExitCode::DatasetError);
  }

  std::cout << "select-target-observations\n"
            << "  input               : " << observations_path << "\n"
            << "  strategy            : " << report.strategy << "\n"
            << "  input_views         : " << report.input_view_count << "\n"
            << "  selected_views      : " << report.selected_view_count << "\n"
            << "  max_views           : " << max_views << "\n"
            << "  target_observations : " << obs_path << "\n"
            << "  selection_report    : " << report_path << "\n"
            << "  artifacts           : " << art_path << "\n";

  return static_cast<int>(ExitCode::Ok);
}

}  // namespace mscal::cli
