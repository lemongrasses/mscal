// camera_calibration_report_discovery.cpp — locate calibration_report.md (M5ad).

#include "workbench/camera_calibration_report_discovery.hpp"

#include <yaml-cpp/yaml.h>

namespace mscal::gui::workbench {
namespace {

std::optional<std::filesystem::path> indexed_calibration_report_path(
    const std::filesystem::path& directory) {
  const auto arts_path = directory / "artifacts.yaml";
  if (!std::filesystem::is_regular_file(arts_path)) {
    return std::nullopt;
  }
  try {
    const YAML::Node root = YAML::LoadFile(arts_path.string());
    const YAML::Node named = root["named"];
    if (!named || !named.IsMap()) {
      return std::nullopt;
    }
    const YAML::Node report = named["calibration_report"];
    if (!report || !report.IsScalar()) {
      return std::nullopt;
    }
    return directory / report.as<std::string>();
  } catch (const YAML::Exception&) {
    return std::nullopt;
  }
}

}  // namespace

const char* calibration_report_discovery_source_name(
    CalibrationReportDiscoverySource source) noexcept {
  switch (source) {
    case CalibrationReportDiscoverySource::ArtifactIndex:
      return "ArtifactIndex";
    case CalibrationReportDiscoverySource::DirectoryFallback:
      return "DirectoryFallback";
    case CalibrationReportDiscoverySource::NotFound:
      return "NotFound";
  }
  return "NotFound";
}

CalibrationReportDiscovery find_calibration_report_path_for_bundle(
    const LoadedArtifactBundle& bundle) {
  CalibrationReportDiscovery out;
  if (bundle.type != ArtifactBundleType::CameraCalibrate) {
    return out;
  }

  if (const auto indexed = indexed_calibration_report_path(bundle.directory)) {
    if (std::filesystem::is_regular_file(*indexed)) {
      out.source = CalibrationReportDiscoverySource::ArtifactIndex;
      out.path   = *indexed;
      return out;
    }
    return out;
  }

  const auto fallback = bundle.directory / "calibration_report.md";
  if (std::filesystem::is_regular_file(fallback)) {
    out.source = CalibrationReportDiscoverySource::DirectoryFallback;
    out.path   = fallback;
  }
  return out;
}

}  // namespace mscal::gui::workbench
