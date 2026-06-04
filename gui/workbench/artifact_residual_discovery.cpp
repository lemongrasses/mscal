// artifact_residual_discovery.cpp — locate reprojection_residuals.yaml in bundles (M5aa).

#include "workbench/artifact_residual_discovery.hpp"

#include <yaml-cpp/yaml.h>

namespace mscal::gui::workbench {
namespace {

std::optional<std::filesystem::path> indexed_residual_path(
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
    const YAML::Node residuals = named["reprojection_residuals"];
    if (!residuals || !residuals.IsScalar()) {
      return std::nullopt;
    }
    return directory / residuals.as<std::string>();
  } catch (const YAML::Exception&) {
    return std::nullopt;
  }
}

}  // namespace

const char* residual_artifact_discovery_source_name(
    ResidualArtifactDiscoverySource source) noexcept {
  switch (source) {
    case ResidualArtifactDiscoverySource::ArtifactIndex:
      return "ArtifactIndex";
    case ResidualArtifactDiscoverySource::DirectoryFallback:
      return "DirectoryFallback";
    case ResidualArtifactDiscoverySource::NotFound:
      return "NotFound";
  }
  return "NotFound";
}

ResidualArtifactDiscovery find_residual_artifact_path_for_bundle(
    const LoadedArtifactBundle& bundle) {
  ResidualArtifactDiscovery out;
  if (bundle.type != ArtifactBundleType::CameraCalibrate) {
    return out;
  }

  if (const auto indexed = indexed_residual_path(bundle.directory)) {
    if (std::filesystem::is_regular_file(*indexed)) {
      out.source = ResidualArtifactDiscoverySource::ArtifactIndex;
      out.path   = *indexed;
      return out;
    }
    return out;
  }

  const auto fallback = bundle.directory / "reprojection_residuals.yaml";
  if (std::filesystem::is_regular_file(fallback)) {
    out.source = ResidualArtifactDiscoverySource::DirectoryFallback;
    out.path   = fallback;
  }
  return out;
}

}  // namespace mscal::gui::workbench
