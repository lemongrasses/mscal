// artifact_residual_discovery.hpp — locate reprojection_residuals.yaml in bundles (M5aa).
#pragma once

#include <filesystem>

#include "workbench/artifact_bundle_model.hpp"

namespace mscal::gui::workbench {

enum class ResidualArtifactDiscoverySource {
  NotFound,
  ArtifactIndex,
  DirectoryFallback,
};

const char* residual_artifact_discovery_source_name(
    ResidualArtifactDiscoverySource source) noexcept;

struct ResidualArtifactDiscovery {
  ResidualArtifactDiscoverySource source{ResidualArtifactDiscoverySource::NotFound};
  std::filesystem::path             path;
};

ResidualArtifactDiscovery find_residual_artifact_path_for_bundle(
    const LoadedArtifactBundle& bundle);

}  // namespace mscal::gui::workbench
