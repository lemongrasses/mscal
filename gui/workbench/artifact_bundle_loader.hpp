// artifact_bundle_loader.hpp — read-only artifact directory summary (M5g).
#pragma once

#include <filesystem>

#include "workbench/artifact_bundle_model.hpp"

namespace mscal::gui::workbench {

LoadedArtifactBundle load_artifact_bundle_summary(
    const std::filesystem::path& directory);

}  // namespace mscal::gui::workbench
