// imu_panel.hpp — read-only IMU artifact UI (M5i).
#pragma once

#include "workbench/artifact_bundle_model.hpp"

namespace mscal::gui::workbench {

void draw_imu_artifact_panel(const ImuArtifactSummary& imu);

}  // namespace mscal::gui::workbench
