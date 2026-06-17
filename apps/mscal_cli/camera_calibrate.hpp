#pragma once

#include <string>

namespace mscal::cli {

int run_camera_calibrate(const std::string& observations_path,
                         int                image_width,
                         int                image_height,
                         const std::string& camera_config_path,
                         const std::string& out_dir,
                         const std::string& solver_name,
                         const std::string& camera_model,
                         const std::string& profile_name,
                         const std::string& sensor_id_cli);

}  // namespace mscal::cli
