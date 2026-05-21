#pragma once

#include <string>

namespace mscal::cli {

int run_detect_targets_debug(const std::string& images_path,
                             const std::string& image_format,
                             const std::string& sensor_id_str,
                             const std::string& target_name,
                             int                checkerboard_rows,
                             int                checkerboard_cols,
                             double             square_size_m,
                             const std::string& detector_name,
                             const std::string& checkerboard_profile,
                             const std::string& out_dir);

}  // namespace mscal::cli
