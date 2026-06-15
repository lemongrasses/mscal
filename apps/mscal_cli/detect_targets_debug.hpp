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
                             int                aprilgrid_tag_rows,
                             int                aprilgrid_tag_cols,
                             double             aprilgrid_tag_size_m,
                             double             aprilgrid_tag_spacing,
                             const std::string& aprilgrid_family,
                             const std::string& detector_name,
                             const std::string& checkerboard_profile,
                             const std::string& out_dir,
                             const std::string& target_config_path = "",
                             bool               target_flag_set    = false,
                             bool               geometry_flags_set = false);

}  // namespace mscal::cli
