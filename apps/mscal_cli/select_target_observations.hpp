#pragma once

#include <string>

namespace mscal::cli {

int run_select_target_observations(const std::string& observations_path,
                                   const std::string& out_dir,
                                   const std::string& strategy_name,
                                   std::size_t max_views);

}  // namespace mscal::cli
