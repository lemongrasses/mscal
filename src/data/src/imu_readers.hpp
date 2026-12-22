#pragma once

// IMU readers (internal to mscal_data).

#include <functional>
#include <memory>

#include "mscal/data/dataset_reader.hpp"

namespace mscal::data::detail {

// Builds ImuColumns from `n` usable rows; get(i, 0) is time in seconds, get(i, 1..6) the axes. `unusable`:
// for each row left out, how many usable rows precede it (ascending). `device_t(i)`: the device's own time of row i,
// when its clock can be used: then what was lost is measured by it.
ImuColumns build_columns(std::size_t n, const std::function<double(std::size_t, int)>& get,
                         const std::vector<int>& axes, double t_start_s, double t_end_s,
                         const std::vector<std::size_t>& unusable = {},
                         const std::function<double(std::size_t)>& device_t = {});

// EuRoC / ASL imu data.csv: #timestamp [ns], w_xyz [rad/s], a_xyz [m/s^2]. The device_stamps.csv of an mscal recording
// beside it is read for the estimate of lost samples only.
Result<ImuColumns> read_asl_imu_csv(const fs::path& csv, const std::vector<int>& axes, double t_start_s,
                                    double t_end_s);

Result<std::unique_ptr<DatasetReader>> open_tum_vi_npy(const fs::path& file);
Result<std::unique_ptr<DatasetReader>> open_imu_csv(const fs::path& file);

}  // namespace mscal::data::detail
