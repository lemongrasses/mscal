#pragma once

// Which clock can time a stream of an mscal recording (internal to mscal_data).

#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

#include "mscal/data/dataset_reader.hpp"

namespace mscal::data::detail {

double quantile(std::vector<double>& v, double q);  // reorders v

// Why a device's clock cannot say when its samples were made, in words that follow "its clock"; "" when it can. `host`,
// `device`: seconds, one of each for every sample. It runs when it increases throughout, keeps the host's pace and does
// not jump: the rig's IMU repeats one stamp until it has satellite time, and its time jumps when it gets it.
// `small_jumps`: also a jump that loses no sample; it matters to when a sample was made, not to what was lost.
std::string clock_fault(const std::vector<double>& host, const std::vector<double>& device, bool small_jumps);

// The rows of a device_stamps.csv: the stamp by the time in data.csv, nullopt where the device gave none.
std::unordered_map<std::int64_t, std::optional<std::int64_t>> parse_device_stamps(std::string_view text);

// The times of a stream whose folder holds data.csv and device_stamps.csv, data.csv on host receive time.
// `ros_stamps`: the stamps are ROS header stamps, not read from the device.
StreamTimes recorded_stream_times(const std::filesystem::path& root, const std::filesystem::path& stream_dir, bool ros_stamps);

}  // namespace mscal::data::detail
