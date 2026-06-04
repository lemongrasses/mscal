// EuRoC MAV IMU adapter (M5al).
//
// Input: <sequence>/mav0/imu0 or imu0/data.csv
// Registration: register_euroc_imu_adapter(registry) — before imu_csv for auto.

#pragma once

#include <filesystem>

#include "mscal/adapters/common/imu_adapter_registry.hpp"
#include "mscal/adapters/common/imu_dataset.hpp"
#include "mscal/adapters/common/imu_dataset_reader.hpp"
#include "mscal/core/expected.hpp"

namespace mscal::adapters::euroc_imu {

bool sniff_euroc_imu(const std::filesystem::path& input_path) noexcept;

class EurocImuReader : public common::IImuDatasetReader {
 public:
  std::string format_name() const;

  ::mscal::Expected<common::ImuDatasetLoad> read(
      const common::ImuDataSourceConfig& config) override;
};

void register_euroc_imu_adapter(common::ImuAdapterRegistry& registry);

}  // namespace mscal::adapters::euroc_imu
