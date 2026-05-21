// CameraAdapterRegistry — runtime registry of camera dataset adapters.
//
// adapters/common does not register any concrete camera adapter. The CLI
// (or tests) register the adapters they need. Dependency direction:
//
//   mscal_core
//      ↑
//   adapters_common
//      ↑
//   adapters_image_folder (future M3b)
//      ↑
//   mscal_cli

#pragma once

#include <filesystem>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "mscal/adapters/common/camera_dataset_reader.hpp"
#include "mscal/core/expected.hpp"

namespace mscal::adapters::common {

class CameraAdapterRegistry {
 public:
  using FactoryFn = std::function<std::unique_ptr<ICameraDatasetReader>()>;
  using SniffFn   = std::function<bool(const std::filesystem::path&)>;

  struct Entry {
    std::string name;
    FactoryFn   factory;
    SniffFn     sniff;
    std::string description;
  };

  CameraAdapterRegistry() = default;

  void register_adapter(Entry entry);

  std::vector<std::string> supported_formats() const;

  bool has_adapter(const std::string& name) const noexcept;

  ::mscal::Expected<std::unique_ptr<ICameraDatasetReader>> create_reader(
      const CameraDataSourceConfig& config) const;

 private:
  std::vector<Entry> entries_;
};

}  // namespace mscal::adapters::common
