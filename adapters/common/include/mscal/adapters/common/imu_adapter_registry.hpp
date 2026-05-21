// ImuAdapterRegistry — runtime registry of IMU dataset adapters.
//
// adapters/common owns the registry but does NOT register any concrete
// adapter itself. The CLI (or any other consumer that needs CSV / rosbag /
// custom-format support) explicitly registers the adapters it wants to
// expose. This keeps the dependency direction:
//
//   mscal_core
//      ↑
//   adapters_common  (no knowledge of any concrete format)
//      ↑
//   adapters_imu_csv (depends on common; exposes register_imu_csv_adapter)
//      ↑
//   mscal_cli        (wires both libraries together)
//
// Registration is intentionally explicit (no global static auto-registry)
// so static libraries do not get stripped from the link line and so the
// set of supported formats is auditable by reading main.cpp.

#pragma once

#include <filesystem>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "mscal/adapters/common/imu_dataset_reader.hpp"
#include "mscal/core/expected.hpp"

namespace mscal::adapters::common {

class ImuAdapterRegistry {
 public:
  using FactoryFn = std::function<std::unique_ptr<IImuDatasetReader>()>;
  using SniffFn   = std::function<bool(const std::filesystem::path&)>;

  struct Entry {
    // User-facing name (lowercase). Passed as `--imu-format <n>`.
    std::string name;

    // Construct a fresh reader. Adapters are cheap to construct; we do
    // not cache instances.
    FactoryFn   factory;

    // Sniff whether the adapter is plausible for the given input path.
    // Used only when requested_format == "auto". The function MUST NOT
    // throw and SHOULD NOT do expensive work; cheap checks (extension,
    // header magic bytes) are fine. Returning false means "not me".
    SniffFn     sniff;

    // Short human description for help text / diagnostics.
    std::string description;
  };

  ImuAdapterRegistry() = default;

  // Register a new adapter. Names must be unique; registering the same
  // name twice replaces the earlier entry (last registration wins).
  void register_adapter(Entry entry);

  // Return the list of registered concrete adapter names plus the special
  // "auto" string. Always in registration order (auto first). Useful for
  // building error messages and for tests.
  std::vector<std::string> supported_formats() const;

  // Whether a concrete adapter (not "auto") is registered under `name`.
  bool has_adapter(const std::string& name) const noexcept;

  // Build the concrete reader for the given config. Resolution rules:
  //   * requested_format == "auto"  → iterate entries in registration
  //                                   order; first sniff() that returns
  //                                   true wins.
  //   * requested_format == "csv"   → look up by name.
  //   * anything else               → fail with InvalidArgument and a
  //                                   message listing supported formats.
  // The function never silently falls back to a different format.
  ::mscal::Expected<std::unique_ptr<IImuDatasetReader>> create_reader(
      const ImuDataSourceConfig& config) const;

 private:
  std::vector<Entry> entries_;
};

}  // namespace mscal::adapters::common
