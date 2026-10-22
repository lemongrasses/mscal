#pragma once

// Offline dataset readers. A reader turns a dataset path into named streams.
// Supported readers:
//   "euroc_asl"    EuRoC / ASL folder (mav0/<stream>/data.csv + data/); also TUM-VI exports
//   "image_folder" a directory of images (sorted by name; numeric names are timestamps in ns)

#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "mscal/core/result.hpp"
#include "mscal/model/records.hpp"

namespace mscal::data {

namespace fs = std::filesystem;

struct ImageFrame {
  std::int64_t timestamp_ns = 0;  // 0 if unknown
  fs::path path;                  // absolute
};

struct StreamInfo {
  std::string name;  // "cam0", "imu0", "images"
  std::string kind;  // "images" | "imu"
  std::size_t count = 0;
  nlohmann::json details = nlohmann::json::object();  // resolution, rate, sensor.yaml summary
};

class DatasetReader {
 public:
  virtual ~DatasetReader() = default;
  virtual std::string reader_id() const = 0;
  virtual const fs::path& root() const = 0;
  virtual std::vector<StreamInfo> streams() const = 0;
  virtual Result<std::vector<ImageFrame>> image_frames(const std::string& stream) const = 0;
  // Every file this reader consumes (for fingerprinting), absolute paths.
  virtual std::vector<fs::path> files() const = 0;
  // Clock information for the dataset record (unit, domain or "unknown").
  virtual nlohmann::json time_base() const = 0;
};

// Opens `path` with the named reader ("auto" picks euroc_asl if mav0/ exists).
Result<std::unique_ptr<DatasetReader>> open_reader(const std::string& reader, const fs::path& path);

// Lightweight change detection: for every file, relative path + size + mtime + sha256 of
// three 4 KiB samples (start, middle, end), combined into one manifest hash.
// Matching fingerprints do not prove the data is unchanged; a mismatch proves it changed.
model::Fingerprint compute_fingerprint(const fs::path& root, const std::vector<fs::path>& files);

}  // namespace mscal::data
