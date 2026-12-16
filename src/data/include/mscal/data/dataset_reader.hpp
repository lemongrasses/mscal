#pragma once

// Offline dataset readers. A reader turns a dataset path into named streams.
// Supported readers:
//   "euroc_asl"    EuRoC / ASL folder (mav0/<stream>/data.csv + data/); also TUM-VI exports and
//                  LiDAR/IMU sequences (a stream whose data/ holds point clouds is a LiDAR stream)
//   "image_folder" a directory of images (sorted by name; numeric names are timestamps in ns)
//   "tum_vi_npy"   TUM-VI static IMU .npy (float64 rows: t[s], gyro xyz, accel xyz, temperature)
//   "imu_csv"      CSV with header, columns t[s], wx, wy, wz, ax, ay, az (rad/s, m/s^2)
//   "kitti_raw"    KITTI raw drive folder: image_00..03/ and velodyne_points/ (data/ + timestamps.txt)

#include <array>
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

// One LiDAR scan file.
struct CloudFrame {
  std::int64_t timestamp_ns = 0;  // 0 if unknown
  fs::path path;                  // absolute
};

// Points in the LiDAR frame: x, y, z [m] and intensity (scale depends on the sensor).
struct PointCloud {
  std::vector<std::array<float, 4>> points;
  std::vector<float> time_s;  // per point, seconds after the scan timestamp; empty if not recorded
};

// Reads one scan: KITTI .bin (float32 x y z i), ASCII .txt (x y z [i] per line) or .xyzit
// (float32 x y z intensity t, t in seconds after the scan timestamp; see scripts/convert).
Result<PointCloud> read_cloud(const fs::path& file);

struct StreamInfo {
  std::string name;  // "cam0", "imu0", "images", "velodyne_points"
  std::string kind;  // "images" | "imu" | "lidar"
  std::size_t count = 0;
  nlohmann::json details = nlohmann::json::object();  // resolution, rate, sensor.yaml summary
};

// IMU samples in SI units: gyro rad/s (axes 0-2), accel m/s^2 (axes 3-5).
struct ImuColumns {
  std::int64_t origin_ns = 0;  // absolute time of the stream's first sample, if the format has one
  std::size_t count = 0;
  double t_first_s = 0;
  double t_last_s = 0;
  double dt_mean_s = 0;         // (t_last - t_first) / (count - 1) == mean(diff(t))
  double dt_max_dev_ratio = 0;  // max |dt - dt_mean| / dt_mean
  std::size_t non_increasing = 0;  // timestamps that did not increase
  double dt_max_s = 0;             // largest sample interval
  std::size_t gaps = 0;            // intervals over 3 x dt_mean (dropped samples)
  // Rows of the whole file that hold no usable sample: too few columns, or a value that is not a finite
  // number (KI-11). The CSV readers leave them out, and every other row missing halves the rate without
  // leaving a gap; the .npy reader keeps them, so its columns can hold NaN.
  std::size_t unusable_rows = 0;
  std::string unusable_note() const {  // "" when every row is usable; the same words on every surface
    return unusable_rows == 0 ? std::string()
                              : std::to_string(unusable_rows) + " IMU rows hold no usable sample (missing or non-finite values)";
  }
  std::vector<int> axes;                     // requested axes, in order
  std::vector<std::vector<double>> columns;  // one per requested axis
  nlohmann::json extra = nlohmann::json::object();  // e.g. temperature range
};

class DatasetReader {
 public:
  virtual ~DatasetReader() = default;
  virtual std::string reader_id() const = 0;
  virtual const fs::path& root() const = 0;
  virtual std::vector<StreamInfo> streams() const = 0;
  virtual Result<std::vector<ImageFrame>> image_frames(const std::string& stream) const = 0;
  // Reads IMU axes (subset of 0..5) for samples with t in [t_start, t_end] (t_end <= 0: to the end),
  // with time measured from the first sample of the stream.
  virtual Result<ImuColumns> read_imu(const std::string& stream, const std::vector<int>& axes,
                                      double t_start_s = 0, double t_end_s = 0) const {
    (void)stream, (void)axes, (void)t_start_s, (void)t_end_s;
    return make_error("data.stream", reader_id() + " provides no IMU streams");
  }
  virtual Result<std::vector<CloudFrame>> cloud_frames(const std::string& stream) const {
    (void)stream;
    return make_error("data.stream", reader_id() + " provides no LiDAR streams");
  }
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
