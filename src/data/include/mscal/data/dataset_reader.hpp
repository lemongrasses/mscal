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
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>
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

// Longest interval between IMU samples over which the motion is interpolated. Over a longer one the IMU says
// nothing about the motion in between, whatever its rate: the camera-IMU and LiDAR-IMU solvers leave it out.
inline constexpr double kImuGapS = 0.05;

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
  // Lost samples (KI-11). Every reader leaves out a row without a usable sample (too few columns, or a value
  // that is not a finite number) and counts it here, within the requested range. Every other row lost halves
  // the rate without leaving a gap, so `nominal_dt_s` is the interval the sensor sampled at, as far as the
  // data shows it: the unusable rows count as samples, and a stream whose intervals are not multiples of one
  // interval (host receive times arrive in bursts) is judged by its rate over 1 s.
  // A recording on host receive time also keeps the device's own stamps (device_stamps.csv). When those run
  // (`device_clock`), they say what was lost: a sample that came late is there. The times above, and what is
  // decided by them (gaps between frames, jitter), stay those of the data; StreamTimes::apply changes them.
  std::size_t unusable_rows = 0;
  double nominal_dt_s = 0;
  double loss_interval_s = 0;       // an interval over this lost samples (of the device clock, if that was used)
  std::size_t missing_samples = 0;  // estimated from such intervals; includes the unusable rows
  std::size_t long_gaps = 0;        // intervals over kImuGapS, in the data's times
  std::size_t lost_gaps = 0;        // those in which samples were lost: the same without a device clock
  double lost_gap_max_s = 0;        // the longest of them
  bool device_clock = false;
  std::vector<std::pair<double, double>> lost_between;  // device clock only: the data's times around each loss
  double missing_ratio() const {
    const double n = static_cast<double>(count + missing_samples);
    return n > 0 ? static_cast<double>(missing_samples) / n : 0.0;
  }
  // What was lost, in the same words on every surface; "" when nothing was.
  std::string loss_note() const;
  std::vector<int> axes;                     // requested axes, in order
  std::vector<std::vector<double>> columns;  // one per requested axis
  nlohmann::json extra = nlohmann::json::object();  // e.g. temperature range
};

// The clock that says when the samples of a stream were made. data.csv of an mscal recording holds when they arrived at
// the computer, and a busy computer makes that late by up to tens of milliseconds. Each device's own stamps (its counter,
// or the ROS header stamp) are kept beside it. Where that clock runs, a line maps it to the computer's time.
struct StreamClock {
  // "own": the device's stamps. "ros_header": the stamps the ROS driver put on its messages; whether they are the
  // device's or the computer's, the driver does not say. "arrival". "recording": the times the data came with, no choice.
  std::string timed_by = "recording";
  std::string reason;                  // "arrival": why not its own, e.g. "its clock stands still"
  std::string file, sha256;            // the device stamps read (relative to the dataset), whether used or not
  bool failed = false;                 // "arrival": there are stamps for every sample, and that clock cannot be used
  std::string failure() const { return failed ? reason : std::string(); }
  bool by_stamps() const { return timed_by == "own" || timed_by == "ros_header"; }
  // by_stamps() only: time = host_ns + (stamp - device_ns) / (1 + drift).
  double drift_ppm = 0, drift_std_ppm = 0;  // the device's clock against the computer's; standard deviation
  std::int64_t device_ns = 0, host_ns = 0;
  double late_median_ms = 0, late_p99_ms = 0;  // how much later than on the line the samples arrived
};
struct StreamTimes {
  StreamClock clock;
  std::unordered_map<std::int64_t, std::int64_t> times;  // by the time in data.csv; empty when that is the time to use
  std::int64_t at(std::int64_t written_ns) const;
  void apply(std::vector<ImageFrame>& frames) const;
  // The time column (axis -1), and what is measured from it: intervals and gaps. What was lost stays as it was read.
  void apply(ImuColumns& imu) const;
};
// The same while the samples still come (KI-21): the rule and the line of a recording, over what has come so far, so that at
// the end it is what the recording's reader says. Two things differ while it goes on: arrival until there are kLeast_s of data,
// and a jump counts only when it has been seen for kLeast_s. The rule compares what came before a jump with what came after, and
// of the newest samples the "after" is still missing: it then sees jumps that are none.
class LiveStreamTimes {
 public:
  static constexpr double kLeast_s = 10;
  explicit LiveStreamTimes(bool ros_stamps = false) : ros_(ros_stamps) {}
  // Every sample that comes, in order, also one nobody looks at. As the Recorder, one that is not later than the last is left out.
  void add(std::int64_t host_ns, const std::optional<std::int64_t>& device_ns);
  // Fits again. Takes about 1 ms for some minutes of an IMU, so not for every sample. Depends only on the samples and on after which
  // of them it was called.
  const StreamTimes& count();
  const StreamTimes& times() const { return times_; }  // as counted last
  bool jump_suspected() const { return jump_since_ && times_.clock.by_stamps(); }

 private:
  bool ros_;
  std::vector<std::int64_t> host_, device_;
  std::size_t without_ = 0;
  std::optional<std::int64_t> jump_since_;  // host time from which a jump was seen, or could have been
  StreamTimes times_;
};
// Why a stream is timed by arrival. The words for each stand in one table (arrival_reasons()), which writes them and reads them back: a
// record holds only the words, and from them it is told whether the stream's clock failed.
enum class ByArrival { NoStamps, SomeWithout, TooLittleYet, AsTheSettingAsks, TooFew, StandsStill, GoesBack, RepeatsATime, OffPace, Jumps, LessEven };
struct ArrivalReason {
  ByArrival why;
  const char* own;  // of the device's stamps
  const char* ros;  // of ROS header stamps
  bool failed;      // StreamClock::failed
};
// The first row of a reason is what is written. When its words change, the old ones stay as a further row: old records have them.
const std::vector<ArrivalReason>& arrival_reasons();
void time_by_arrival(StreamClock& clock, ByArrival why, bool ros_stamps = false);

nlohmann::json to_json(const StreamClock& clock);
// Of one stream ("camera", "IMU") from a run's diagnostics: what times it, the reason and whether its clock failed. Words that are not in
// the table, or none, are no failed clock. As a default StreamClock when the run does not say (older runs).
StreamClock recorded_clock(const nlohmann::json& diagnostics, const std::string& sensor);
// "by its own clock", "by arrival (its clock stands still)"; "" where there was no choice.
std::string timed_by_text(const StreamClock& clock);
// "Timed: camera by its own clock, IMU by arrival (its clock stands still)", from a run's diagnostics: "stream_times" is
// a list of the above, each with its "sensor". "" when there is none (older runs) or no stream had a choice.
std::string stream_times_note(const nlohmann::json& diagnostics);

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
  // When the samples of a stream were made. The readings above keep the times of the data; a calculation that compares
  // two sensors' times applies this to both.
  virtual StreamTimes stream_times(const std::string& stream) const {
    (void)stream;
    return {};
  }
  // The stamps the devices gave the samples of a stream, by the time in the data; nullopt for a sample that came without one. No map:
  // not a recording by mscal on host receive time, or one without them. They are as recorded: whether that clock runs is stream_times().
  virtual std::optional<std::unordered_map<std::int64_t, std::optional<std::int64_t>>> device_stamps(const std::string& stream) const {
    (void)stream;
    return std::nullopt;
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
