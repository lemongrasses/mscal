#include "mscal/data/dataset_reader.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <ctime>
#include <fstream>
#include <map>
#include <sstream>

#include <opencv2/imgcodecs.hpp>

#include "mscal/core/fs.hpp"
#include "mscal/core/hash.hpp"
#include "mscal/core/parse.hpp"
#include "mscal/core/time.hpp"
#include "imu_readers.hpp"
#include "stream_times.hpp"
#include "mscal/data/pixel_format.hpp"

namespace mscal::data {
namespace {

bool is_image(const fs::path& p) {
  std::string ext = p.extension().string();
  std::transform(ext.begin(), ext.end(), ext.begin(), ::tolower);
  return ext == ".png" || ext == ".jpg" || ext == ".jpeg" || ext == ".bmp" || ext == ".tif" ||
         ext == ".tiff" || ext == ".pgm";
}

bool all_digits(const std::string& s) {
  return !s.empty() && std::all_of(s.begin(), s.end(), [](unsigned char c) { return std::isdigit(c); });
}

nlohmann::json image_details(const fs::path& first) {
  nlohmann::json d = nlohmann::json::object();
  const cv::Mat img = cv::imread(first.string(), cv::IMREAD_UNCHANGED);
  if (!img.empty()) {
    d["width"] = img.cols;
    d["height"] = img.rows;
    d["channels"] = img.channels();
    d["bit_depth"] = img.depth() == CV_16U ? 16 : 8;
  }
  return d;
}

std::string trim(std::string s) {
  const auto b = s.find_first_not_of(" \t\r");
  const auto e = s.find_last_not_of(" \t\r");
  return b == std::string::npos ? "" : s.substr(b, e - b + 1);
}

// ---------------------------------------------------------------- EuRoC / ASL

class EurocAslReader final : public DatasetReader {
 public:
  static Result<std::unique_ptr<DatasetReader>> open(const fs::path& path) {
    fs::path mav0 = path / "mav0";
    if (!fs::is_directory(mav0)) {
      if (path.filename() == "mav0" && fs::is_directory(path)) {
        mav0 = path;
      } else {
        return make_error("data.format", "no mav0/ directory under '" + path.string() + "'");
      }
    }
    std::unique_ptr<EurocAslReader> r(new EurocAslReader(path, mav0));
    MSCAL_TRY(r->scan());
    return std::unique_ptr<DatasetReader>(std::move(r));
  }

  std::string reader_id() const override { return "euroc_asl"; }
  const fs::path& root() const override { return root_; }
  std::vector<StreamInfo> streams() const override { return streams_; }
  nlohmann::json time_base() const override {
    // A recording made by mscal (devices::Recorder) states its time base in capture.json.
    if (std::ifstream f(root_ / "capture.json"); f) {
      try {
        const auto m = nlohmann::json::parse(f);
        if (m.value("schema", std::string()).rfind("mscal.capture/", 0) == 0 && m.contains("time_base")) {
          nlohmann::json clocks = nlohmann::json::object();
          for (const auto& s : m.value("streams", nlohmann::json::array())) clocks[s.value("name", "")] = s.value("device_clock", "unknown");
          return {{"unit", "ns"},
                  {"clock_domain", m["time_base"].value("clock_domain", "unknown")},
                  {"data_csv", m["time_base"].value("data_csv", "")},
                  {"device_clocks", clocks},
                  {"adapter", m.value("device", nlohmann::json::object()).value("adapter", "")},
                  {"source", "capture.json"}};
        }
      } catch (const std::exception&) {
      }
    }
    return {{"unit", "ns"}, {"clock_domain", "unknown"},
            {"note", "EuRoC/ASL data.csv timestamps; time base not stated by the format"}};
  }

  Result<std::vector<ImageFrame>> image_frames(const std::string& stream) const override {
    const auto it = frames_.find(stream);
    if (it == frames_.end()) return make_error("data.stream", "no image stream '" + stream + "'");
    return it->second;
  }

  Result<std::vector<CloudFrame>> cloud_frames(const std::string& stream) const override {
    const auto it = clouds_.find(stream);
    if (it == clouds_.end()) return make_error("data.stream", "no LiDAR stream '" + stream + "'");
    return it->second;
  }

  Result<ImuColumns> read_imu(const std::string& stream, const std::vector<int>& axes, double t_start_s,
                              double t_end_s) const override {
    for (const auto& si : streams_) {
      if (si.name == stream && si.kind == "imu") {
        return detail::read_asl_imu_csv(mav0_ / stream / "data.csv", axes, t_start_s, t_end_s);
      }
    }
    return make_error("data.stream", "no IMU stream '" + stream + "'");
  }

  StreamTimes stream_times(const std::string& stream) const override {
    // Recorded on the devices' own time already, or not by mscal: the data's times are the ones to use.
    const auto base = time_base();
    if (base.value("data_csv", "") != "host_receive") return {};
    return detail::recorded_stream_times(root_, mav0_ / stream, base.value("adapter", "") == "ros2");
  }

  std::optional<std::unordered_map<std::int64_t, std::optional<std::int64_t>>> device_stamps(const std::string& stream) const override {
    if (time_base().value("data_csv", "") != "host_receive") return std::nullopt;
    const auto text = read_file(mav0_ / stream / "device_stamps.csv");
    if (!text.ok()) return std::nullopt;
    return detail::parse_device_stamps(text.value());
  }

  std::vector<fs::path> files() const override {
    std::vector<fs::path> out;
    if (fs::exists(root_ / "capture.json")) out.push_back(root_ / "capture.json");
    for (const auto& s : streams_) {
      const fs::path dir = mav0_ / s.name;
      for (const char* f : {"data.csv", "sensor.yaml"}) {
        if (fs::exists(dir / f)) out.push_back(dir / f);
      }
      if (const auto it = frames_.find(s.name); it != frames_.end()) {
        for (const auto& fr : it->second) out.push_back(fr.path);
      }
      if (const auto it = clouds_.find(s.name); it != clouds_.end()) {
        for (const auto& fr : it->second) out.push_back(fr.path);
      }
    }
    return out;
  }

 private:
  EurocAslReader(fs::path root, fs::path mav0) : root_(std::move(root)), mav0_(std::move(mav0)) {}

  Status scan() {
    std::vector<fs::path> dirs;
    for (const auto& e : fs::directory_iterator(mav0_)) {
      if (e.is_directory() && fs::exists(e.path() / "data.csv")) dirs.push_back(e.path());
    }
    std::sort(dirs.begin(), dirs.end());
    for (const auto& dir : dirs) {
      StreamInfo info;
      info.name = dir.filename().string();
      nlohmann::json sensor = sensor_yaml(dir / "sensor.yaml");
      const bool has_files = fs::is_directory(dir / "data");
      info.kind = has_files ? "images" : (info.name.rfind("imu", 0) == 0 ? "imu" : "other");
      if (has_files) {
        auto listed = read_image_csv(dir);
        if (!listed.ok()) return listed.error();
        if (!listed.value().empty() && is_cloud(listed.value().front().path)) info.kind = "lidar";
      }
      if (info.kind == "lidar") {
        std::size_t missing = 0;
        auto frames = read_image_csv(dir, &missing);
        if (!frames.ok()) return frames.error();
        std::vector<CloudFrame> clouds;
        for (const auto& f : frames.value()) clouds.push_back({f.timestamp_ns, f.path});
        info.count = clouds.size();
        info.details = {{"format", clouds.front().path.extension().string()}};
        if (missing > 0) info.details["missing_scans"] = missing;
        if (clouds.size() > 1) {
          info.details["duration_s"] = static_cast<double>(clouds.back().timestamp_ns - clouds.front().timestamp_ns) * 1e-9;
        }
        clouds_[info.name] = std::move(clouds);
      } else if (info.kind == "images") {
        std::size_t missing = 0;
        auto frames = read_image_csv(dir, &missing);
        if (!frames.ok()) return frames.error();
        info.count = frames.value().size();
        info.details = frames.value().empty() ? nlohmann::json::object()
                                              : image_details(frames.value().front().path);
        if (missing > 0) info.details["missing_images"] = missing;
        if (const std::string recorded = recorded_pixel_format(info.name);
            !recorded.empty() && recorded != "unknown" && recorded != sensor.value("pixel_format", std::string())) {
          return make_error("data.pixel_format", "stream '" + info.name + "' was recorded as " + recorded +
                                                     " (capture.json), but its sensor.yaml does not state that: the images would be misread");
        }
        // What the pixels mean is checked here, once: a mosaic read as gray would give plausible wrong corners.
        if (sensor.contains("pixel_format")) {
          const std::string name = sensor["pixel_format"].get<std::string>();
          const auto f = parse_pixel_format(name);
          if (!f) return make_error("data.pixel_format", "stream '" + info.name + "' states the unknown pixel format '" + name + "'");
          if (info.details.contains("channels") &&
              (info.details["channels"].get<int>() != f->channels || info.details["bit_depth"].get<int>() != 8 * f->bytes_per_value())) {
            return make_error("data.pixel_format", "stream '" + info.name + "' states pixel format '" + name + "', but its images have " +
                                                       std::to_string(info.details["channels"].get<int>()) + " channel(s) of " +
                                                       std::to_string(info.details["bit_depth"].get<int>()) + " bit");
          }
          info.details["pixel_format"] = name;
        }
        if (frames.value().size() > 1) {
          info.details["duration_s"] =
              static_cast<double>(frames.value().back().timestamp_ns - frames.value().front().timestamp_ns) * 1e-9;
        }
        frames_[info.name] = std::move(frames).value();
      } else {
        std::int64_t first = 0, last = 0;
        info.count = count_csv_rows(dir / "data.csv", &first, &last);
        if (info.count > 1 && last > first) info.details["duration_s"] = static_cast<double>(last - first) * 1e-9;
      }
      if (!sensor.empty()) info.details["sensor_yaml"] = sensor;
      streams_.push_back(std::move(info));
    }
    if (streams_.empty()) return make_error("data.format", "no streams with data.csv in '" + mav0_.string() + "'");
    return ok_status();
  }

  // The pixel format capture.json states for a stream; "" without a manifest or before mscal.capture/3.
  std::string recorded_pixel_format(const std::string& stream) const {
    std::ifstream f(root_ / "capture.json");
    if (!f) return {};
    try {
      for (const auto& s : nlohmann::json::parse(f).value("streams", nlohmann::json::array())) {
        if (s.value("name", std::string()) == stream) return s.value("pixel_format", std::string());
      }
    } catch (const std::exception&) {
    }
    return {};
  }

  static Result<std::vector<ImageFrame>> read_image_csv(const fs::path& dir, std::size_t* missing_out = nullptr) {
    std::ifstream in(dir / "data.csv");
    std::vector<ImageFrame> frames;
    std::string line;
    std::size_t missing = 0;
    while (std::getline(in, line)) {
      line = trim(line);
      if (line.empty() || line[0] == '#') continue;
      const auto comma = line.find(',');
      if (comma == std::string::npos) continue;
      ImageFrame f;
      const auto t = parse_int64(trim(line.substr(0, comma)));
      if (!t) continue;  // not a stamp this build can hold: the row is not usable
      f.timestamp_ns = *t;
      f.path = dir / "data" / trim(line.substr(comma + 1));
      if (!fs::exists(f.path)) {
        ++missing;
        continue;
      }
      frames.push_back(std::move(f));
    }
    // A stream whose listed images are absent (e.g. a partial extract) is kept with 0 frames
    // and reported, instead of failing the whole dataset.
    if (missing_out) *missing_out = missing;
    return frames;
  }

  // Data rows of an ASL data.csv, with the first and last timestamp (first column, ns).
  static std::size_t count_csv_rows(const fs::path& csv, std::int64_t* first, std::int64_t* last) {
    std::ifstream in(csv);
    std::string line;
    std::size_t n = 0;
    while (std::getline(in, line)) {
      if (line.empty() || line[0] == '#') continue;
      const std::int64_t t = std::strtoll(line.c_str(), nullptr, 10);
      if (n == 0) *first = t;
      *last = t;
      ++n;
    }
    return n;
  }

  static nlohmann::json sensor_yaml(const fs::path& p) {
    nlohmann::json j = nlohmann::json::object();
    if (!fs::exists(p)) return j;
    try {
      const YAML::Node n = YAML::LoadFile(p.string());
      for (const char* key : {"sensor_type", "comment", "rate_hz", "camera_model", "distortion_model", "pixel_format", "source_pixel_format"}) {
        if (n[key] && n[key].IsScalar()) j[key] = n[key].as<std::string>();
      }
      for (const char* key : {"resolution", "intrinsics", "distortion_coefficients"}) {
        if (n[key] && n[key].IsSequence()) j[key] = n[key].as<std::vector<double>>();
      }
      if (n["T_BS"] && n["T_BS"]["data"]) j["T_BS"] = n["T_BS"]["data"].as<std::vector<double>>();
    } catch (const std::exception&) {
      j["parse_error"] = true;
    }
    return j;
  }

  static bool is_cloud(const fs::path& p) {
    const auto e = p.extension().string();
    return e == ".bin" || e == ".xyzit";
  }

  fs::path root_;
  fs::path mav0_;
  std::vector<StreamInfo> streams_;
  std::map<std::string, std::vector<ImageFrame>> frames_;
  std::map<std::string, std::vector<CloudFrame>> clouds_;
};

// ---------------------------------------------------------------- image folder

class ImageFolderReader final : public DatasetReader {
 public:
  static Result<std::unique_ptr<DatasetReader>> open(const fs::path& path) {
    if (!fs::is_directory(path)) return make_error("data.format", "not a directory: '" + path.string() + "'");
    std::unique_ptr<ImageFolderReader> r(new ImageFolderReader(path));
    fs::path dir = path;
    if (!has_images(dir) && fs::is_directory(path / "images")) dir = path / "images";
    for (const auto& e : fs::directory_iterator(dir)) {
      if (e.is_regular_file() && is_image(e.path())) r->frames_.push_back({0, e.path()});
    }
    if (r->frames_.empty()) return make_error("data.format", "no images in '" + dir.string() + "'");
    // Natural order, so "left9" sorts before "left10".
    std::stable_sort(r->frames_.begin(), r->frames_.end(), [](const ImageFrame& a, const ImageFrame& b) {
      return natural_less(a.path.stem().string(), b.path.stem().string());
    });
    // File names count as timestamps only if every one of them is a number that fits: a 20-digit name
    // is not a nanosecond stamp, and std::stoll on it used to abort mscal (KI-10).
    r->numeric_ = std::all_of(r->frames_.begin(), r->frames_.end(), [](const ImageFrame& f) {
      const auto stem = f.path.stem().string();
      return all_digits(stem) && parse_int64(stem).has_value();
    });
    if (r->numeric_) {
      for (auto& f : r->frames_) f.timestamp_ns = parse_int64(f.path.stem().string()).value();
    }
    StreamInfo info{"images", "images", r->frames_.size(), image_details(r->frames_.front().path)};
    r->streams_.push_back(info);
    return std::unique_ptr<DatasetReader>(std::move(r));
  }

  std::string reader_id() const override { return "image_folder"; }
  const fs::path& root() const override { return root_; }
  std::vector<StreamInfo> streams() const override { return streams_; }
  nlohmann::json time_base() const override {
    if (numeric_) return {{"unit", "ns"}, {"clock_domain", "unknown"}, {"source", "file names"}};
    return {{"unit", "none"}, {"clock_domain", "unknown"}, {"source", "frame order only"}};
  }
  Result<std::vector<ImageFrame>> image_frames(const std::string& stream) const override {
    if (stream != "images") return make_error("data.stream", "image_folder has only stream 'images'");
    return frames_;
  }
  std::vector<fs::path> files() const override {
    std::vector<fs::path> out;
    for (const auto& f : frames_) out.push_back(f.path);
    return out;
  }

 private:
  explicit ImageFolderReader(fs::path root) : root_(std::move(root)) {}

  static bool has_images(const fs::path& dir) {
    for (const auto& e : fs::directory_iterator(dir)) {
      if (e.is_regular_file() && is_image(e.path())) return true;
    }
    return false;
  }

  // "left9" < "left10": compare digit runs numerically.
  static bool natural_less(const std::string& a, const std::string& b) {
    std::size_t i = 0, j = 0;
    while (i < a.size() && j < b.size()) {
      if (std::isdigit(static_cast<unsigned char>(a[i])) && std::isdigit(static_cast<unsigned char>(b[j]))) {
        std::size_t i2 = i, j2 = j;
        while (i2 < a.size() && std::isdigit(static_cast<unsigned char>(a[i2]))) ++i2;
        while (j2 < b.size() && std::isdigit(static_cast<unsigned char>(b[j2]))) ++j2;
        const std::string na = a.substr(i, i2 - i), nb = b.substr(j, j2 - j);
        const std::string ta = na.substr(std::min(na.find_first_not_of('0'), na.size()));
        const std::string tb = nb.substr(std::min(nb.find_first_not_of('0'), nb.size()));
        if (ta.size() != tb.size()) return ta.size() < tb.size();
        if (ta != tb) return ta < tb;
        i = i2;
        j = j2;
      } else {
        if (a[i] != b[j]) return a[i] < b[j];
        ++i;
        ++j;
      }
    }
    return a.size() - i < b.size() - j;
  }

  fs::path root_;
  bool numeric_ = false;
  std::vector<ImageFrame> frames_;
  std::vector<StreamInfo> streams_;
};

// ---------------------------------------------------------------- KITTI raw

// "2011-09-26 15:52:40.343739199" -> ns since the epoch, reading the wall-clock time as UTC.
std::int64_t parse_kitti_time(const std::string& s, bool* ok) {
  std::tm tm{};
  long frac = 0;
  char frac_buf[16] = {0};
  *ok = std::sscanf(s.c_str(), "%d-%d-%d %d:%d:%d.%15s", &tm.tm_year, &tm.tm_mon, &tm.tm_mday, &tm.tm_hour,
                    &tm.tm_min, &tm.tm_sec, frac_buf) >= 6;
  if (!*ok) return 0;
  std::string digits(frac_buf);
  digits.erase(std::remove_if(digits.begin(), digits.end(), [](unsigned char c) { return !std::isdigit(c); }), digits.end());
  digits = (digits + "000000000").substr(0, 9);
  frac = static_cast<long>(parse_int64(digits).value_or(0));  // nine digits, so it always fits
  tm.tm_year -= 1900;
  tm.tm_mon -= 1;
  return static_cast<std::int64_t>(timegm(&tm)) * 1000000000LL + frac;
}

class KittiRawReader final : public DatasetReader {
 public:
  static Result<std::unique_ptr<DatasetReader>> open(const fs::path& path) {
    std::unique_ptr<KittiRawReader> r(new KittiRawReader(path));
    for (const auto& e : fs::directory_iterator(path)) {
      if (!e.is_directory() || !fs::is_directory(e.path() / "data")) continue;
      const std::string name = e.path().filename().string();
      const bool images = name.rfind("image_", 0) == 0, lidar = name == "velodyne_points";
      if (!images && !lidar) continue;  // oxts (GNSS/IMU) is not read yet
      std::vector<fs::path> files;
      for (const auto& f : fs::directory_iterator(e.path() / "data")) {
        const auto ext = f.path().extension();
        if (f.is_regular_file() && (images ? is_image(f.path()) : (ext == ".bin" || ext == ".txt"))) files.push_back(f.path());
      }
      std::sort(files.begin(), files.end());
      if (files.empty()) continue;
      std::vector<std::int64_t> stamps;
      const fs::path ts = e.path() / "timestamps.txt";
      if (std::ifstream in(ts); in) {
        std::string line;
        while (std::getline(in, line)) {
          if (trim(line).empty()) continue;
          bool ok = false;
          stamps.push_back(parse_kitti_time(trim(line), &ok));
          if (!ok) return make_error("data.format", "bad timestamp in '" + ts.string() + "': " + line);
        }
        r->aux_files_.push_back(ts);
      }
      if (!stamps.empty() && stamps.size() != files.size()) {
        return make_error("data.format", name + ": " + std::to_string(files.size()) + " files but " +
                                             std::to_string(stamps.size()) + " timestamps");
      }
      Stream s;
      s.lidar = lidar;
      for (std::size_t i = 0; i < files.size(); ++i) s.frames.push_back({stamps.empty() ? 0 : stamps[i], files[i]});
      nlohmann::json details = images ? image_details(files.front()) : nlohmann::json{{"format", files.front().extension().string()}};
      r->infos_.push_back({name, lidar ? "lidar" : "images", files.size(), details});
      r->streams_[name] = std::move(s);
    }
    if (r->streams_.empty()) return make_error("data.format", "no image_0x/ or velodyne_points/ with data/ under '" + path.string() + "'");
    std::sort(r->infos_.begin(), r->infos_.end(), [](const StreamInfo& a, const StreamInfo& b) { return a.name < b.name; });
    return std::unique_ptr<DatasetReader>(std::move(r));
  }

  std::string reader_id() const override { return "kitti_raw"; }
  const fs::path& root() const override { return root_; }
  std::vector<StreamInfo> streams() const override { return infos_; }
  nlohmann::json time_base() const override {
    return {{"unit", "ns"}, {"clock_domain", "kitti_timestamps"},
            {"source", "<stream>/timestamps.txt (local wall-clock time, read as UTC)"}};
  }
  Result<std::vector<ImageFrame>> image_frames(const std::string& stream) const override {
    const auto it = streams_.find(stream);
    if (it == streams_.end() || it->second.lidar) return make_error("data.stream", "no image stream '" + stream + "'");
    std::vector<ImageFrame> out;
    for (const auto& f : it->second.frames) out.push_back({f.timestamp_ns, f.path});
    return out;
  }
  Result<std::vector<CloudFrame>> cloud_frames(const std::string& stream) const override {
    const auto it = streams_.find(stream);
    if (it == streams_.end() || !it->second.lidar) return make_error("data.stream", "no LiDAR stream '" + stream + "'");
    return it->second.frames;
  }
  std::vector<fs::path> files() const override {
    std::vector<fs::path> out = aux_files_;
    for (const auto& [name, s] : streams_) {
      for (const auto& f : s.frames) out.push_back(f.path);
    }
    return out;
  }

 private:
  struct Stream {
    bool lidar = false;
    std::vector<CloudFrame> frames;
  };
  explicit KittiRawReader(fs::path root) : root_(std::move(root)) {}

  fs::path root_;
  std::map<std::string, Stream> streams_;
  std::vector<StreamInfo> infos_;
  std::vector<fs::path> aux_files_;
};

std::string sample_hash(const fs::path& p, std::uintmax_t size) {
  constexpr std::uintmax_t kBlock = 4096;
  std::ifstream in(p, std::ios::binary);
  Sha256 sha;
  std::vector<char> buf(kBlock);
  const std::uintmax_t offsets[3] = {0, size > kBlock ? size / 2 : 0, size > kBlock ? size - kBlock : 0};
  for (int i = 0; i < 3; ++i) {
    in.clear();
    in.seekg(static_cast<std::streamoff>(offsets[i]));
    in.read(buf.data(), static_cast<std::streamsize>(std::min(kBlock, size)));
    sha.update(buf.data(), static_cast<std::size_t>(in.gcount()));
    if (size <= kBlock) break;
  }
  return sha.hex_digest();
}

}  // namespace

Result<std::unique_ptr<DatasetReader>> open_reader(const std::string& reader, const fs::path& path_in) {
  std::error_code ec;
  const fs::path path = fs::canonical(path_in, ec);
  if (ec) return make_error("data.not_found", "dataset path not found: '" + path_in.string() + "'");
  if (reader == "euroc_asl") return EurocAslReader::open(path);
  if (reader == "image_folder") return ImageFolderReader::open(path);
  if (reader == "tum_vi_npy") return detail::open_tum_vi_npy(path);
  if (reader == "imu_csv") return detail::open_imu_csv(path);
  if (reader == "kitti_raw") return KittiRawReader::open(path);
  if (reader == "auto") {
    if (fs::is_regular_file(path) && path.extension() == ".npy") return detail::open_tum_vi_npy(path);
    if (fs::is_regular_file(path) && path.extension() == ".csv") return detail::open_imu_csv(path);
    if (fs::is_directory(path / "mav0") || path.filename() == "mav0") return EurocAslReader::open(path);
    if (fs::is_directory(path / "velodyne_points") || fs::is_directory(path / "image_00")) return KittiRawReader::open(path);
    return ImageFolderReader::open(path);
  }
  return make_error("data.reader",
                    "unknown reader '" + reader + "' (auto, euroc_asl, image_folder, tum_vi_npy, imu_csv, kitti_raw)");
}

model::Fingerprint compute_fingerprint(const fs::path& root, const std::vector<fs::path>& files_in) {
  std::vector<fs::path> files = files_in;
  std::sort(files.begin(), files.end());
  files.erase(std::unique(files.begin(), files.end()), files.end());
  Sha256 manifest;
  model::Fingerprint fp;
  fp.method = "sampled-sha256.v1";
  for (const auto& f : files) {
    std::error_code ec;
    const auto size = fs::file_size(f, ec);
    if (ec) continue;
    const auto mtime = fs::last_write_time(f, ec).time_since_epoch();
    const auto mtime_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(mtime).count();
    std::ostringstream line;
    line << fs::relative(f, root).generic_string() << '\t' << size << '\t' << mtime_ns << '\t'
         << sample_hash(f, size) << '\n';
    manifest.update(line.str());
    ++fp.file_count;
    fp.total_bytes += size;
  }
  fp.manifest_sha256 = manifest.hex_digest();
  fp.computed_at = utc_now_iso8601();
  return fp;
}

}  // namespace mscal::data
