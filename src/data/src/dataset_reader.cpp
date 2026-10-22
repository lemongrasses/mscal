#include "mscal/data/dataset_reader.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <chrono>
#include <fstream>
#include <map>
#include <sstream>

#include <opencv2/imgcodecs.hpp>

#include "mscal/core/hash.hpp"
#include "mscal/core/time.hpp"
#include "imu_readers.hpp"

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
    return {{"unit", "ns"}, {"clock_domain", "unknown"},
            {"note", "EuRoC/ASL data.csv timestamps; time base not stated by the format"}};
  }

  Result<std::vector<ImageFrame>> image_frames(const std::string& stream) const override {
    const auto it = frames_.find(stream);
    if (it == frames_.end()) return make_error("data.stream", "no image stream '" + stream + "'");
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

  std::vector<fs::path> files() const override {
    std::vector<fs::path> out;
    for (const auto& s : streams_) {
      const fs::path dir = mav0_ / s.name;
      for (const char* f : {"data.csv", "sensor.yaml"}) {
        if (fs::exists(dir / f)) out.push_back(dir / f);
      }
      if (const auto it = frames_.find(s.name); it != frames_.end()) {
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
      const bool has_images = fs::is_directory(dir / "data");
      info.kind = has_images ? "images" : (info.name.rfind("imu", 0) == 0 ? "imu" : "other");
      if (info.kind == "images") {
        std::size_t missing = 0;
        auto frames = read_image_csv(dir, &missing);
        if (!frames.ok()) return frames.error();
        info.count = frames.value().size();
        info.details = frames.value().empty() ? nlohmann::json::object()
                                              : image_details(frames.value().front().path);
        if (missing > 0) info.details["missing_images"] = missing;
        frames_[info.name] = std::move(frames).value();
      } else {
        info.count = count_csv_rows(dir / "data.csv");
      }
      if (!sensor.empty()) info.details["sensor_yaml"] = sensor;
      streams_.push_back(std::move(info));
    }
    if (streams_.empty()) return make_error("data.format", "no streams with data.csv in '" + mav0_.string() + "'");
    return ok_status();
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
      try {
        f.timestamp_ns = std::stoll(line.substr(0, comma));
      } catch (...) {
        continue;
      }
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

  static std::size_t count_csv_rows(const fs::path& csv) {
    std::ifstream in(csv);
    std::string line;
    std::size_t n = 0;
    while (std::getline(in, line)) {
      if (!line.empty() && line[0] != '#') ++n;
    }
    return n;
  }

  static nlohmann::json sensor_yaml(const fs::path& p) {
    nlohmann::json j = nlohmann::json::object();
    if (!fs::exists(p)) return j;
    try {
      const YAML::Node n = YAML::LoadFile(p.string());
      for (const char* key : {"sensor_type", "comment", "rate_hz", "camera_model", "distortion_model"}) {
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

  fs::path root_;
  fs::path mav0_;
  std::vector<StreamInfo> streams_;
  std::map<std::string, std::vector<ImageFrame>> frames_;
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
    r->numeric_ = std::all_of(r->frames_.begin(), r->frames_.end(),
                              [](const ImageFrame& f) { return all_digits(f.path.stem().string()); });
    if (r->numeric_) {
      for (auto& f : r->frames_) f.timestamp_ns = std::stoll(f.path.stem().string());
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
  if (reader == "auto") {
    if (fs::is_regular_file(path) && path.extension() == ".npy") return detail::open_tum_vi_npy(path);
    if (fs::is_regular_file(path) && path.extension() == ".csv") return detail::open_imu_csv(path);
    if (fs::is_directory(path / "mav0") || path.filename() == "mav0") return EurocAslReader::open(path);
    return ImageFolderReader::open(path);
  }
  return make_error("data.reader",
                    "unknown reader '" + reader + "' (auto, euroc_asl, image_folder, tum_vi_npy, imu_csv)");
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
