// Endurance of a recording, without hardware: a camera and an IMU that number every sample deliver in real time, and
// everything in the files is compared with what was sent: pixels, size, format, values, both timestamps, and the counts
// of capture.json. Two seconds with small pictures in the ordinary suite, where a busy computer may drop (and count).
// For a long run, in which nothing may be dropped:
//   MSCAL_ENDURANCE_S=600 MSCAL_ENDURANCE_DIR=<folder on the recording disk> \
//     build/dev/bin/test_recording_endurance --gtest_filter='*CameraAndImu*'     (about 1.6 GB per minute)
//   MSCAL_ENDURANCE_S=14400 ... --gtest_filter='*ImuAlone*'
// Also MSCAL_ENDURANCE_FPS (20), _SIZE (1920x1200), _FORMAT (bayer_bggr8), _IMU_HZ (200).

#include <gtest/gtest.h>
#include <malloc.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <functional>
#include <iostream>
#include <random>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <opencv2/imgcodecs.hpp>

#include "mscal/core/fs.hpp"
#include "mscal/core/ids.hpp"
#include "mscal/data/pixel_format.hpp"
#include "mscal/devices/recorder.hpp"
#include "mscal/devices/recording_check.hpp"
#include "mscal/engine/recording.hpp"

namespace mscal::devices {
namespace {

using Clock = std::chrono::steady_clock;

std::string env(const char* name, const std::string& fallback) {
  const char* v = std::getenv(name);
  return v && *v ? v : fallback;
}

std::size_t resident_mib() {
  std::ifstream in("/proc/self/statm");
  std::size_t total = 0, resident = 0;
  in >> total >> resident;
  return resident * 4096 / (1024 * 1024);
}

// What the program uses of it. After a stall of the disk the allocator keeps the memory of the pictures that waited and
// uses it again for the next ones: resident memory then stays up without anything growing.
std::size_t in_use_mib() {
  const auto m = mallinfo2();
  return (m.uordblks + m.hblkhd) / (1024 * 1024);
}

struct Plan {
  double seconds = 2, fps = 20, imu_hz = 200;  // fps 0: no camera
  int width = 320, height = 200;
  std::string format = "bayer_bggr8";
  bool long_run = false;  // nothing may be dropped
  fs::path base = fs::temp_directory_path();
};

Plan plan(bool camera) {
  Plan p;
  p.seconds = std::atof(env("MSCAL_ENDURANCE_S", "0").c_str());
  p.long_run = p.seconds > 0;
  if (!p.long_run) p.seconds = 2;
  p.fps = camera ? std::atof(env("MSCAL_ENDURANCE_FPS", "20").c_str()) : 0;
  p.imu_hz = std::atof(env("MSCAL_ENDURANCE_IMU_HZ", "200").c_str());
  p.format = env("MSCAL_ENDURANCE_FORMAT", "bayer_bggr8");
  const std::string size = env("MSCAL_ENDURANCE_SIZE", p.long_run ? "1920x1200" : "320x200");
  EXPECT_EQ(std::sscanf(size.c_str(), "%dx%d", &p.width, &p.height), 2) << size;
  p.base = env("MSCAL_ENDURANCE_DIR", p.base.string());
  return p;
}

// Sample k of each stream is known, so a file can be checked without keeping what was sent.
class NumberedRig final : public Device {
 public:
  explicit NumberedRig(const Plan& p) : p_(p) {
    const auto f = data::parse_pixel_format(p.format).value();
    bytes_ = static_cast<std::size_t>(f.bytes_per_value());
    const std::size_t values = static_cast<std::size_t>(p.width) * static_cast<std::size_t>(p.height) * static_cast<std::size_t>(f.channels);
    std::mt19937 rng(1);
    std::normal_distribution<double> noise(0, 3);
    for (auto& s : scenes_) {  // a gradient with noise: compresses like a picture, not like a flat test image
      s.resize(values * bytes_);
      for (std::size_t i = 0; i < values; ++i) {
        const double v = 40 + 150.0 * static_cast<double>(i % static_cast<std::size_t>(p.width)) / p.width + noise(rng);
        const int q = static_cast<int>(std::clamp(v, 0.0, 255.0) * static_cast<double>(1 << (f.bits - 8)));
        s[i * bytes_] = static_cast<std::uint8_t>(q & 0xff);
        if (bytes_ == 2) s[i * bytes_ + 1] = static_cast<std::uint8_t>(q >> 8);
      }
    }
  }
  ~NumberedRig() override { stop(); }

  // The number is written into the first 32 values, one bit each (0 or 1): valid in every format.
  std::vector<std::uint8_t> picture(std::uint64_t k) const {
    auto px = scenes_[k % scenes_.size()];
    for (std::size_t b = 0; b < 32; ++b) {
      px[b * bytes_] = static_cast<std::uint8_t>((k >> b) & 1);
      if (bytes_ == 2) px[b * bytes_ + 1] = 0;
    }
    return px;
  }
  static std::array<double, 6> motion(std::uint64_t k) {
    const double x = static_cast<double>(k);
    return {std::sin(x * 0.01), std::cos(x * 0.013), x * 1e-6, 0.1 * std::sin(x * 0.02), -0.2, 9.81 + 1e-3 * std::cos(x * 0.03)};
  }
  // The device's own clock: another start, and 50 ppm fast.
  static std::int64_t device_ns(std::int64_t host_since_start) {
    return 5'000'000'000LL + host_since_start + host_since_start / 20'000;
  }

  DeviceIdentity identity() const override { return {"mock", "mscal", "numbered rig", "0", "", "simulated"}; }
  std::vector<StreamDesc> streams() const override {
    std::vector<StreamDesc> s;
    if (p_.fps > 0) s.push_back({"cam0", "images", p_.fps, "device:camera", p_.format});
    s.push_back({"imu0", "imu", p_.imu_hz, "device:imu"});
    return s;
  }
  Status open() override { return ok_status(); }
  Status start(StreamSink& sink) override {
    begin_ = Clock::now();
    if (p_.fps > 0) threads_.emplace_back([this, &sink] {
      pace(p_.fps, cam_host, [&](std::uint64_t k, Stamp t) { sink.image({"cam0", t, p_.format, p_.width, p_.height, picture(k)}); });
    });
    threads_.emplace_back([this, &sink] {
      pace(p_.imu_hz, imu_host, [&](std::uint64_t k, Stamp t) {
        const auto m = motion(k);
        sink.imu({"imu0", t, {m[0], m[1], m[2]}, {m[3], m[4], m[5]}});
      });
    });
    return ok_status();
  }
  void stop() override {
    stop_ = true;
    for (auto& t : threads_) t.join();
    threads_.clear();
  }
  bool wait_finished(double s) override {
    std::this_thread::sleep_for(std::chrono::duration<double>(s));
    return false;
  }
  Json settings_snapshot() const override { return Json::object(); }

  std::vector<std::int64_t> cam_host, imu_host;  // when sample k was sent; read after stop()
  std::int64_t begin_ns() const { return ns(begin_); }

 private:
  static std::int64_t ns(Clock::time_point t) { return std::chrono::duration_cast<std::chrono::nanoseconds>(t.time_since_epoch()).count(); }
  void pace(double hz, std::vector<std::int64_t>& sent, const std::function<void(std::uint64_t, Stamp)>& push) {
    const auto n = static_cast<std::uint64_t>(p_.seconds * hz);
    sent.resize(n);  // touched now, so that it does not look like the recorder's memory growing
    sent.clear();
    for (std::uint64_t k = 0; k < n && !stop_; ++k) {
      std::this_thread::sleep_until(begin_ + std::chrono::nanoseconds(static_cast<std::int64_t>(static_cast<double>(k) * 1e9 / hz)));
      const std::int64_t now = ns(Clock::now());
      sent.push_back(now);
      push(k, Stamp{now, device_ns(now - ns(begin_))});
    }
  }
  Plan p_;
  std::size_t bytes_ = 1;
  std::array<std::vector<std::uint8_t>, 5> scenes_;
  Clock::time_point begin_;
  std::atomic<bool> stop_{false};
  std::vector<std::thread> threads_;
};

std::vector<std::vector<std::string>> rows(const fs::path& csv) {
  std::vector<std::vector<std::string>> out;
  std::ifstream in(csv);
  for (std::string line; std::getline(in, line);) {
    if (line.empty() || line[0] == '#') continue;
    std::vector<std::string> r;
    std::stringstream ss(line);
    for (std::string c; std::getline(ss, c, ',');) r.push_back(c);
    out.push_back(std::move(r));
  }
  return out;
}

std::int64_t to_ns(const std::string& s) { return std::strtoll(s.c_str(), nullptr, 10); }

// The rows of one stream against what was sent: which samples are there, in order, each with its own times.
// Returns the number of the sample in each row of data.csv.
std::vector<std::uint64_t> check_times(const fs::path& dir, const std::vector<std::int64_t>& sent, std::int64_t begin,
                                       const std::vector<std::vector<std::string>>& data) {
  const auto stamps = rows(dir / "device_stamps.csv");
  EXPECT_EQ(data.size(), stamps.size()) << dir;
  std::vector<std::uint64_t> numbers;
  std::size_t wrong = 0, k = 0;
  std::int64_t utc_minus_steady = 0;  // one constant for the whole recording
  for (std::size_t i = 0; i < std::min(data.size(), stamps.size()); ++i) {
    const std::int64_t utc = to_ns(stamps[i].at(0)), device = to_ns(stamps[i].at(1)), host = to_ns(stamps[i].at(2));
    if (i == 0) utc_minus_steady = utc - host;
    while (k < sent.size() && sent[k] < host) ++k;
    const bool known = k < sent.size() && sent[k] == host;
    if (!known || device != NumberedRig::device_ns(host - begin) || utc - host != utc_minus_steady || to_ns(data[i].at(0)) != utc) ++wrong;
    numbers.push_back(known ? k++ : ~std::uint64_t{0});
  }
  EXPECT_EQ(wrong, 0u) << dir << ": rows whose times are not those of a sample that was sent";
  return numbers;
}

void record_and_compare(const Plan& p) {
  const fs::path out = p.base / ("mscal_endurance_" + new_id("rec"));
  struct Remove {
    fs::path dir;
    ~Remove() {
      if (!std::getenv("MSCAL_KEEP_TEST_DIR")) fs::remove_all(dir);
    }
  } cleanup{out};
  NumberedRig rig(p);
  // Through engine::record, the loop of every recording (mscal record, the simple page).
  engine::RecordRequest request;
  request.options.out_dir = out;
  request.options.min_free_bytes = p.long_run ? std::uint64_t{2} << 30 : std::uint64_t{1} << 20;
  request.max_duration_s = p.seconds;
  // Memory after a tenth of the run against the end: a leak would grow with the recording.
  struct Memory {
    std::size_t warm = 0, peak = 0, last = 0;
    void add(std::size_t now, bool warmed_up) {
      last = now;
      if (!warm && warmed_up) warm = now;
      if (warm) peak = std::max(peak, now);
    }
    std::string text() const {
      return std::to_string(warm) + " MiB after a tenth of the run, at most " + std::to_string(peak) + ", " + std::to_string(last) + " at the end";
    }
  } resident, in_use;  // read after the thread has ended
  std::atomic<bool> recorded{false};
  std::thread memory([&] {
    const auto t0 = Clock::now();
    double next_line = 60;
    while (!recorded) {
      std::this_thread::sleep_for(std::chrono::duration<double>(std::min(0.5, p.seconds / 10)));
      const double elapsed = std::chrono::duration<double>(Clock::now() - t0).count();
      if (recorded) break;
      resident.add(resident_mib(), elapsed > p.seconds / 10);
      in_use.add(in_use_mib(), elapsed > p.seconds / 10);
      if (elapsed >= next_line) {
        std::cout << "  " << static_cast<int>(elapsed / 60) << " min, memory " << resident.last << " MiB, in use " << in_use.last << std::endl;
        next_line += std::max(60.0, p.seconds / 20);
      }
    }
  });
  const auto done = engine::record(rig, request);
  recorded = true;
  memory.join();
  ASSERT_TRUE(done.ok()) << done.error().to_string();
  EXPECT_EQ(done.value().state, "complete") << done.value().stop_reason;

  const auto check = check_recording(out);
  ASSERT_TRUE(check.ok()) << check.error().to_string();
  for (const auto& problem : check.value().problems) ADD_FAILURE() << problem;

  const auto count = [&](const std::string& stream, std::size_t sent) {
    const auto& c = done.value().streams.at(stream);
    std::cout << stream << ": sent " << sent << ", received " << c.received << ", written " << c.written << ", dropped "
              << c.dropped_queue << " with the queue full, " << c.dropped_time << " for their time, " << c.dropped_stopped
              << " after the stop" << std::endl;
    EXPECT_EQ(c.received, sent);
    EXPECT_EQ(c.written + c.dropped_queue + c.dropped_time + c.dropped_stopped + c.write_errors, sent);
    EXPECT_EQ(c.write_errors, 0u);
    if (p.long_run) {
      EXPECT_EQ(c.written, sent) << "samples were dropped";
    }
    return c.written;
  };

  const fs::path imu = out / "mav0" / "imu0";
  const auto imu_rows = rows(imu / "data.csv");
  EXPECT_EQ(imu_rows.size(), count("imu0", rig.imu_host.size()));
  const auto imu_numbers = check_times(imu, rig.imu_host, rig.begin_ns(), imu_rows);
  std::size_t wrong_values = 0;
  for (std::size_t i = 0; i < imu_numbers.size(); ++i) {
    const auto m = NumberedRig::motion(imu_numbers[i]);
    bool same = imu_rows[i].size() == 7;
    for (std::size_t a = 0; same && a < 6; ++a) same = std::strtod(imu_rows[i][a + 1].c_str(), nullptr) == m[a];  // every digit
    wrong_values += same ? 0 : 1;
  }
  EXPECT_EQ(wrong_values, 0u) << "IMU rows that do not hold what was sent";

  if (p.fps > 0) {
    const fs::path cam = out / "mav0" / "cam0";
    const auto cam_rows = rows(cam / "data.csv");
    EXPECT_EQ(cam_rows.size(), count("cam0", rig.cam_host.size()));
    const auto numbers = check_times(cam, rig.cam_host, rig.begin_ns(), cam_rows);
    const auto manifest = Json::parse(read_file(out / "capture.json").value());
    for (const auto& s : manifest["streams"]) {
      if (s["name"] == "cam0") EXPECT_EQ(s["pixel_format"], p.format);
    }
    std::size_t wrong_pictures = 0;
    std::uintmax_t bytes = 0;
    for (std::size_t i = 0; i < numbers.size(); ++i) {
      const fs::path file = cam / "data" / cam_rows[i].at(1);
      const cv::Mat m = cv::imread(file.string(), cv::IMREAD_UNCHANGED);  // as stored: raw pixels, no conversion
      const auto px = rig.picture(numbers[i]);
      const bool same = !m.empty() && m.cols == p.width && m.rows == p.height && m.isContinuous() && m.total() * m.elemSize() == px.size() &&
                        std::memcmp(m.data, px.data(), px.size()) == 0;
      wrong_pictures += same ? 0 : 1;
      bytes += fs::file_size(file);
    }
    EXPECT_EQ(wrong_pictures, 0u) << "pictures that are not, bit for bit, what was sent";
    std::cout << "pictures: " << p.width << "x" << p.height << " " << p.format << ", " << static_cast<double>(bytes) / 1e6 / static_cast<double>(std::max<std::size_t>(1, numbers.size()))
              << " MB each" << std::endl;
  }

  // How late the source itself was: says whether this computer could have shown a problem at all.
  for (const auto* sent : {&rig.cam_host, &rig.imu_host}) {
    std::int64_t longest = 0;
    for (std::size_t i = 1; i < sent->size(); ++i) longest = std::max(longest, (*sent)[i] - (*sent)[i - 1]);
    if (!sent->empty()) std::cout << (sent == &rig.cam_host ? "cam0" : "imu0") << ": longest interval at the source " << static_cast<double>(longest) / 1e6 << " ms" << std::endl;
  }
  std::cout << "memory: " << resident.text() << "\nin use: " << in_use.text() << std::endl;
  if (p.long_run) {
    // Guards, not requirements.
    EXPECT_LT(in_use.last, in_use.warm + 64) << "memory grows with the recording";
    EXPECT_LT(resident.peak, resident.warm + (request.options.max_queue_bytes >> 20) + 64) << "more than the pictures that may wait";
  }
}

TEST(RecordingEndurance, CameraAndImu) { record_and_compare(plan(true)); }
TEST(RecordingEndurance, ImuAlone) { record_and_compare(plan(false)); }

}  // namespace
}  // namespace mscal::devices
