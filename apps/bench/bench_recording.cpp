// mscal-bench-recording: can this computer record a camera at the rate and size asked for? (docs/release-candidate.md)
//
// Drives the real Recorder with generated frames. It needs no camera, workspace or hardware policy, and has no code
// that could reach a device: the "device" is the simulated one and only names the stream. It writes below --out,
// which must not exist, and removes what it wrote.
//
//   peak       frames pushed as fast as the recorder takes them, per size, pixel format and encoder thread count
//   disk       sequential write of incompressible data, fdatasync included
//   sustained  one size and format paced at --fps for --minutes like a live camera (a full queue drops), with the
//              temperatures and clock rates the kernel reports: thermal throttling shows here, not in `peak`
//
// Exit code: 0 done, 3 the sustained run dropped or failed frames, 1 error.

#include <fcntl.h>
#include <sys/utsname.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <mutex>
#include <thread>

#include <CLI/CLI.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include "build_info.hpp"
#include "mscal/core/fs.hpp"
#include "mscal/core/parse.hpp"
#include "mscal/core/version.hpp"
#include "mscal/data/pixel_format.hpp"
#include "mscal/devices/recorder.hpp"
#include "mscal/devices/sources.hpp"

namespace {

namespace fs = std::filesystem;
using namespace mscal;
using Json = nlohmann::json;
using Clock = std::chrono::steady_clock;

double seconds_since(Clock::time_point t) { return std::chrono::duration<double>(Clock::now() - t).count(); }

std::string first_line(const fs::path& p) {
  std::ifstream f(p);
  std::string s;
  std::getline(f, s, '\0');
  s.resize(std::min(s.find('\n'), s.size()));
  return s;
}

Json host() {
  utsname u{};
  uname(&u);
  std::string cpu;
  std::ifstream f("/proc/cpuinfo");
  for (std::string l; std::getline(f, l);) {
    if (l.rfind("model name", 0) == 0) {
      cpu = l.substr(std::min(l.find(':') + 2, l.size()));
      break;
    }
  }
  return {{"machine", u.machine}, {"kernel", u.release}, {"cores", std::thread::hardware_concurrency()}, {"cpu", cpu},
          {"board", first_line("/proc/device-tree/model")}, {"opencv", cv::getVersionString()}, {"mscal", kVersion}};
}

// Highest temperature [deg C] and lowest current CPU clock [MHz] the kernel reports; -1 where it reports none.
std::pair<double, double> thermal() {
  double hot = -1, slow = -1;
  std::error_code ec;
  for (const auto& e : fs::directory_iterator("/sys/class/thermal", ec)) {
    if (e.path().filename().string().rfind("thermal_zone", 0) != 0) continue;
    if (const auto raw = parse_double(first_line(e.path() / "temp"))) {  // a zone may report nothing
      const double t = *raw / 1000;
      if (t > 0 && t < 150) hot = std::max(hot, t);
    }
  }
  for (const auto& e : fs::directory_iterator("/sys/devices/system/cpu", ec)) {
    // Not a CPU, or no cpufreq (container, emulation): nothing to read.
    if (const auto raw = parse_double(first_line(e.path() / "cpufreq" / "scaling_cur_freq"))) {
      const double mhz = *raw / 1000;
      slow = slow < 0 ? mhz : std::min(slow, mhz);
    }
  }
  return {hot, slow};
}

struct Frame {
  int w = 0, h = 0;
  data::PixelFormat format;
  std::vector<std::uint8_t> pixels;
};

// A blurred checkerboard with a gradient and sensor noise (sigma 3), tinted: the mosaic's neighbours differ as in a
// real colour image. PNG speed depends on the content; this stands in for a real scene, it is not one.
Frame make_frame(int w, int h, const data::PixelFormat& f) {
  cv::Mat scene(h, w, CV_32FC1), noise(h, w, CV_32FC1);
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) scene.at<float>(y, x) = 40.f + 100.f * static_cast<float>(x) / static_cast<float>(w) + ((x / 80 + y / 80) % 2 ? 100.f : 0.f);
  }
  cv::GaussianBlur(scene, scene, cv::Size(5, 5), 1.5);
  cv::theRNG().state = 1;
  cv::randn(noise, 0, 3);
  scene += noise;
  Frame out{w, h, f, {}};
  const int bytes = f.bytes_per_value();
  out.pixels.resize(static_cast<std::size_t>(w) * static_cast<std::size_t>(h) * static_cast<std::size_t>(f.channels * bytes));
  const double scale = static_cast<double>(1 << (f.bits - 8));
  std::size_t k = 0;
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      for (int c = 0; c < f.channels; ++c) {
        const char colour = f.channels == 3 ? (f.name == "rgb8" ? "rgb" : "bgr")[c] : f.bayer.empty() ? 'm' : f.bayer[static_cast<std::size_t>((y % 2) * 2 + x % 2)];
        const double gain = colour == 'b' ? 0.45 : colour == 'g' ? 0.8 : 1.0;
        const int v = std::clamp(static_cast<int>(scene.at<float>(y, x) * gain * scale), 0, (1 << f.bits) - 1);
        out.pixels[k++] = static_cast<std::uint8_t>(v & 0xff);
        if (bytes == 2) out.pixels[k++] = static_cast<std::uint8_t>(v >> 8);
      }
    }
  }
  return out;
}

Result<std::unique_ptr<devices::Recorder>> recorder(const fs::path& dir, const Frame& f, double fps, std::size_t threads, bool wait,
                                                    std::uint64_t min_free) {
  devices::MockOptions mo;  // never started: it only describes the stream
  devices::MockStream cam;
  cam.desc = {"cam0", "images", fps, "device:benchmark", f.format.name};
  mo.streams = {cam};
  const auto dev = devices::make_mock_device(mo);
  devices::RecordOptions o;
  o.out_dir = dir;
  o.encoder_threads = threads;
  o.wait_when_full = wait;
  if (wait) o.queue_capacity = 4;
  o.min_free_bytes = min_free;
  return devices::Recorder::create(*dev, o);
}

void push(devices::Recorder& r, const Frame& f, std::int64_t i, double fps) {
  r.image({"cam0", {1'000'000'000 + static_cast<std::int64_t>(static_cast<double>(i) * 1e9 / fps), std::nullopt}, f.format.name, f.w, f.h, f.pixels});
}

std::uintmax_t folder_bytes(const fs::path& dir) {
  std::uintmax_t n = 0;
  for (const auto& e : fs::directory_iterator(dir)) n += e.file_size();
  return n;
}

Result<double> disk_mb_per_s(const fs::path& file, std::size_t mib) {
  std::vector<std::uint8_t> block(std::size_t{8} << 20);
  cv::Mat(1, static_cast<int>(block.size()), CV_8UC1, block.data()).forEach<std::uint8_t>([](std::uint8_t& v, const int* p) {
    v = static_cast<std::uint8_t>((static_cast<std::uint32_t>(p[1]) * 2654435761u) >> 24);
  });
  const int fd = ::open(file.c_str(), O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC, 0644);
  if (fd < 0) return make_error("bench.disk", "cannot create " + file.string());
  const auto t0 = Clock::now();
  bool ok = true;
  const std::size_t blocks = std::max<std::size_t>(1, mib / 8);
  for (std::size_t i = 0; ok && i < blocks; ++i) {
    for (std::size_t done = 0; ok && done < block.size();) {
      const auto n = ::write(fd, block.data() + done, block.size() - done);
      ok = n > 0;
      if (ok) done += static_cast<std::size_t>(n);
    }
  }
  ok = ok && ::fdatasync(fd) == 0;
  const double s = seconds_since(t0);
  ::close(fd);
  fs::remove(file);
  if (!ok) return make_error("bench.disk", "writing " + file.string() + " failed (disk full?)");
  return static_cast<double>(blocks * block.size()) / 1e6 / s;
}

Result<std::pair<int, int>> parse_size(const std::string& s) {
  int w = 0, h = 0;
  char x = 0, rest = 0;
  if (std::sscanf(s.c_str(), "%d%c%d%c", &w, &x, &h, &rest) != 3 || x != 'x' || w < 16 || h < 16 || w > 16384 || h > 16384) {
    return make_error("bench.input", "size '" + s + "': WIDTHxHEIGHT expected, e.g. 1920x1200");
  }
  return std::pair{w, h};
}

int fail(const Error& e) {
  std::cerr << "error: " << e.message << "\n";
  return 1;
}

}  // namespace

int main(int argc, char** argv) {
  CLI::App app{"Recording throughput of this computer with generated frames (no camera; nothing is enumerated or opened)"};
  app.set_version_flag("--version", mscal::version_line("mscal-bench-recording"));
  std::string out, json, note, sustained_size, sustained_format = "bayer_bggr8";
  std::vector<std::string> sizes = {"1920x1200", "2448x2048"}, formats = {"mono8", "bayer_bggr8", "bgr8"};
  std::vector<std::size_t> threads = {1, 4};
  double fps = 20, minutes = 5, report_s = 10;
  int frames = 60;
  std::size_t disk_mib = 2048, min_free_mb = 2048, sustained_threads = 0;
  app.add_option("--out", out, "New folder for the test files, on the disk the recordings will go to (removed afterwards)")->required();
  app.add_option("--json", json, "Write the results here");
  app.add_option("--note", note, "Free text kept with the results (power mode, cooling, disk)");
  app.add_option("--sizes", sizes, "Peak: frame sizes")->delimiter(',')->capture_default_str();
  app.add_option("--formats", formats, "Peak: pixel formats (as recorded: docs/devices.md)")->delimiter(',')->capture_default_str();
  app.add_option("--threads", threads, "Peak: encoder threads")->delimiter(',')->capture_default_str();
  app.add_option("--frames", frames, "Peak: frames per case")->check(CLI::Range(1, 100000))->capture_default_str();
  app.add_option("--disk-mib", disk_mib, "Disk: MiB to write (0: skip)")->capture_default_str();
  app.add_option("--minutes", minutes, "Sustained: length (0: skip)")->check(CLI::Range(0.0, 1440.0))->capture_default_str();
  app.add_option("--fps", fps, "Sustained: frame rate")->check(CLI::Range(0.1, 1000.0))->capture_default_str();
  app.add_option("--sustained-size", sustained_size, "Sustained: frame size (default: the last of --sizes)");
  app.add_option("--sustained-format", sustained_format, "Sustained: pixel format")->capture_default_str();
  app.add_option("--sustained-threads", sustained_threads, "Sustained: encoder threads (0: the recorder's default)")->capture_default_str();
  app.add_option("--report-s", report_s, "Sustained: seconds per report line")->check(CLI::Range(0.5, 600.0))->capture_default_str();
  app.add_option("--min-free-mb", min_free_mb, "Stop below this much free space [MiB]")->capture_default_str();
  CLI11_PARSE(app, argc, argv);

  // Everything is checked before anything is written.
  std::vector<std::pair<int, int>> dims;
  for (const auto& s : sizes) {
    const auto d = parse_size(s);
    if (!d.ok()) return fail(d.error());
    dims.push_back(d.value());
  }
  const auto sustained_dims = parse_size(sustained_size.empty() ? (sizes.empty() ? "2448x2048" : sizes.back()) : sustained_size);
  if (!sustained_dims.ok()) return fail(sustained_dims.error());
  for (const auto& f : formats) {
    if (!data::parse_pixel_format(f)) return fail(make_error("bench.input", "unknown pixel format '" + f + "'"));
  }
  if (!data::parse_pixel_format(sustained_format)) return fail(make_error("bench.input", "unknown pixel format '" + sustained_format + "'"));
  const fs::path root = out;
  std::error_code ec;
  if (fs::exists(fs::symlink_status(root, ec))) return fail(make_error("bench.input", root.string() + " exists: give a new folder (it is removed afterwards)"));
  if (!fs::create_directories(root, ec)) return fail(make_error("bench.input", "cannot create " + root.string() + ": " + ec.message()));
  struct Cleanup {
    fs::path dir;
    ~Cleanup() {
      std::error_code e;
      fs::remove_all(dir, e);
    }
  } cleanup{root};
  const std::uint64_t min_free = static_cast<std::uint64_t>(min_free_mb) << 20;

  Json result = {{"schema", "mscal.bench_recording/1"}, {"host", host()}, {"note", note}, {"peak", Json::array()}};
  std::cout << "mscal-bench-recording (generated frames, no camera)\nhost " << result["host"].dump() << "\n";

  for (const auto& [w, h] : dims) {
    for (const auto& name : formats) {
      const Frame f = make_frame(w, h, *data::parse_pixel_format(name));
      for (const std::size_t n : threads) {
        const fs::path dir = root / "peak";
        auto rec = recorder(dir, f, 20, n, true, min_free);
        if (!rec.ok()) return fail(rec.error());
        const auto t0 = Clock::now();
        for (int i = 0; i < frames; ++i) push(*rec.value(), f, i, 20);
        const auto sum = rec.value()->finish();
        const double s = seconds_since(t0);
        if (!sum.ok()) return fail(sum.error());
        const std::size_t written = sum.value().streams.at("cam0").written;
        if (written != static_cast<std::size_t>(frames)) return fail(make_error("bench.peak", "only " + std::to_string(written) + " frames written: " + sum.value().stop_reason));
        const double mb = static_cast<double>(folder_bytes(dir / "mav0" / "cam0" / "data")) / 1e6;
        std::printf("peak  %dx%d %-12s %zu encoder thread(s): %6.1f fps, %5.2f MB/frame, %6.1f MB/s of files\n", w, h, name.c_str(), n, frames / s, mb / frames, mb / s);
        std::fflush(stdout);
        result["peak"].push_back({{"width", w}, {"height", h}, {"pixel_format", name}, {"encoder_threads", n}, {"fps", frames / s}, {"mb_per_frame", mb / frames}, {"file_mb_per_s", mb / s}});
        rec.value().reset();
        fs::remove_all(dir);
      }
    }
  }

  if (disk_mib > 0) {
    if (fs::space(root).available < (static_cast<std::uint64_t>(disk_mib) << 20) + min_free) return fail(make_error("bench.disk", "not enough free space for --disk-mib"));
    const auto d = disk_mb_per_s(root / "disk.bin", disk_mib);
    if (!d.ok()) return fail(d.error());
    std::printf("disk  %zu MiB sequential, fdatasync included: %.0f MB/s\n", disk_mib, d.value());
    result["disk_mb_per_s"] = d.value();
  }

  bool kept_up = true;
  if (minutes > 0) {
    const auto [w, h] = sustained_dims.value();
    const Frame f = make_frame(w, h, *data::parse_pixel_format(sustained_format));
    const fs::path dir = root / "sustained", files = dir / "mav0" / "cam0" / "data";
    auto rec = recorder(dir, f, fps, sustained_threads, false, min_free);
    if (!rec.ok()) return fail(rec.error());
    std::printf("sustained  %dx%d %s at %.1f fps for %.1f min\n", w, h, sustained_format.c_str(), fps, minutes);

    // The files are pushed to the disk (syncfs) and only then deleted, so a long run needs little space and the disk
    // still takes every byte. `data` counts what was on the disk before its deletion.
    std::atomic<bool> stop{false};
    std::atomic<std::uint64_t> synced_bytes{0}, synced_files{0};
    std::atomic<double> worst_sync{0};
    std::atomic<bool> sync_failed{false};
    const auto sync_and_delete = [&] {
      std::vector<std::pair<fs::path, std::uintmax_t>> seen;
      std::error_code e;
      // Not the newest second: those may still be being written.
      const auto limit = stop ? fs::file_time_type::max() : fs::file_time_type::clock::now() - std::chrono::seconds(1);
      for (const auto& x : fs::directory_iterator(files, e)) {
        std::error_code e1, e2;
        const auto t = x.last_write_time(e1);
        const auto n = x.file_size(e2);
        if (!e1 && !e2 && t < limit && x.path().extension() == ".png") seen.emplace_back(x.path(), n);
      }
      const int fd = ::open(dir.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC);
      const auto t0 = Clock::now();
      if (fd < 0 || ::syncfs(fd) != 0) sync_failed = true;
      if (fd >= 0) ::close(fd);
      worst_sync = std::max(worst_sync.load(), seconds_since(t0));
      for (const auto& [p, n] : seen) {
        fs::remove(p, e);
        synced_bytes += n;
        ++synced_files;
      }
    };
    std::thread syncer([&] {
      while (!stop) {
        for (int i = 0; i < 20 && !stop; ++i) std::this_thread::sleep_for(std::chrono::milliseconds(100));
        if (!stop) sync_and_delete();
      }
    });

    Json lines = Json::array();
    const auto t0 = Clock::now();
    const auto total = static_cast<std::int64_t>(minutes * 60 * fps);
    std::int64_t i = 0, late = 0;
    double next_report = report_s;
    std::uint64_t files_before = 0;
    double t_before = 0;
    for (; i < total && !rec.value()->stopped(); ++i) {
      const auto due = t0 + std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(static_cast<double>(i) / fps));
      if (Clock::now() > due + std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(1 / fps))) ++late;
      std::this_thread::sleep_until(due);
      push(*rec.value(), f, i, fps);
      if (const double t = seconds_since(t0); t >= next_report) {
        const auto [hot, mhz] = thermal();
        const std::uint64_t n = synced_files;
        const double rate = static_cast<double>(n - files_before) / (t - t_before);
        const std::int64_t behind = i + 1 - static_cast<std::int64_t>(n);  // pushed, not yet on the disk
        const auto shown = [](double v, const char* unit) { return v < 0 ? std::string("n/a") : std::to_string(std::lround(v)) + unit; };
        std::printf("  %6.0f s  on disk %6.1f fps, %4lld frames behind  hottest %s  slowest core %s\n", t, rate, static_cast<long long>(behind), shown(hot, " C").c_str(), shown(mhz, " MHz").c_str());
        std::fflush(stdout);
        lines.push_back({{"t_s", t}, {"on_disk_fps", rate}, {"frames_behind", behind}, {"hottest_c", hot < 0 ? Json() : Json(hot)}, {"slowest_core_mhz", mhz < 0 ? Json() : Json(mhz)}});
        files_before = n, t_before = t;
        next_report += report_s;
      }
    }
    const double pushed_s = seconds_since(t0);
    const auto sum = rec.value()->finish();
    const double finish_s = seconds_since(t0) - pushed_s;
    stop = true;
    syncer.join();
    sync_and_delete();
    if (!sum.ok()) return fail(sum.error());
    const auto& c = sum.value().streams.at("cam0");
    const bool complete = sum.value().state == "complete" && c.written == static_cast<std::size_t>(i) && i == total && synced_files == c.written && !sync_failed;
    // A generator that could not keep the pace did not test the rate that was asked for.
    const bool paced = late * 100 <= total;
    kept_up = complete && paced;
    std::printf("sustained  %lld frames: written %zu, dropped %zu, on disk %llu (%.1f MB/s); queue emptied %.1f s after the last frame; longest sync %.1f s\n",
                static_cast<long long>(i), c.written, sum.value().dropped(), static_cast<unsigned long long>(synced_files.load()),
                static_cast<double>(synced_bytes) / 1e6 / seconds_since(t0), finish_s, worst_sync.load());
    if (!paced) std::printf("sustained  the frame generator itself fell behind on %lld frames: the asked rate was not tested\n", static_cast<long long>(late));
    std::printf("sustained  %s\n", kept_up ? "KEPT UP: every frame written" : ("DID NOT KEEP UP" + (sum.value().stop_reason.empty() ? "" : ": " + sum.value().stop_reason)).c_str());
    result["sustained"] = {{"width", w}, {"height", h}, {"pixel_format", sustained_format}, {"fps", fps}, {"minutes", minutes},
                           {"frames", i}, {"written", c.written}, {"dropped", sum.value().dropped()}, {"on_disk", synced_files.load()},
                           {"disk_mb_per_s", static_cast<double>(synced_bytes) / 1e6 / seconds_since(t0)}, {"finish_s", finish_s}, {"worst_sync_s", worst_sync.load()},
                           {"generator_late", late}, {"state", sum.value().state}, {"kept_up", kept_up}, {"timeline", lines}};
  }
  if (!json.empty()) {
    if (auto st = write_file_atomic(json, result.dump(1) + "\n"); !st.ok()) return fail(st.error());
    std::cout << "results: " << json << "\n";
  }
  return kept_up ? 0 : 3;
}
