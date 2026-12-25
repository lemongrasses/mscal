#pragma once

// A scripted live source for the collector and the simple page: rendered boards and a moving IMU at a driver's pace.
// Synthetic; no hardware, no ROS.

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <functional>
#include <optional>
#include <thread>
#include <vector>

#include "mscal/devices/device.hpp"
#include "mscal/targets/target.hpp"
#include "synthetic.hpp"

namespace mscal::testing {

using devices::ImageSample;
using devices::ImuSample;
using model::Json;

inline const Json kBoard = {{"type", "checkerboard"}, {"rows", 6}, {"cols", 9}, {"square_size_m", 0.03}};
inline const cv::Matx33d kK(500, 0, 320, 0, 500, 240, 0, 0, 1);

// Boards over the whole image, near and far, tilted, into the corners (as the intrinsics tests use them).
inline std::vector<cv::Mat> board_images(int n) {
  auto poses = random_poses(n, 8 * 0.03, 5 * 0.03, 21);
  push_to_edges(poses, 8 * 0.03, 5 * 0.03, kK, {640, 480});
  std::vector<cv::Mat> out;
  for (const auto& p : poses) out.push_back(render_checkerboard(kK, p, 6, 9, 0.03, {640, 480}));
  return out;
}

// board_images(45) reaches the limit with two pictures only (the third falls 2 px short), which is enough for a recording
// and not while collecting (kLiveMargin). Here five poses in the middle are others, of which one more reaches far out.
// Only just: a slow computer leaves out pictures, so a test that waits for ENOUGH also sets ScriptedDevice::go_on.
inline std::vector<cv::Mat> board_images_with_margin() {
  auto out = board_images(65);
  std::move(out.begin() + 60, out.end(), out.begin() + 15);
  out.resize(45);
  return out;
}

// Four boards in the corners that reach further out than ENOUGH needs while collecting (349 px and more, 325 needed), each
// different enough from every pose of board_images_with_margin() and from each other to be taken (novelty 0.27 and more).
// At most one of four is held out from the fit, and three are needed.
inline std::vector<cv::Mat> far_board_images() {
  auto poses = random_poses(400, 8 * 0.03, 5 * 0.03, 22);
  push_to_edges(poses, 8 * 0.03, 5 * 0.03, kK, {640, 480}, 1);
  std::vector<cv::Mat> out;
  for (const std::size_t i : {25, 35, 139, 176}) out.push_back(render_checkerboard(kK, poses[i], 6, 9, 0.03, {640, 480}));
  return out;
}

inline ImageSample sample(const cv::Mat& img, std::int64_t t) {
  ImageSample s;
  s.stream = "cam0";
  s.stamp.host_ns = t;
  s.encoding = "mono8";
  s.width = img.cols, s.height = img.rows;
  s.data.assign(img.data, img.data + img.total());
  return s;
}

inline ImuSample imu_at(std::int64_t t0, std::int64_t t, const std::function<cv::Vec3d(double)>& rate) {
  ImuSample s;
  s.stream = "imu0";
  s.stamp.host_ns = t;
  const double x = static_cast<double>(t - t0) * 1e-9;
  const cv::Vec3d w = rate(x);
  s.gyro = {w[0], w[1], w[2]};
  s.accel = {2 * std::sin(7 * x), 0, 9.81};
  return s;
}

inline cv::Vec3d every_axis(double t) {
  return {0.9 * std::sin(2 * M_PI * 1.3 * t), 0.7 * std::sin(2 * M_PI * 2.1 * t + 1), 0.8 * std::sin(2 * M_PI * 2.9 * t + 2)};
}

// A scripted live source: what a driver delivers, at the pace given.
class ScriptedDevice final : public devices::Device {
 public:
  std::vector<cv::Mat> images;
  bool with_imu = false, imu_stamps_frozen = false, finite = true;
  std::string open_error;
  std::string ends_with;          // after the last image the source ends by itself, with this reason
  std::optional<std::size_t> lost_images;  // reported as lost before mscal
  // The camera stamps its pictures itself, 50 ms apart, and those for which this says so (counted from 0) never arrive.
  std::function<bool(std::size_t)> loses;
  std::size_t stamped = 0;
  double imu_gap_s = 0;           // the IMU is silent this long in the middle of the recording
  bool imu_bursts = false;        // complete, but 8 samples arrive at once every 40 ms
  bool imu_late = false;          // complete, but the computer is held up every 1.5 s: up to 80 ms late, caught up within 1 s
  std::size_t imu_bad = 0;        // the first IMU samples have a value that is not a number
  std::size_t images_twice = 0;   // the first images arrive again with the same time: the recorder drops the second
  std::size_t stamps_stop_after = 0;  // images; from then on the time stands still and the recorder drops them. 0: never
  std::size_t clock_back_after = 0;   // images; then the time is set back by an hour and runs on: the recorder drops them. 0: never
  int repeats = 1;                // every image is sent this many times (the board held still)
  // After the last image: `more` (far_board_images() when empty) round and round, as long as this says so. As a person does who is told that a
  // corner is missing; which pictures the live view searched, and how long its fit takes, depends on the computer.
  std::function<bool()> go_on;
  std::vector<cv::Mat> more;
  std::atomic<std::size_t>* count = nullptr;  // of the images sent, for the test
  // In step with who looks on: a picture is sent once this many before it were looked at, and by its own time it is 50 ms after
  // the last. So the same pictures are searched, in the same order and as far apart, on every computer. Without IMU.
  const std::atomic<std::size_t>* looked_at = nullptr;
  std::chrono::milliseconds pause{30};  // at least; see hold()

  devices::DeviceIdentity identity() const override { return {"test", "", "scripted", "", "", "simulated"}; }
  std::vector<devices::StreamDesc> streams() const override {
    std::vector<devices::StreamDesc> s{{"cam0", "images", 20, "unknown", "mono8"}};
    if (with_imu) s.push_back({"imu0", "imu", 200, "unknown"});
    return s;
  }
  Status open() override { return open_error.empty() ? ok_status() : Status(make_error("device.test", open_error)); }
  std::string ended_by_itself() const override { return done_ ? ends_with : std::string(); }
  Status start(devices::StreamSink& sink) override {
    if (lost_images) sink.lost("cam0", *lost_images);
    thread_ = std::thread([this, &sink] {
      const auto t0 = now();
      std::int64_t last_imu = t0;
      std::int64_t silent_from = 0;
      std::size_t sent = 0, images_sent = 0;
      std::int64_t image_time = 0;
      const auto send = [&](const cv::Mat& img) {
        if (++sent == images.size() / 2) silent_from = now();
        const auto gap = looked_at ? std::chrono::milliseconds(0) : hold(img);
        for (int r = 0; r < repeats && !stop_; ++r) {
          std::this_thread::sleep_for(gap);
          while (looked_at && !stop_ && *looked_at < images_sent) std::this_thread::sleep_for(std::chrono::milliseconds(1));
          if (looked_at && stop_) break;
          const std::int64_t t = looked_at ? t0 + static_cast<std::int64_t>(images_sent) * 50'000'000 : now();
          for (; with_imu && last_imu < t; last_imu += 5'000'000) {
            auto s = imu_at(t0, last_imu, every_axis);
            if (silent_from && last_imu >= silent_from && last_imu < silent_from + static_cast<std::int64_t>(imu_gap_s * 1e9)) continue;
            if (imu_bursts) s.stamp.host_ns = last_imu / 40'000'000 * 40'000'000 + last_imu % 40'000'000 / 50;
            if (imu_late) {
              const std::int64_t phase = (last_imu - t0) % 1'500'000'000;
              if (phase > 200'000'000) s.stamp.host_ns += std::max<std::int64_t>(0, 80'000'000 - (phase - 200'000'000) * 8 / 100);
            }
            if (imu_bad > 0) --imu_bad, s.gyro[1] = std::nan("");
            s.stamp.device_ns = imu_stamps_frozen ? 315964782000000000 : last_imu;
            sink.imu(s);
          }
          if (stamps_stop_after == 0 || images_sent < stamps_stop_after) image_time = t;
          if (clock_back_after > 0 && images_sent >= clock_back_after) image_time = t - 3'600'000'000'000;
          ++images_sent;
          if (count) ++*count;
          auto picture = sample(img, image_time);
          if (loses) picture.stamp.device_ns = 7'000'000'000 + static_cast<std::int64_t>(stamped) * 50'000'000;
          if (loses && loses(stamped++)) continue;
          sink.image(std::move(picture));
          if (images_twice > 0) --images_twice, sink.image(sample(img, image_time));
        }
      };
      for (const auto& img : images) send(img);
      if (go_on && more.empty()) more = far_board_images();
      for (std::size_t i = 0; go_on && !stop_ && go_on(); ++i) send(more[i % more.size()]);
      done_ = true;
    });
    return ok_status();
  }
  void stop() override {
    stop_ = true;
    if (thread_.joinable()) thread_.join();
  }
  bool wait_finished(double s) override {
    std::this_thread::sleep_for(std::chrono::duration<double>(s));
    return finite && done_;
  }
  Json settings_snapshot() const override { return {{"read_only", true}}; }
  ~ScriptedDevice() override { stop(); }

 private:
  // A pose counts as held still when two searched pictures show it. A person waits for the live view; this source
  // waits by how long a search takes here and now, so that a slow computer (emulated ARM64) sees every pose too.
  std::chrono::milliseconds hold(const cv::Mat& img) const {
    if (repeats < 2 || stop_) return pause;
    const auto began = std::chrono::steady_clock::now();
    (void)detector_->detect(img);
    const auto took = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - began);
    return std::max(pause, 2 * took);
  }
  static std::int64_t now() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
  }
  std::unique_ptr<targets::Detector> detector_ = targets::make_detector(targets::from_json(kBoard).value(), true).value();
  std::thread thread_;
  std::atomic<bool> stop_{false}, done_{false};
};

}  // namespace mscal::testing
