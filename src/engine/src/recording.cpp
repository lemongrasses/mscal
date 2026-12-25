#include "mscal/engine/recording.hpp"

#include <chrono>

namespace mscal::engine {
namespace {

struct Forward final : devices::StreamSink {  // to the observer, then to the recorder
  devices::Recorder& recorder;
  RecordObserver& observer;
  Forward(devices::Recorder& r, RecordObserver& o) : recorder(r), observer(o) {}
  void image(devices::ImageSample s) override {
    observer.image(s);
    recorder.image(std::move(s));
  }
  void imu(devices::ImuSample s) override {
    observer.imu(s);
    recorder.imu(std::move(s));
  }
  void cloud(devices::CloudSample s) override {
    observer.cloud(s);
    recorder.cloud(std::move(s));
  }
  void lost(const std::string& stream, std::size_t total) override {
    observer.lost(stream, total);
    recorder.lost(stream, total);
  }
};

}  // namespace

Result<devices::RecordSummary> record(devices::Device& device, const RecordRequest& request, const std::atomic<bool>* cancel,
                                      RecordObserver* observer) {
  RecordObserver nobody;
  RecordObserver& o = observer ? *observer : nobody;
  MSCAL_TRY(device.open());
  MSCAL_TRY(o.opened(device));
  auto rec = devices::Recorder::create(device, request.options);
  if (!rec.ok()) return rec.error();
  Forward sink(*rec.value(), o);
  o.recording();
  const Status started = device.start(sink);
  const auto start = std::chrono::steady_clock::now();
  while (started.ok()) {
    if (device.wait_finished(0.05)) {
      if (const std::string why = device.ended_by_itself(); !why.empty()) rec.value()->ends_early(why);
      break;
    }
    if (cancel && cancel->load()) break;
    if (rec.value()->stopped()) break;  // free-space guard or a write error: stop the device too
    if (!o.goes_on()) break;
    if (request.max_duration_s > 0 &&
        std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count() >= request.max_duration_s) {
      break;
    }
  }
  device.stop();
  rec.value()->device_report(device.end_report());
  if (const std::string why = o.ended(); !why.empty()) rec.value()->ends_early(why);
  if (!started.ok()) {
    rec.value()->ends_early(started.error().message);
    (void)rec.value()->finish();
    return started.error();
  }
  return rec.value()->finish();
}

}  // namespace mscal::engine
