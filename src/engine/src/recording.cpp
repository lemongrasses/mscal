#include "mscal/engine/recording.hpp"

#include <chrono>

namespace mscal::engine {

Result<devices::RecordSummary> record(devices::Device& device, const RecordRequest& request, const std::atomic<bool>* cancel) {
  MSCAL_TRY(device.open());
  auto rec = devices::Recorder::create(device, request.options);
  if (!rec.ok()) return rec.error();
  MSCAL_TRY(device.start(*rec.value()));
  const auto start = std::chrono::steady_clock::now();
  for (;;) {
    if (device.wait_finished(0.05)) {
      if (const std::string why = device.ended_by_itself(); !why.empty()) rec.value()->ends_early(why);
      break;
    }
    if (cancel && cancel->load()) break;
    if (rec.value()->stopped()) break;  // free-space guard or a write error: stop the device too
    if (request.max_duration_s > 0 &&
        std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count() >= request.max_duration_s) {
      break;
    }
  }
  device.stop();
  return rec.value()->finish();
}

}  // namespace mscal::engine
