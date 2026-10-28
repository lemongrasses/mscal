#pragma once

// Recording (ADR-0007 §1): a Device's samples written as an ordinary dataset folder through the
// Recorder; the folder is then imported like any other recording, and calibration reads it, never the
// device. The GUI and the CLI call this; hardware devices come only from devices::open_hardware, which
// refuses while the hardware gate is closed.

#include <atomic>

#include "mscal/core/result.hpp"
#include "mscal/devices/device.hpp"
#include "mscal/devices/recorder.hpp"

namespace mscal::engine {

struct RecordRequest {
  devices::RecordOptions options;
  double max_duration_s = 0;  // stop after this long; 0: until a finite source (replay, simulation) is done
};

// Opens and starts `device`, records until it is done, `max_duration_s` passed or `cancel` is set, stops
// it and writes capture.json. A live device needs max_duration_s or cancel to end.
Result<devices::RecordSummary> record(devices::Device& device, const RecordRequest& request,
                                      const std::atomic<bool>* cancel = nullptr);

}  // namespace mscal::engine
