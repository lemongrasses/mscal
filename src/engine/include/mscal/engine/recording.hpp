#pragma once

// Recording (ADR-0007 §1): a Device's samples written as an ordinary dataset folder through the
// Recorder; the folder is then imported like any other recording, and calibration reads it, never the
// device. The GUI and the CLI call this; hardware devices come only from devices::open_hardware, which
// refuses while the hardware gate is closed.

#include <atomic>
#include <string>

#include "mscal/core/result.hpp"
#include "mscal/devices/device.hpp"
#include "mscal/devices/recorder.hpp"

namespace mscal::engine {

struct RecordRequest {
  devices::RecordOptions options;
  double max_duration_s = 0;  // stop after this long; 0: until a finite source (replay, simulation) is done
};

// Looks on while record() records. It cannot change or withhold a sample: what it sees is what is written.
class RecordObserver {
 public:
  virtual ~RecordObserver() = default;
  // On the thread of record(), in this order:
  virtual Status opened(const devices::Device&) { return ok_status(); }  // its streams are known; an error ends it here
  virtual void recording() {}                                            // the folder is there, the device starts next
  virtual bool goes_on() { return true; }                                // about every 50 ms; false: stop now
  // The device has stopped, the recording is not closed yet (also when the device did not start). A reason returned
  // here makes it a recording that ended early.
  virtual std::string ended() { return {}; }
  // On the device's thread, before the sample goes to the Recorder:
  virtual void image(const devices::ImageSample&) {}
  virtual void imu(const devices::ImuSample&) {}
  virtual void cloud(const devices::CloudSample&) {}
  virtual void lost(const std::string& /*stream*/, std::size_t /*total*/) {}
};

// Opens and starts `device`, records until it is done, `max_duration_s` passed or `cancel` is set, stops
// it and writes capture.json. A live device needs max_duration_s or cancel to end.
Result<devices::RecordSummary> record(devices::Device& device, const RecordRequest& request,
                                      const std::atomic<bool>* cancel = nullptr, RecordObserver* observer = nullptr);

}  // namespace mscal::engine
