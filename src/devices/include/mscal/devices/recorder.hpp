#pragma once

// Recorder: the StreamSink that turns samples into an ordinary dataset (ADR-0007 §1): the ASL layout
// mscal already reads (mav0/<stream>/data.csv, images and scans under data/) plus capture.json, the
// manifest (schema mscal.capture/1): device identity, streams, the settings snapshot, the time base,
// sample and drop counts, software version.
//
// Time base of data.csv (one for all streams):
//   - HostReceive (default): the host receive time, steady clock, anchored to UTC at the start. Streams
//     from different devices share it, whatever their own clocks; transport latency and jitter stay in
//     it (stated in the manifest). Device timestamps go to <stream>/device_stamps.csv beside it.
//   - Device: the devices' own timestamps; refused unless every stream declares the same known clock
//     (e.g. a replayed dataset, or devices confirmed to be synchronised).
// Samples are queued (bounded) and written on the recorder's thread; a full queue drops the sample and
// counts it per stream (unless wait_when_full). Dropping is reported in the manifest, never silent.

#include <cstddef>
#include <cstdint>
#include <map>
#include <memory>
#include <string>

#include "mscal/devices/device.hpp"

namespace mscal::devices {

enum class TimeBase { HostReceive, Device };

struct RecordOptions {
  fs::path out_dir;             // the dataset root (mav0/ and capture.json go here); must not exist or be empty
  TimeBase time_base = TimeBase::HostReceive;
  std::size_t queue_capacity = 256;  // samples
  // A full queue makes the device wait instead of dropping: only for sources that are not real time
  // (replay as fast as possible, simulation). A live device never waits; it drops and counts.
  bool wait_when_full = false;
  std::string software = "mscal";
};

struct StreamCounts {
  std::size_t received = 0, written = 0, dropped_queue = 0, dropped_time = 0;  // dropped_time: not after the previous
};

struct RecordSummary {
  fs::path out_dir;
  std::map<std::string, StreamCounts> streams;
  std::size_t dropped() const;
};

class Recorder final : public StreamSink {
 public:
  // Checks the options against the device's streams (time base, names, kinds) and starts the writer.
  static Result<std::unique_ptr<Recorder>> create(const Device& device, RecordOptions options);
  ~Recorder() override;

  void image(ImageSample s) override;
  void imu(ImuSample s) override;
  void cloud(CloudSample s) override;

  // Writes what is queued, then capture.json. Call after the device stopped.
  Result<RecordSummary> finish();

 private:
  struct Impl;
  explicit Recorder(std::unique_ptr<Impl> impl);
  std::unique_ptr<Impl> impl_;
};

}  // namespace mscal::devices
