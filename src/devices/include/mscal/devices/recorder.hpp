#pragma once

// Recorder: the StreamSink that turns samples into an ordinary dataset (ADR-0007 §1): the ASL layout
// mscal already reads (mav0/<stream>/data.csv, images and scans under data/) plus capture.json, the
// manifest (schema mscal.capture/5; /6 for a camera read directly, which adds its end report): device identity, streams, the settings snapshot, the time base,
// sample and drop counts, software version.
//
// Time base of data.csv (one for all streams):
//   - HostReceive (default): the host receive time, steady clock, anchored to UTC at the start. Streams
//     from different devices share it, whatever their own clocks; transport latency and jitter stay in
//     it (stated in the manifest). Device timestamps go to <stream>/device_stamps.csv beside it.
//   - Device: the devices' own timestamps; refused unless every stream declares the same known clock
//     (e.g. a replayed dataset, or devices confirmed to be synchronised).
// Pixel format: frames are stored as they come (a Bayer mosaic as a one-channel PNG); the stream's pixel format is
// stated in capture.json and in mav0/<stream>/sensor.yaml, which readers convert by (data/pixel_format.hpp). A frame
// that is not in its stream's stated format stops the recording (state "failed"): it would be misread later.
// Samples are queued (bounded by count and bytes) and written on the recorder's thread (image files encoded on
// a few encoder threads, their rows committed in arrival order); a full queue drops the sample and
// counts it per stream (unless wait_when_full). Dropping is reported in the manifest, never silent.
//
// Reliability (docs/devices.md, since schema mscal.capture/2): capture.json is written at the start (state
// "recording") and rewritten at every flush; every write is checked (a sample counts as written only when its
// file and rows were written; the first error stops the recording: state "failed"); the CSV files are flushed
// every flush_interval_s; below min_free_bytes on the output file system the recording stops cleanly (state
// "stopped"). While it records, the Recorder holds an exclusive lock (flock) on the mav0/ directory: check,
// recover and import tell a recording in progress from an interrupted one (the kernel drops the lock when
// the process dies). The CSV files are fdatasync'ed at every flush (image files are not: recover drops rows
// whose file is cut). An interrupted folder (state still "recording", unlocked) is checked and recovered with
// check_recording / recover_recording (recording_check.hpp).

#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>

#include "mscal/devices/device.hpp"

namespace mscal::devices {

enum class TimeBase { HostReceive, Device };

struct RecordOptions {
  fs::path out_dir;             // the dataset root (mav0/ and capture.json go here); must not exist or be empty
  TimeBase time_base = TimeBase::HostReceive;
  // What may wait while the disk stands still. Samples: 5 min at 200 Hz, about 10 MB. Bytes: image and scan data (one
  // sample always fits); IMU samples are not refused for what the pictures take.
  std::size_t queue_capacity = 65536;
  std::size_t max_queue_bytes = std::size_t{512} << 20;
  std::size_t encoder_threads = 0;  // image files encoded in parallel; 0: half the cores, 1 to 4
  // A full queue makes the device wait instead of dropping: only for sources that are not real time
  // (replay as fast as possible, simulation). A live device never waits; it drops and counts.
  bool wait_when_full = false;
  std::string software = "mscal";
  double flush_interval_s = 1.0;            // CSV flush and manifest rewrite: the most a crash loses
  std::uint64_t min_free_bytes = 1ull << 30;  // stop cleanly below this much free space on the output file system
  // Raw pixels written as PNG: -1 (default) OpenCV's own default path, the fastest measured (OpenCV 4.5: ~2.5x
  // faster than an explicit level 1, docs/evidence/recording_reliability.md); 0-9 an explicit zlib level.
  int png_compression = -1;
  // Free bytes on the output file system; empty: the file system is asked (std::filesystem::space). Tests replace it.
  std::function<std::uint64_t(const fs::path&)> free_space;
};

struct StreamCounts {
  std::size_t received = 0, written = 0, dropped_queue = 0, dropped_time = 0;  // dropped_time: not after the previous
  std::size_t write_errors = 0;    // file or rows could not be written
  std::size_t dropped_stopped = 0;  // arrived after the recording stopped (guard or error)
  std::optional<std::size_t> lost_transport;  // lost before reaching mscal, as the source counts; nullopt: not known
  // Images and scans: how many are missing in the device's own stamps, whoever lost them (data::StampGaps, KI-54); nullopt: they cannot tell.
  // Those of lost_transport are among them.
  std::optional<std::size_t> missing_by_stamps;
};

struct RecordSummary {
  fs::path out_dir;
  std::map<std::string, StreamCounts> streams;
  std::string state;        // complete | stopped | failed
  std::string stop_reason;  // why it stopped early (stopped), or the first write error (failed)
  Json device_report;       // Device::end_report(); null for a source that gives none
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
  void lost(const std::string& stream, std::size_t total) override;

  // The recording ends before it was meant to (the source ended by itself, the program closes): finish() then gives
  // state "stopped" with this reason instead of "complete". The first reason is kept; what is queued is still written.
  void ends_early(const std::string& reason);
  // Device::end_report() after the device stopped, for capture.json. Only for a device that gave one (also a null value) at create().
  void device_report(const std::optional<Json>& report);
  // True once the recording stopped admitting samples (free-space guard or a write error): stop the device.
  bool stopped() const;
  // Writes what is queued, then capture.json. Call after the device stopped. A recording that stopped on the
  // free-space guard returns its summary (state "stopped"); one that failed to write returns the error.
  Result<RecordSummary> finish();

 private:
  struct Impl;
  explicit Recorder(std::unique_ptr<Impl> impl);
  std::unique_ptr<Impl> impl_;
};

}  // namespace mscal::devices
