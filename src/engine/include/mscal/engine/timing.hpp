#pragma once

// Time quality of an imported dataset (docs/timing.md, owner principle 2026-11-04): mscal keeps the
// timestamps as recorded and checks them; it never assumes two streams are synchronised. Per stream:
// count, rate, interval jitter, timestamps that do not increase, gaps; the dataset's clock domains; for a
// converted rosbag2 recording the converter's stamp report (stamp minus receive time per stream, drift,
// warnings); for an mscal recording on host receive time each device clock against it (device_stamps.csv).
// Findings are plain sentences, thresholds from the existing checks. Reads the files.

#include <cstdint>
#include <string>
#include <vector>

#include "mscal/core/result.hpp"
#include "mscal/model/records.hpp"

namespace mscal::engine {

class Engine;

struct StreamTiming {
  std::string stream;
  std::string kind;  // images | imu | lidar
  std::size_t count = 0;
  bool stamped = false;  // every sample has a timestamp
  std::int64_t first_ns = 0, last_ns = 0;
  double duration_s = 0, rate_hz = 0;
  double interval_jitter = 0;  // max |dt - mean dt| / mean dt
  double largest_interval_s = 0;
  std::size_t non_increasing = 0, gaps = 0;  // gaps: intervals over 3 mean intervals
  // IMU streams (KI-11, data::ImuColumns): rows without a usable sample, samples missing (these included) and
  // their share, the interval the sensor sampled at, gaps the solvers leave out, and all of it in words.
  std::size_t unusable_rows = 0, missing_samples = 0, long_gaps = 0;
  double missing_ratio = 0, nominal_interval_s = 0;
  std::string loss_note;  // "" when nothing was lost
};

struct TimingReport {
  std::string dataset_id, dataset_name;
  std::vector<StreamTiming> streams;
  model::Json time_base;                  // the reader's (e.g. capture.json clock domains)
  model::Json converter = nullptr;        // sequence.json stamp report and warnings, if any
  // A recording made by mscal on host receive time: each stream's device clock against that time base, from
  // device_stamps.csv (least squares after one 5-MAD outlier pass): drift_ppm, device stamp at the first sample,
  // residual std / max (receive-time scatter: transport latency jitter plus device stamp noise).
  model::Json device_clocks = nullptr;
  std::vector<std::string> findings;      // what to look at; empty when nothing stands out
};

Result<TimingReport> dataset_timing(Engine& engine, const std::string& dataset_id);
model::Json to_json(const TimingReport& r);

}  // namespace mscal::engine
