// ImuAdapterMetadata — format-neutral provenance for an IMU dataset.
//
// Adapters fill this when they hand a canonical ImuDataset back to the
// caller. The struct is intentionally permissive: anything an adapter
// wants to record about *how* the file was read goes here, while the
// canonical samples in ImuDataset describe *what* was read. Diagnostics
// consumers (the CLI, the GUI, the report writer) can describe a dataset's
// provenance without knowing anything about the underlying format.
//
// Public dependencies: standard library only.

#pragma once

#include <string>
#include <vector>

namespace mscal::adapters::common {

struct ImuAdapterMetadata {
  // Identifier of the concrete adapter that produced this load
  // (e.g. "csv", "rosbag1", "rosbag2", "binary_packet_log").
  std::string adapter_name;

  // Best human-readable name for the format the adapter actually parsed
  // (e.g. "csv", "rosbag1", "rosbag2"). For the CSV adapter this matches
  // adapter_name today but the two are separate so adapters that handle
  // a family of formats can disambiguate.
  std::string detected_format;

  // The user-supplied input path, recorded for diagnostics provenance.
  std::string input_path;

  // Textual representation of the timestamp unit the adapter inferred
  // (one of "s", "ms", "us", "ns"). Format-neutral so consumers don't
  // need to depend on the canonical TimeUnit enum.
  std::string timestamp_unit_inferred;

  // Warnings the adapter raised while loading the dataset. These bubble
  // up into diagnostics.yaml so the user sees them in one place.
  std::vector<std::string> warnings;

  // Reasons the adapter chose not to use certain rows / packets / frames.
  // Today the CSV adapter has no such mechanism, but the field is part of
  // the contract so future adapters (e.g. ROS bag selectors) can be added
  // without changing the metadata shape.
  std::vector<std::string> rejection_reasons;
};

}  // namespace mscal::adapters::common
