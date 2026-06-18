// ArtifactIndex — manifest of every file a calibration run produced.
//
// Written to <out>/artifacts.yaml at the end of every run. CLI + GUI use
// this manifest to find result/quality/diagnostics files without making
// assumptions about filenames.
//
// Two layers:
//   - named_artifacts: well-known logical names (result, quality,
//                      diagnostics) mapped to a relative file path.
//   - extra_artifacts: arbitrary other outputs (plots, CSVs, logs).

#pragma once

#include <map>
#include <string>
#include <vector>

namespace mscal {

struct ArtifactEntry {
  std::string name;             // logical name
  std::string path;             // relative to the artifact dir
  std::string mime{"text/plain"};
  std::string description;
};

struct ArtifactIndex {
  std::string                  schema{"mscal.artifacts.v1"};
  std::string                  calibration_type;  // e.g. "imu_allan", "camera_intrinsics"
  std::string                  run_id;
  std::string                  sensor_id;
  std::string                  out_dir;     // absolute or workspace-relative
  std::map<std::string, std::string> named; // e.g. "result" -> "result.yaml"
  std::vector<ArtifactEntry>   extras;
};

}  // namespace mscal
