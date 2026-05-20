// QualityReport — schema-versioned summary of calibration quality.
//
// Each metric is a (key, value) pair so we can add metrics without breaking
// older readers. Warnings and rejections are explicit lists so the GUI can
// render them as-is.

#pragma once

#include <map>
#include <string>
#include <vector>

namespace mscal {

enum class QualityStatus {
  Unknown,
  Passed,
  PassedWithWarnings,
  Failed,
};

struct QualityRejection {
  std::string code;
  std::string reason;
};

struct QualityReport {
  std::string                            schema{"mscal.quality_report.v1"};
  QualityStatus                          status{QualityStatus::Unknown};
  std::string                            profile;            // e.g. "relaxed_sample_validation"
  std::map<std::string, double>          metrics;
  std::vector<std::string>               warnings;
  std::vector<QualityRejection>          rejections;
  std::map<std::string, std::string>     target_detection;   // free-form k/v from the detector
};

constexpr const char* quality_status_name(QualityStatus s) noexcept {
  switch (s) {
    case QualityStatus::Unknown:            return "unknown";
    case QualityStatus::Passed:             return "passed";
    case QualityStatus::PassedWithWarnings: return "passed_with_warnings";
    case QualityStatus::Failed:             return "failed";
  }
  return "unknown";
}

}  // namespace mscal
