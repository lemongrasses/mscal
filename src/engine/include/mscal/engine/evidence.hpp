#pragma once

// Result viewers (ADR-0006 §5): what a run's result is and how good it looks, per calibration kind.
// Computed in memory from the sealed run (result, diagnostics, artifacts) and its newest validation;
// nothing is written. Each kind has its own plots and quality hints (what to record differently);
// failed checks come with advice for that kind. Plain types: the GUI draws them.

#include <array>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "mscal/core/result.hpp"
#include "mscal/engine/sensor_pose.hpp"

namespace mscal::engine {

class Engine;
}  // namespace mscal::engine
namespace mscal::store {
class WorkspaceStore;
}
namespace mscal::engine {

struct PlotSeries {
  enum class Style { Line, Points, Bars };
  Style style = Style::Line;
  std::string name;
  std::vector<double> x, y;
  std::string color;  // "#rrggbb"; empty: palette
  bool dashed = false;
};

struct RefLine {
  bool vertical = false;
  double value = 0;
  std::string label;
};

struct Plot {
  std::string title, x_label, y_label;
  bool log_x = false, log_y = false;
  bool equal_aspect = false;  // same scale on both axes (residual scatter, image coordinates)
  bool y_down = false;        // image coordinates: y grows downwards
  std::vector<PlotSeries> series;
  std::vector<RefLine> lines;  // thresholds and markers
  bool has_frame = false;      // rectangle drawn and used as the plot range (e.g. the image)
  std::array<double, 4> frame{};  // x0, y0, x1, y1
  std::string caption;
};

struct EvidenceTable {
  std::string title;
  std::vector<std::string> columns;
  std::vector<std::vector<std::string>> rows;
};

struct QualityHint {
  enum class Level { Good, Info, Warning, Problem };
  Level level = Level::Info;
  std::string text;
};

// A camera view to inspect: detected corners and the corners reprojected with the result.
struct ViewOverlay {
  std::string name;        // image path relative to the dataset root
  std::string image_path;  // absolute
  bool holdout = false;    // not used by the solver (pose solved with the intrinsics fixed)
  double rms_px = 0;
  std::vector<std::array<double, 2>> detected, reprojected;
};

// A check that did not pass, with what to change for this calibration kind.
struct FailedCheck {
  std::string title;
  std::string check_class;  // mandatory | required | optional | advisory
  std::string status;       // failed | skipped | not_evaluated
  std::string value;        // measured, with unit ("" when not evaluated)
  std::string limit;        // e.g. "<= 1 px"
  std::string advice;       // what to change (kind-specific); the validator's reason for a skipped check or without advice
};

struct ResultEvidence {
  std::string run_id, kind, title, status, message;
  std::string validation_id, validation_outcome;  // newest validation (acceptance preferred)
  std::string validation_outcome_text;            // as every surface shows it (engine::outcome_text)
  std::string state;  // as every surface shows it (describe_run): "Adopted", "Validation failed", ...
  int phase = 0;      // engine::StepPhase of `state` (int: this header does not include workflow.hpp)
  std::vector<std::pair<std::string, std::string>> summary;  // label, value with unit
  // Why it did not pass: failed checks with advice; for a failed run the message, what the run recorded
  // (diagnostics) and a checklist for the kind.
  std::vector<FailedCheck> failed_checks;
  std::vector<std::string> run_failure;
  std::vector<QualityHint> hints;
  std::string caution;  // the algorithm's caution (e.g. accuracy not formally accepted)
  std::optional<SensorPose> pose;  // where the sensors are, of a kind that has an extrinsic
  std::vector<Plot> plots;
  std::vector<EvidenceTable> tables;
  std::vector<ViewOverlay> views;  // worst first
  std::vector<std::pair<std::string, std::string>> images;  // caption, absolute path of PNG artifacts
  std::vector<std::string> missing;  // evidence this run does not have (e.g. written by older versions)
};

// What to change when a check of this kind of calibration did not pass: `full` for the result view; `brief`, one plain
// sentence, for the simple page (the two calibrations it makes). Empty when there is nothing to advise.
struct CheckAdvice {
  std::string full, brief;
};
// What decides between two forms of a brief sentence.
struct AdviceFacts {
  bool too_short = false;    // the recording is shorter than its step asks for
  bool far_too_low = false;  // camera + IMU, correlation_peak: so low that it is not the same motion
};
CheckAdvice check_advice(const std::string& kind, const std::string& check_id, const AdviceFacts& facts = {});

Result<ResultEvidence> result_evidence(Engine& engine, const std::string& run_id);

// AprilGrid corners were up to half a pixel off before camera_intrinsics 1.3 (KI-18). Whole sentences where old and new corners meet:
// a camera calibration from the old ones used by a run with the new ones, or checked with a recording searched the new way. Worked
// out from the versions in the records each time; nothing is stored.
// Also, of a camera calibration, that the board seems bent when its validation found that (KI-23): that one is in the record.
// And of a camera + IMU result refined before camera_imu.accel_lever_arm 1.7.2 (refine = ceres), that the refinement had an error (KI-57).
std::vector<std::string> corner_notes(const store::WorkspaceStore& store, const model::Run& run, const model::Validation* validation);

// The same notes in the same order, each also in one short sentence: for beside a warning sign, where the whole one stands elsewhere.
// Of a bent board it has the numbers of the record, for the direction the whole sentence names.
struct ResultNote {
  std::string brief, full;  // full: as corner_notes() gives it
};
std::vector<ResultNote> result_notes(const store::WorkspaceStore& store, const model::Run& run, const model::Validation* validation);

// What a validation of a camera calibration found about the board's shape: the numbers and what they say, whatever they are (KI-23).
// Empty for validations before validator 1.5 and for other kinds.
std::string board_shape_text(const model::Validation* validation);

}  // namespace mscal::engine
