#pragma once

// Camera calibrations of step 1 that were never computed: their numbers are made up, the records are written by the store itself.

#include <filesystem>
#include <stdexcept>
#include <string>

#include "mscal/core/ids.hpp"
#include "mscal/engine/engine.hpp"

namespace mscal::testing {

struct MadeUpLens {
  double fx = 2410, fy = 2410;
  int width = 1920, height = 1200;
  std::string model = "pinhole-radtan";
  std::string recording = "a";                 // which recording it comes from; "" : the record does not say
  std::string finished_at = "2026-12-30T04:05:06.000Z";
  int rows = 9;                                // of the board that was set
  model::Outcome outcome = model::Outcome::Passed;
  bool adopt = false;
};

inline model::Json lens_result(const MadeUpLens& l) {
  return {{"model", l.model}, {"width", l.width}, {"height", l.height}, {"intrinsics", {{"fx", l.fx}, {"fy", l.fy}, {"cx", l.width / 2.0}, {"cy", l.height / 2.0}}},
          {"distortion", {{"model", "radtan"}, {"coefficients", {-0.1, 0.05, 0, 0}}, {"order", {"k1", "k2", "p1", "p2"}}}}};
}

struct Stored {
  model::Run run;
  model::Validation validation;
};

template <typename T>
T stored(Result<T> r) {
  if (!r.ok()) throw std::runtime_error(r.error().to_string());
  return std::move(r).value();
}

inline Stored store_lens(engine::Engine& e, const std::string& camera, const MadeUpLens& l) {
  Stored s;
  auto& r = s.run;
  r.id = new_id("run"), r.kind = "camera_intrinsics", r.algorithm_id = "camera_intrinsics.opencv", r.sensors = {camera}, r.status = model::RunStatus::Succeeded;
  r.result = lens_result(l), r.finished_at = l.finished_at;
  r.settings = {{"target", {{"type", "checkerboard"}, {"rows", l.rows}, {"cols", 8}, {"square_size_m", 0.03}}}};
  if (!l.recording.empty()) r.datasets = {{new_id("ds"), "content of " + l.recording}};  // imported again it has another id
  if (const auto b = e.store().begin_run(r); !b.ok()) throw std::runtime_error(b.error().to_string());
  s.run = stored(e.store().seal_run(r));
  s.validation.mode = model::ValidationMode::Acceptance, s.validation.outcome = l.outcome, s.validation.run_id = s.run.id;
  s.validation = stored(e.store().add_validation(s.validation));
  if (l.adopt) {
    model::AdoptionEvent ev;
    ev.type = "adopt", ev.slot_key = model::slot_key(s.run.kind, s.run.sensors), ev.run_id = s.run.id, ev.validation_id = s.validation.id;
    stored(e.store().append_event(ev));
  }
  return s;
}

}  // namespace mscal::testing
