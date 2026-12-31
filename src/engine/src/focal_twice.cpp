#include "mscal/engine/focal_twice.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace mscal::engine {
namespace {

std::string px(double v) {
  char b[48];
  std::snprintf(b, sizeof b, "%.1f px", v);
  return b;
}

struct Lens {
  std::string model;
  int width = 0, height = 0;
  double fx = 0, fy = 0;
};

// Also of a lens model that this program does not have: that it is another one can still be said.
std::optional<Lens> lens_of(const Json& r) {
  try {
    Lens l{r.at("model").get<std::string>(), r.at("width").get<int>(), r.at("height").get<int>(), r.at("intrinsics").at("fx").get<double>(),
           r.at("intrinsics").at("fy").get<double>()};
    if (l.fx > 0 && l.fy > 0 && std::isfinite(l.fx) && std::isfinite(l.fy) && l.width > 0 && l.height > 0) return l;
  } catch (const std::exception&) {
  }
  return {};
}

Json board_of(const model::Run& r) {
  if (r.selection.is_object() && r.selection.contains("resolved_target")) return r.selection["resolved_target"];
  return r.settings.is_object() ? r.settings.value("target", Json()) : Json();
}

// Without a dataset it is not known which recording a result comes from.
bool other_recording(const model::Run& a, const model::Run& b) {
  if (a.datasets.empty() || b.datasets.empty()) return false;
  return std::none_of(a.datasets.begin(), a.datasets.end(), [&](const auto& x) {
    return std::any_of(b.datasets.begin(), b.datasets.end(),
                       [&](const auto& y) { return x.dataset_id == y.dataset_id || (!x.fingerprint.empty() && x.fingerprint == y.fingerprint); });
  });
}

}  // namespace

std::optional<FocalTwice> focal_twice(const Json& result, const Json& other, bool other_board) {
  const auto a = lens_of(result), b = lens_of(other);
  if (!a || !b) return {};
  FocalTwice f;
  f.other_board = other_board;
  const auto size = [](const Lens& l) { return std::to_string(l.width) + " × " + std::to_string(l.height); };
  if (a->width != b->width || a->height != b->height) {
    f.state = FocalTwice::State::OtherSize;
    f.title = "Focal length: cannot be compared";
    f.advice = "The pictures are " + size(*a) + " here and were " + size(*b) + " then.";
    return f;
  }
  if (a->model != b->model) {
    f.state = FocalTwice::State::OtherModel;
    f.title = "Focal length: cannot be compared";
    f.advice = "The lens model is " + a->model + " here and was " + b->model + " then.";
    return f;
  }
  const bool x = std::abs(a->fx - b->fx) >= std::abs(a->fy - b->fy);
  f.this_px = x ? a->fx : a->fy, f.other_px = x ? b->fx : b->fy;
  f.apart_px = std::abs(f.this_px - f.other_px), f.limit_px = kFocalApart * (f.this_px + f.other_px) / 2;
  f.state = f.apart_px > f.limit_px ? FocalTwice::State::Far : FocalTwice::State::Near;
  f.title = "Focal length: " + px(f.apart_px) + " apart";
  if (f.state == FocalTwice::State::Near) f.advice = "No proof that it is right: two recordings can share a fault.";
  else if (other_board) f.advice = "More than " + px(f.limit_px) + ", but the boards differ too. Record step 1 again with the same board and compare.";
  else f.advice = "More than " + px(f.limit_px) + ": at least one of the two is off. Record step 1 again.";
  f.details.push_back("Focal length here: fx " + px(a->fx) + ", fy " + px(a->fy) + "; in the other recording: fx " + px(b->fx) + ", fy " + px(b->fy) +
                      ". Shown is the one that differs more.");
  if (other_board) f.details.push_back("The two were recorded with different boards. On the rig two boards differed by 15 to 25 px, which is not explained (KI-63).");
  f.details.push_back("The limit is 0.4 % of the focal length, " + px(f.limit_px) + " here. Calculated, not measured: a focal length 0.4 % off puts the camera " +
                      "about 1 cm off in step 2, from 2.5 m. It is advice: it does not decide whether this result passed.");
  return f;
}

std::optional<FocalTwice> focal_twice(Engine& engine, const model::Run& run, const model::Validation& validation) {
  if (run.kind != "camera_intrinsics" || run.sensors.empty() || validation.outcome != model::Outcome::Passed) return {};
  auto runs = engine.store().runs();
  runs.erase(std::remove_if(runs.begin(), runs.end(), [&](const model::Run& r) {
    return r.id == run.id || r.kind != run.kind || r.sensors != run.sensors || r.status != model::RunStatus::Succeeded || !other_recording(run, r);
  }), runs.end());
  if (runs.empty()) return {};
  std::stable_sort(runs.begin(), runs.end(), [](const auto& a, const auto& b) { return a.finished_at > b.finished_at; });  // newest first
  const auto validations = engine.store().validations();
  for (const auto& r : runs) {
    const auto* v = judgement_of(validations, r);
    if (!v || v->outcome != model::Outcome::Passed) continue;
    auto f = focal_twice(run.result, r.result, board_of(run) != board_of(r));
    if (!f) continue;
    f->other_run_id = r.id, f->other_finished_at = r.finished_at;
    f->details.insert(f->details.begin(), "Compared with " + r.id + ", calculated " + (r.finished_at.empty() ? "at a time not stored" : r.finished_at) +
                                              ": the newest other result of this camera that passed and comes from another recording.");
    return f;
  }
  return {};
}

}  // namespace mscal::engine
