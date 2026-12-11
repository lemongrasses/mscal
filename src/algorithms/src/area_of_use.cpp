#include "area_of_use.hpp"

#include <cstdio>

namespace mscal::algorithms::area {

AreaOfUse area_of_use(const model::InputBinding& in, double cx, double cy, double declared_px) {
  AreaOfUse a;
  a.cx = cx, a.cy = cy;
  const Json& v = in.area_of_use;
  const double validated = v.is_object() ? v.value("radius_px", 0.0) : 0.0;
  if (validated > 0) {
    a.source = "validated";
    a.radius_px = validated;
    if (v.contains("principal_point") && v["principal_point"].is_array() && v["principal_point"].size() == 2) {
      a.cx = v["principal_point"][0].get<double>(), a.cy = v["principal_point"][1].get<double>();
    }
  }
  if (declared_px > 0) {
    if (validated <= 0) a.source = "declared", a.radius_px = declared_px;
    else if (declared_px < validated) a.source = "validated, narrowed by the task", a.radius_px = declared_px;
  }
  return a;
}

std::string area_note(const Json& d) {
  if (!d.contains(kAreaKey)) return "";
  const Json& a = d[kAreaKey];
  const auto without = a.value("views_posed_without_area", 0), with = a.value("views_posed", 0);
  if (a.value("source", std::string("none")) == "none" || without <= with) return "";
  char b[200];
  std::snprintf(b, sizeof(b), " (the intrinsics' area of use, r <= %.0f px, left out %d of %d posed %s)",
                a.value("radius_px", 0.0), without - with, without, a.value("unit", std::string("views")).c_str());
  return b;
}

std::vector<CheckSpec> area_check_specs() {
  return {
      {"intrinsics_area_of_use", "Corners used lie within the validated area of use of the intrinsics", model::CheckClass::Required,
       Json(), "<=", "px", false, true},
      {"area_views_retained", "Posed views kept within the intrinsics' area of use / posed views without it",
       model::CheckClass::Advisory, 0.8, ">=", "fraction", true, true},
  };
}

SettingSpec area_setting_spec() {
  return {"intrinsics_area_px", "number", 0.0, {}, true,
          "Declared area of use of the intrinsics [px from the principal point]: corners farther out are left out. 0 = "
          "the validated area of the Active intrinsics only. A declared area is never a validated one: with external "
          "intrinsics the validation stays Inconclusive"};
}

void push_area_checks(const AlgorithmInfo& info, const model::Run& run, const Json& thr,
                      const std::function<bool(const CheckSpec&)>& enabled, std::vector<model::CheckResult>& out) {
  const CheckSpec area = *find_check(info, "intrinsics_area_of_use");
  const CheckSpec kept = *find_check(info, "area_views_retained");
  const Json& d = run.diagnostics;
  if (!d.contains(kAreaKey)) {
    const std::string why = "the run predates the intrinsics' area of use (" + run.algorithm_id + " " + run.algorithm_version +
                            "): its corners are not known to lie within a validated area; run the task again";
    out.push_back(skipped_check(area, why, enabled(area)));
    out.push_back(skipped_check(kept, why, enabled(kept)));
    return;
  }
  const Json& a = d[kAreaKey];
  const std::string source = a.value("source", std::string("none"));
  const double radius = a.value("radius_px", 0.0), used = a.value("max_corner_radius_used_px", 0.0);
  const auto corners_used = a.value("corners_used", 0), corners_excluded = a.value("corners_excluded", 0);
  model::CheckResult r;
  r.id = area.id;
  r.title = area.title;
  r.check_class = area.check_class;
  r.enabled = enabled(area);
  r.comparator = area.comparator;
  r.unit = area.unit;
  r.value = used;
  char b[520];
  if (source == "validated" || source == "validated, narrowed by the task") {
    r.threshold = radius;
    const bool ok = used <= radius + 1e-6;
    r.status = ok ? model::CheckStatus::Passed : model::CheckStatus::Failed;
    std::snprintf(b, sizeof(b), "%d corners used, out to %.0f px from the principal point; area of use r <= %.0f px (%s)%s; %d corners "
                  "beyond it left out",
                  corners_used, used, radius, source.c_str(), ok ? "" : ": corners beyond it were used", corners_excluded);
  } else if (source == "declared") {
    r.threshold = radius;
    r.status = model::CheckStatus::Skipped;
    std::snprintf(b, sizeof(b), "the area r <= %.0f px is declared by the task, not validated by mscal (external intrinsics, or "
                  "intrinsics validated before validator 1.2): the %d corners used are not within a validated area of use. "
                  "Calibrate, validate and adopt the intrinsics with mscal for a formal result", radius, corners_used);
  } else {
    r.status = model::CheckStatus::Skipped;
    std::snprintf(b, sizeof(b), "the intrinsics carry no validated area of use (external intrinsics, or validated before validator 1.2): "
                  "%d corners out to %.0f px were used where the distortion is not known to be validated. Calibrate, "
                  "validate and adopt the intrinsics with mscal for a formal result", corners_used, used);
  }
  r.reason = b;
  out.push_back(r);
  const auto without = a.value("views_posed_without_area", 0);
  if (without <= 0) out.push_back(skipped_check(kept, "no posed " + a.value("unit", std::string("views")), enabled(kept)));
  else out.push_back(numeric_check(kept, thr, static_cast<double>(a.value("views_posed", 0)) / without, enabled(kept)));
}

}  // namespace mscal::algorithms::area
