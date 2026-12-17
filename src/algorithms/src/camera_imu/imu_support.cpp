#include "imu_support.hpp"

#include <cstdio>

namespace mscal::algorithms::camera_imu {

Status check_imu(const data::ImuColumns& imu, const std::string& with) {
  if (imu.origin_ns == 0) return make_error("run.input", "IMU stream has no absolute timestamps; cannot align it with " + with);
  if (imu.count < 100 || imu.non_increasing > 0) return make_error("run.input", "IMU stream too short or timestamps not increasing");
  if (imu.nominal_dt_s > data::kImuGapS) {
    char b[160];
    std::snprintf(b, sizeof(b), "the IMU samples are %.0f ms apart; the motion between them is measured only up to %.0f ms",
                  imu.nominal_dt_s * 1e3, data::kImuGapS * 1e3);
    return make_error("run.input", b);
  }
  return ok_status();
}

std::string loss_suffix(const data::ImuColumns& imu) {
  const std::string n = imu.loss_note();
  return n.empty() ? n : "; caution: " + n;
}

bool PairSupport::add(const GyroSeries& gyro, double a, double b) {
  if (!gyro.spans(a, b)) return false;
  ++pairs;
  if (gyro.covers(a, b)) return true;
  ++with_gap;
  return false;
}

Json imu_support(const data::ImuColumns& imu, const std::vector<CameraRate>& pairs, const GyroSeries& gyro, double shift) {
  PairSupport n;
  for (const auto& c : pairs) n.add(gyro, c.t0 + shift, c.t1 + shift);
  return {{"samples", imu.count},
          {"unusable_rows", imu.unusable_rows},
          {"missing_samples", imu.missing_samples},
          {"missing_ratio", imu.missing_ratio()},
          {"nominal_interval_s", imu.nominal_dt_s},
          {"longest_interval_s", imu.dt_max_s},
          {"gaps", imu.long_gaps},
          {"gap_limit_s", data::kImuGapS},
          {"pairs", n.pairs},
          {"pairs_with_gap", n.with_gap}};
}

Status enough_pairs(const Json& s, const std::string& what) {
  const int pairs = s.value("pairs", 0), gap = s.value("pairs_with_gap", 0);
  if (pairs - gap >= 50) return ok_status();
  return make_error("run.input", "the IMU measured only " + std::to_string(pairs - gap) + " " + what + " without a gap (need >= 50)");
}

CheckSpec imu_support_spec() {
  return {"imu_support", "Share of the motion the IMU measured without a gap", model::CheckClass::Required, 0.5, ">=", "fraction", true, true};
}

void push_imu_support(const AlgorithmInfo& info, const model::Run& run, const Json& thr,
                      const std::function<bool(const CheckSpec&)>& enabled, std::vector<model::CheckResult>& out) {
  const CheckSpec spec = *find_check(info, "imu_support");
  if (!run.diagnostics.contains(kImuSupportKey)) {
    out.push_back(skipped_check(spec, "the run predates this check (" + run.algorithm_id + " " + run.algorithm_version +
                                          "): whether it interpolated the motion across IMU gaps is not known; run the task again",
                                enabled(spec)));
    return;
  }
  const Json& s = run.diagnostics[kImuSupportKey];
  const PairSupport n{s.value("pairs", std::size_t{0}), s.value("pairs_with_gap", std::size_t{0})};
  auto r = numeric_check(spec, thr, n.share(), enabled(spec));
  if (n.with_gap > 0) {
    char b[260];
    std::snprintf(b, sizeof(b), "%zu of %zu frame or scan pairs left out: %d IMU gaps over %.0f ms, the longest %.2f s", n.with_gap, n.pairs,
                  s.value("gaps", 0), s.value("gap_limit_s", data::kImuGapS) * 1e3, s.value("longest_interval_s", 0.0));
    r.reason = b;
  }
  out.push_back(r);
}

CheckSpec lever_arm_support_spec() {
  return {"lever_arm_support", "Share of the lever arm's windows the IMU measured without a gap", model::CheckClass::Advisory, 0.5, ">=", "fraction", true, true};
}

void push_lever_arm_support(const AlgorithmInfo& info, const model::Run& run, const Json& thr,
                            const std::function<bool(const CheckSpec&)>& enabled, std::vector<model::CheckResult>& out) {
  const CheckSpec spec = *find_check(info, "lever_arm_support");
  const Json accel = run.diagnostics.value("accel", Json::object());
  const std::size_t kept = accel.value("triples", std::size_t{0}), lost = accel.value("triples_with_gap", std::size_t{0});
  if (!accel.contains("triples_with_gap") || kept + lost == 0) {
    out.push_back(skipped_check(spec, "the run did not record which windows had an IMU gap", enabled(spec)));
    return;
  }
  auto r = numeric_check(spec, thr, static_cast<double>(kept) / static_cast<double>(kept + lost), enabled(spec));
  if (lost > 0) {
    r.reason = "the lever arm used " + std::to_string(kept) + " of " + std::to_string(kept + lost) +
               " windows of about 1 s; the others had an IMU gap within. With few left, the lever arm can be off without another check failing";
  }
  out.push_back(r);
}

}  // namespace mscal::algorithms::camera_imu
