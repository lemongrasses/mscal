// IMU noise (Allan variance) algorithm and validator.

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <fstream>
#include <mutex>
#include <sstream>
#include <thread>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "allan.hpp"
#include "imu_noise.hpp"
#include "mscal/core/fs.hpp"
#include "mscal/data/dataset_reader.hpp"

namespace mscal::algorithms::imu_noise {
namespace {

using model::CheckClass;
constexpr const char* kAxisNames[6] = {"gyro_x", "gyro_y", "gyro_z", "accel_x", "accel_y", "accel_z"};

struct Settings {
  std::string stream;
  double start_s = 0, end_s = 0;
  std::size_t max_num_m = 100;
  FitLimits limits;
  bool split_check = true;
};

Result<Settings> parse(const Json& j) {
  Settings s;
  try {
    s.stream = j.value("stream", std::string());
    s.start_s = j.value("start_s", 0.0);
    s.end_s = j.value("end_s", 0.0);
    s.max_num_m = j.value("max_num_m", std::size_t{100});
    s.limits.rw_tau_max_s = j.value("rw_tau_max_s", 1e2);
    s.limits.rrw_tau_min_s = j.value("rrw_tau_min_s", 1e1);
    s.limits.bias_tau_min_s = j.value("bias_tau_min_s", 1e0);
    s.limits.bias_tau_max_s = j.value("bias_tau_max_s", 1e3);
    s.limits.matlab_bias_upper_only = j.value("matlab_bias_upper_only", true);
    s.split_check = j.value("split_check", true);
  } catch (const std::exception& e) {
    return make_error("settings.invalid", e.what());
  }
  if (s.max_num_m < 10) return make_error("settings.invalid", "max_num_m must be >= 10");
  if (s.end_s > 0 && s.end_s <= s.start_s) return make_error("settings.invalid", "end_s must be after start_s");
  return s;
}

Json num(double v) { return std::isfinite(v) ? Json(v) : Json(); }

// ---------------------------------------------------------------- plot

void draw_plot(const fs::path& path, const std::vector<AllanCurve>& curves, const std::vector<NoiseFit>& fits) {
  constexpr int W = 900, H = 420, L = 80, R = 20, T = 30, B = 50;
  cv::Mat img(2 * H, W, CV_8UC3, cv::Scalar(255, 255, 255));
  const cv::Scalar colors[3] = {{40, 40, 220}, {40, 160, 40}, {200, 90, 30}};  // BGR: x red, y green, z blue
  for (int panel = 0; panel < 2; ++panel) {
    const int y0 = panel * H;
    double tmin = 1e300, tmax = -1e300, amin = 1e300, amax = -1e300;
    for (int a = 0; a < 3; ++a) {
      const auto& c = curves[static_cast<std::size_t>(panel * 3 + a)];
      for (std::size_t i = 0; i < c.tau_s.size(); ++i) {
        if (!(c.adev[i] > 0)) continue;
        tmin = std::min(tmin, c.tau_s[i]);
        tmax = std::max(tmax, c.tau_s[i]);
        amin = std::min(amin, c.adev[i]);
        amax = std::max(amax, c.adev[i]);
      }
    }
    if (!(tmax > tmin) || !(amax > amin)) continue;
    const double lx0 = std::floor(std::log10(tmin)), lx1 = std::ceil(std::log10(tmax));
    const double ly0 = std::floor(std::log10(amin)), ly1 = std::ceil(std::log10(amax));
    auto px = [&](double t, double a) {
      return cv::Point(L + static_cast<int>((std::log10(t) - lx0) / (lx1 - lx0) * (W - L - R)),
                       y0 + T + static_cast<int>((ly1 - std::log10(a)) / (ly1 - ly0) * (H - T - B)));
    };
    for (double d = lx0; d <= lx1; ++d) {
      const int x = px(std::pow(10, d), std::pow(10, ly0)).x;
      cv::line(img, {x, y0 + T}, {x, y0 + H - B}, {225, 225, 225});
      cv::putText(img, "1e" + std::to_string(static_cast<int>(d)), {x - 12, y0 + H - B + 18}, cv::FONT_HERSHEY_SIMPLEX, 0.4, {60, 60, 60});
    }
    for (double d = ly0; d <= ly1; ++d) {
      const int y = px(std::pow(10, lx0), std::pow(10, d)).y;
      cv::line(img, {L, y}, {W - R, y}, {225, 225, 225});
      cv::putText(img, "1e" + std::to_string(static_cast<int>(d)), {8, y + 4}, cv::FONT_HERSHEY_SIMPLEX, 0.4, {60, 60, 60});
    }
    for (int a = 0; a < 3; ++a) {
      const auto& c = curves[static_cast<std::size_t>(panel * 3 + a)];
      const auto& f = fits[static_cast<std::size_t>(panel * 3 + a)];
      cv::Point prev(-1, -1);
      for (std::size_t i = 0; i < c.tau_s.size(); ++i) {
        if (!(c.adev[i] > 0)) continue;
        const cv::Point p = px(c.tau_s[i], c.adev[i]);
        if (prev.x >= 0) cv::line(img, prev, p, colors[a], 2, cv::LINE_AA);
        prev = p;
      }
      // Fitted asymptotes (thin): N/sqrt(tau), K*sqrt(tau/3), B*scfB.
      auto line_fn = [&](auto fn) {
        cv::Point q(-1, -1);
        for (double lt = lx0; lt <= lx1; lt += 0.05) {
          const double t = std::pow(10, lt), v = fn(t);
          if (!(v > std::pow(10, ly0)) || v > std::pow(10, ly1)) { q = {-1, -1}; continue; }
          const cv::Point p = px(t, v);
          if (q.x >= 0) cv::line(img, q, p, colors[a] * 0.6 + cv::Scalar(100, 100, 100), 1, cv::LINE_AA);
          q = p;
        }
      };
      if (f.n_ok) line_fn([&](double t) { return f.n / std::sqrt(t); });
      if (f.k_ok) line_fn([&](double t) { return f.k * std::sqrt(t / 3.0); });
      if (f.b_ok) line_fn([&](double) { return f.b * std::sqrt(2.0 * std::log(2.0) / M_PI); });
    }
    cv::rectangle(img, {L, y0 + T}, {W - R, y0 + H - B}, {120, 120, 120});
    cv::putText(img, panel == 0 ? "gyro Allan deviation [rad/s] vs tau [s]   (x red, y green, z blue; thin: fits)"
                                : "accel Allan deviation [m/s^2] vs tau [s]",
                {L, y0 + 20}, cv::FONT_HERSHEY_SIMPLEX, 0.5, {0, 0, 0}, 1, cv::LINE_AA);
  }
  cv::imwrite(path.string(), img);
}

// ---------------------------------------------------------------- algorithm

class AllanAlgorithm final : public Algorithm {
 public:
  AllanAlgorithm() : info_(make_info()) {}
  const AlgorithmInfo& info() const override { return info_; }
  Status check_settings(const Json& j) const override {
    auto s = parse(j);
    if (!s.ok()) return s.error();
    return ok_status();
  }

  RunOutput run(const RunContext& ctx) override {
    RunOutput out;
    const auto t_begin = std::chrono::steady_clock::now();
    auto sr = parse(ctx.run.settings);
    if (!sr.ok()) return fail(out, sr.error().to_string());
    const Settings s = sr.value();
    if (ctx.datasets.empty()) return fail(out, "the task has no dataset");
    const auto& ds = ctx.datasets.front();
    auto reader = data::open_reader(ds.record.reader, ds.path);
    if (!reader.ok()) return fail(out, reader.error().to_string());
    std::string stream = s.stream;
    for (const auto& b : ds.record.streams) {
      if (stream.empty() && b.kind == "imu" && !ctx.run.sensors.empty() && b.sensor_id == ctx.run.sensors.front()) stream = b.stream;
    }
    for (const auto& si : reader.value()->streams()) {
      if (stream.empty() && si.kind == "imu") stream = si.name;
    }
    if (stream.empty()) return fail(out, "dataset has no IMU stream");

    std::vector<AllanCurve> curves(6);
    std::vector<NoiseFit> fits(6);
    std::vector<std::array<double, 2>> half_n(6, {std::nan(""), std::nan("")}), half_k(6, {std::nan(""), std::nan("")});
    std::array<double, 6> means{};
    Json stats;
    std::string lost;  // said in the run's message: fewer samples at a wrong rate scale every density
    std::atomic<int> done{0};
    for (int batch = 0; batch < 2; ++batch) {  // 3 axes in memory at a time
      ctx.progress({"read", std::string("reading ") + (batch ? "accelerometer" : "gyroscope") + " samples", -1});
      auto cols = reader.value()->read_imu(stream, {batch * 3, batch * 3 + 1, batch * 3 + 2}, s.start_s, s.end_s);
      if (!cols.ok()) return fail(out, cols.error().to_string());
      auto& c = cols.value();
      if (batch == 0) {
        if (c.count < 1000) return fail(out, "only " + std::to_string(c.count) + " IMU samples in the selected range");
        if (c.non_increasing > 0) {
          return fail(out, std::to_string(c.non_increasing) + " timestamps do not increase; Allan variance needs a uniform time base");
        }
        stats = {{"samples", c.count}, {"duration_s", c.t_last_s - c.t_first_s}, {"dt_mean_s", c.dt_mean_s},
                 {"sample_rate_hz", 1.0 / c.dt_mean_s}, {"dt_max_dev_ratio", c.dt_max_dev_ratio},
                 {"t_first_s", c.t_first_s}, {"t_last_s", c.t_last_s}};
        for (auto it = c.extra.begin(); it != c.extra.end(); ++it) stats[it.key()] = it.value();
        if (c.missing_samples) {  // the rate and every density assume that none is
          stats["unusable_rows"] = c.unusable_rows;
          stats["missing_samples"] = c.missing_samples;
          stats["missing_ratio"] = c.missing_ratio();
          stats["nominal_dt_s"] = c.nominal_dt_s;
          stats["dt_max_s"] = c.dt_max_s;
        }
        lost = c.loss_note();
      }
      const double t0 = c.dt_mean_s;  // MATLAB: fs = 1/mean(diff(t))
      const auto ms = cluster_sizes(c.count, s.max_num_m);
      std::vector<std::thread> pool;
      for (int k = 0; k < 3; ++k) {
        pool.emplace_back([&, k] {
          const int axis = batch * 3 + k;
          auto& col = c.columns[static_cast<std::size_t>(k)];
          double sum = 0;
          for (double v : col) sum += v;
          means[static_cast<std::size_t>(axis)] = sum / static_cast<double>(col.size());
          if (s.split_check) {  // independent halves: N (split_consistency) and K (random-walk stability)
            const std::size_t h = col.size() / 2;
            for (int part = 0; part < 2; ++part) {
              std::vector<double> half(col.begin() + static_cast<std::ptrdiff_t>(part * h),
                                       col.begin() + static_cast<std::ptrdiff_t>((part + 1) * h));
              const auto hc = allan_deviation(std::move(half), t0, cluster_sizes(h, s.max_num_m), [&] { return ctx.cancel.requested(); });
              const auto hf = fit_noise(hc, s.max_num_m, s.limits);
              half_n[static_cast<std::size_t>(axis)][static_cast<std::size_t>(part)] = hf.n_ok ? hf.n : std::nan("");
              half_k[static_cast<std::size_t>(axis)][static_cast<std::size_t>(part)] = hf.k_ok ? hf.k : std::nan("");
            }
          }
          curves[static_cast<std::size_t>(axis)] = allan_deviation(std::move(col), t0, ms, [&] { return ctx.cancel.requested(); });
          fits[static_cast<std::size_t>(axis)] = fit_noise(curves[static_cast<std::size_t>(axis)], s.max_num_m, s.limits);
          ++done;
        });
      }
      while (done.load() < (batch + 1) * 3) {
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        ctx.progress({"allan", "Allan deviation: " + std::to_string(done.load()) + "/6 axes", done.load() / 6.0});
      }
      for (auto& t : pool) t.join();
      if (ctx.cancel.requested()) return cancelled(out, "cancelled during Allan computation");
    }

    // ---- result
    Json gyro = Json::object(), accel = Json::object();
    double max_n[2] = {0, 0}, max_k[2] = {0, 0};
    for (int a = 0; a < 6; ++a) {
      const auto& f = fits[static_cast<std::size_t>(a)];
      const bool is_gyro = a < 3;
      Json ax = {{"N", num(f.n)}, {"K", num(f.k)}, {"B", num(f.b)}, {"tau_B_s", num(f.tau_b_s)}};
      if (is_gyro) {
        ax["converted"] = {{"N_deg_per_sqrt_h", num(gyro_n_to_deg_per_sqrt_h(f.n))},
                           {"K_deg_per_h_per_sqrt_h", num(gyro_k_to_deg_per_h_per_sqrt_h(f.k))},
                           {"B_deg_per_h", num(gyro_b_to_deg_per_h(f.b))}};
      } else {
        ax["converted"] = {{"N_m_per_s_per_sqrt_h", num(accel_n_to_m_per_s_per_sqrt_h(f.n))},
                           {"K_m_per_s2_per_sqrt_h", num(accel_k_to_m_per_s2_per_sqrt_h(f.k))},
                           {"B_micro_g", num(accel_b_to_micro_g(f.b))}};
      }
      (is_gyro ? gyro : accel)[std::string(1, "xyz"[a % 3])] = ax;
      if (f.n_ok) max_n[is_gyro ? 0 : 1] = std::max(max_n[is_gyro ? 0 : 1], f.n);
      if (f.k_ok) max_k[is_gyro ? 0 : 1] = std::max(max_k[is_gyro ? 0 : 1], f.k);
    }
    out.result = {
        {"model", "allan_white_rrw_bias"},
        {"gyro", {{"axes", gyro}, {"units", {{"N", "rad/s/sqrt(Hz)"}, {"K", "rad/s^2/sqrt(Hz)"}, {"B", "rad/s"}}}}},
        {"accel", {{"axes", accel}, {"units", {{"N", "m/s^2/sqrt(Hz)"}, {"K", "m/s^3/sqrt(Hz)"}, {"B", "m/s^2"}}}}},
        {"kalibr", {{"gyroscope_noise_density", max_n[0]}, {"gyroscope_random_walk", max_k[0]},
                    {"accelerometer_noise_density", max_n[1]}, {"accelerometer_random_walk", max_k[1]},
                    {"note", "maximum over axes, no inflation applied"}}},
        {"data", stats}};
    Json split = Json::object();
    double worst_split = 0;
    for (int a = 0; a < 6; ++a) {
      const auto& h = half_n[static_cast<std::size_t>(a)];
      split[kAxisNames[a]] = {num(h[0]), num(h[1])};
      if (std::isfinite(h[0]) && std::isfinite(h[1])) {
        worst_split = std::max(worst_split, std::abs(h[0] - h[1]) / (0.5 * (h[0] + h[1])));
      }
    }
    out.diagnostics = stats;
    out.diagnostics["split_half_N"] = split;
    if (s.split_check) out.diagnostics["split_half_N_max_rel_diff"] = worst_split;
    out.diagnostics["axis_means"] = {{"gyro", {means[0], means[1], means[2]}}, {"accel", {means[3], means[4], means[5]}}};
    out.diagnostics["accel_norm_mean"] = std::sqrt(means[3] * means[3] + means[4] * means[4] + means[5] * means[5]);
    Json fit_flags = Json::object();
    for (int a = 0; a < 6; ++a) {
      const auto& f = fits[static_cast<std::size_t>(a)];
      fit_flags[kAxisNames[a]] = {{"N", f.n_ok}, {"K", f.k_ok}, {"B", f.b_ok}};
    }
    out.diagnostics["fits_found"] = fit_flags;
    // Random walk: where K was read, how many independent clusters support it, K of each half.
    Json rw = Json::object();
    const double duration = stats["duration_s"].get<double>();
    for (int a = 0; a < 6; ++a) {
      const auto& f = fits[static_cast<std::size_t>(a)];
      const auto& hk = half_k[static_cast<std::size_t>(a)];
      rw[kAxisNames[a]] = {{"tau_s", num(f.tau_k_s)},
                           {"slope", num(f.k_slope)},
                           {"clusters", num(f.tau_k_s > 0 ? duration / f.tau_k_s : std::nan(""))},
                           {"K_halves", {num(hk[0]), num(hk[1])}}};
    }
    out.diagnostics["random_walk"] = rw;
    out.diagnostics["timing_ms"] = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_begin).count();
    out.selection = {{"dataset_id", ds.record.id}, {"stream", stream}, {"start_s", s.start_s}, {"end_s", s.end_s},
                     {"split_check", s.split_check ? "first half vs second half of the selected range" : "off"}};

    // ---- artifacts
    const fs::path adir = ctx.run_dir / "artifacts";
    std::ostringstream csv;
    csv.precision(12);
    csv << "tau_s,m";
    for (const char* n : kAxisNames) csv << "," << n << "_adev";
    csv << "\n";
    for (std::size_t i = 0; i < curves[0].tau_s.size(); ++i) {
      csv << curves[0].tau_s[i] << "," << curves[0].m[i];
      for (const auto& c : curves) csv << "," << (i < c.adev.size() ? c.adev[i] : std::nan(""));
      csv << "\n";
    }
    if (auto st = write_file_atomic(adir / "allan_curves.csv", csv.str()); !st.ok()) return fail(out, st.error().to_string());
    out.artifacts.push_back({"artifacts/allan_curves.csv", "", 0, "Allan deviation curves (all axes)"});
    draw_plot(adir / "allan_plot.png", curves, fits);
    out.artifacts.push_back({"artifacts/allan_plot.png", "", 0, "Allan deviation (log-log) with fitted asymptotes"});
    out.status = model::RunStatus::Succeeded;
    char msg[160];
    std::snprintf(msg, sizeof(msg), "Allan variance on %.0f s at %.1f Hz", stats["duration_s"].get<double>(),
                  stats["sample_rate_hz"].get<double>());
    out.message = msg;
    if (!lost.empty()) out.message += "; caution: " + lost;
    return out;
  }

 private:
  static RunOutput& fail(RunOutput& o, std::string m) {
    o.status = model::RunStatus::Failed;
    o.message = std::move(m);
    return o;
  }
  static RunOutput& cancelled(RunOutput& o, std::string m) {
    o.status = model::RunStatus::Cancelled;
    o.message = std::move(m);
    return o;
  }
  AlgorithmInfo info_;
};

// ---------------------------------------------------------------- validator

// The largest deviation of a sample interval. When samples are missing it is taken from the interval the sensor
// sampled at, not only from the mean: with every other row lost all intervals are equal, at half the rate.
model::CheckResult rate_jitter(const CheckSpec& spec, const Json& thr, const Json& d) {
  if (d.value("unusable_rows", 0.0) > 0 && !d.contains("nominal_dt_s")) {  // algorithm 1.1 counted them, no more
    return skipped_check(spec, "the run counted unusable IMU rows without measuring the interval they left; run the task again");
  }
  double v = d.value("dt_max_dev_ratio", 1e9);
  if (!d.contains("nominal_dt_s")) return numeric_check(spec, thr, v);
  v = std::max(v, d.value("dt_max_s", 0.0) / d["nominal_dt_s"].get<double>() - 1.0);
  auto r = numeric_check(spec, thr, v);
  const double m = d.value("missing_ratio", 0.0);
  char b[240];
  std::snprintf(b, sizeof(b), "about %d IMU samples are missing (%.2g %%), the longest interval is %.4g s: white-noise densities read "
                "about %.2g %% too high", d.value("missing_samples", 0), 100 * m, d.value("dt_max_s", 0.0),
                100 * (1 / std::sqrt(1 - std::min(m, 0.999999)) - 1));
  r.reason = b;
  return r;
}

class AllanValidator final : public Validator {
 public:
  AllanValidator() : info_(make_info()) {}
  std::string id() const override { return kValidatorId; }
  std::string version() const override { return kValidatorVersion; }
  bool compatible_with(const std::string& algorithm_id, const std::string& version, std::string* reason) const override {
    if (algorithm_id == kAlgorithmId && version.rfind("1.", 0) == 0) return true;
    if (reason) *reason = "validator handles " + std::string(kAlgorithmId) + " 1.x only";
    return false;
  }

  ValidationOutput validate(const ValidationContext& ctx) override {
    ValidationOutput out;
    const Json& thr = ctx.task.acceptance.thresholds;
    const auto& opt = ctx.task.acceptance.enabled_optional_checks;
    auto enabled = [&](const CheckSpec& c) {
      if (c.check_class != CheckClass::Optional) return true;
      if (opt.empty()) return c.enabled_by_default;
      return std::find(opt.begin(), opt.end(), c.id) != opt.end();
    };
    auto spec = [&](const char* id) { return *find_check(info_, id); };
    std::string reason;
    if (!compatible_with(ctx.run.algorithm_id, ctx.run.algorithm_version, &reason)) {
      out.compatibility = reason;
      for (const auto& c : info_.checks) out.checks.push_back(skipped_check(c, "incompatible run: " + reason, enabled(c)));
      return out;
    }
    if (ctx.run.status != model::RunStatus::Succeeded) {
      for (const auto& c : info_.checks) out.checks.push_back(skipped_check(c, "run did not succeed", enabled(c)));
      return out;
    }
    const Json& d = ctx.run.diagnostics;
    auto all_fits = [&](const char* which) {
      if (!d.contains("fits_found")) return false;
      for (const char* n : kAxisNames) {
        if (!d["fits_found"][n].value(which, false)) return false;
      }
      return true;
    };
    auto flag_check = [&](const char* id, bool pass, const std::string& why) {
      const CheckSpec c = spec(id);
      model::CheckResult r;
      r.id = c.id;
      r.title = c.title;
      r.check_class = c.check_class;
      r.enabled = enabled(c);
      r.status = pass ? model::CheckStatus::Passed : model::CheckStatus::Failed;
      if (!pass) r.reason = why;
      out.checks.push_back(r);
    };
    flag_check("white_noise_fit", all_fits("N"), "no slope -1/2 region found on at least one axis");
    out.checks.push_back(numeric_check(spec("duration_s"), thr, d.value("duration_s", 0.0)));
    out.checks.push_back(rate_jitter(spec("rate_jitter"), thr, d));
    if (d.contains("split_half_N_max_rel_diff")) {
      const auto c = spec("split_consistency");
      out.checks.push_back(numeric_check(c, thr, d["split_half_N_max_rel_diff"].get<double>(), enabled(c)));
    } else {
      const auto c = spec("split_consistency");
      out.checks.push_back(skipped_check(c, "split check was turned off for this run", enabled(c)));
    }
    flag_check("rate_random_walk_fit", all_fits("K"), "no slope +1/2 region on at least one axis (record longer data)");
    flag_check("bias_instability_fit", all_fits("B"), "no flat region on at least one axis");
    out.checks.push_back(numeric_check(spec("static_gravity_deviation"), thr,
                                       std::abs(d.value("accel_norm_mean", 0.0) - 9.80665)));

    // Random walk (validator 1.1): positive evidence on every axis, else "not established".
    Json rw_axes = Json::object();
    std::vector<std::string> rw_reasons;
    if (!d.contains("random_walk")) {
      for (const char* id : {"random_walk_slope", "random_walk_clusters", "random_walk_halves"}) {
        out.checks.push_back(skipped_check(spec(id), "the run has no random-walk diagnostics (algorithm < 1.1.0); run it again"));
      }
      rw_reasons.push_back("no random-walk diagnostics (run recorded by algorithm < 1.1.0)");
    } else {
      double worst_slope = 0, fewest = 1e300, worst_halves = 0;
      bool slope_all = true, halves_all = true;
      for (const char* n : kAxisNames) {
        const Json& a = d["random_walk"][n];
        const double slope = a["slope"].is_number() ? a["slope"].get<double>() : std::nan("");
        const double clusters = a["clusters"].is_number() ? a["clusters"].get<double>() : 0.0;
        const Json& kh = a["K_halves"];
        const bool halves_ok = kh.is_array() && kh[0].is_number() && kh[1].is_number() && kh[0].get<double>() > 0 && kh[1].get<double>() > 0;
        const double ratio = halves_ok ? std::abs(std::log2(kh[0].get<double>() / kh[1].get<double>())) : std::nan("");
        if (std::isfinite(slope)) worst_slope = std::max(worst_slope, std::abs(slope - 0.5));
        else slope_all = false;
        fewest = std::min(fewest, clusters);
        if (std::isfinite(ratio)) worst_halves = std::max(worst_halves, ratio);
        else halves_all = false;
        rw_axes[n] = {{"slope", a["slope"]}, {"tau_s", a["tau_s"]}, {"clusters", a["clusters"]}, {"halves_log2_ratio", num(ratio)}};
      }
      auto push = [&](const char* id, bool have, double v, const std::string& why) {
        const auto c = spec(id);
        out.checks.push_back(have ? numeric_check(c, thr, v) : skipped_check(c, why));
      };
      push("random_walk_slope", slope_all, worst_slope, "no +1/2 slope evaluated on at least one axis");
      push("random_walk_clusters", fewest < 1e300, fewest, "no K on at least one axis");
      push("random_walk_halves", halves_all, worst_halves, "K not found in both halves on at least one axis (or split check off)");
    }
    auto passed = [&](const char* id) {
      for (const auto& c : out.checks) {
        if (c.id == id) return c.status == model::CheckStatus::Passed;
      }
      return false;
    };
    for (const char* id : {"random_walk_slope", "random_walk_clusters", "random_walk_halves"}) {
      if (!passed(id)) {
        for (const auto& c : out.checks) {
          if (c.id == id) rw_reasons.push_back(c.title + (c.reason.empty() ? std::string() : ": " + c.reason));
        }
      }
    }
    std::vector<std::string> wn_reasons;
    for (const char* id : {"white_noise_fit", "duration_s", "rate_jitter", "split_consistency"}) {
      for (const auto& c : out.checks) {
        if (c.id == id && c.enabled && c.status != model::CheckStatus::Passed) wn_reasons.push_back(c.title + ": " + model::to_string(c.status));
      }
    }
    std::sort(rw_reasons.begin(), rw_reasons.end());
    rw_reasons.erase(std::unique(rw_reasons.begin(), rw_reasons.end()), rw_reasons.end());
    out.data = {{"evaluated", "recorded statistics of the run (Allan curves are not recomputed)"},
                {"quality",
                 {{"white_noise", {{"reliable", wn_reasons.empty()}, {"reasons", wn_reasons}}},
                  {"random_walk",
                   {{"reliable", rw_reasons.empty()},
                    {"assessment", rw_reasons.empty() ? "reliable" : "not established"},
                    {"reasons", rw_reasons},
                    {"axes", rw_axes}}},
                  {"bias_instability", {{"reliable", false}, {"assessment", "not assessed (no check)"}}}}}};
    out.metrics = {{"duration_s", d.value("duration_s", 0.0)}, {"sample_rate_hz", d.value("sample_rate_hz", 0.0)}};
    return out;
  }

 private:
  AlgorithmInfo info_;
};

}  // namespace

AlgorithmInfo make_info() {
  AlgorithmInfo info;
  info.id = kAlgorithmId;
  info.version = kAlgorithmVersion;
  info.kind = "imu_noise";
  info.title = "IMU noise (Allan variance)";
  info.description =
      "Overlapping Allan deviation per axis (MATLAB AllanVar.m compatible) with white-noise, rate random "
      "walk and bias-instability fits. Requires a static recording.";
  info.sensors = {{model::SensorRole::Imu, "imu"}};
  info.recording =
      "The IMU at rest (no motion, no vibration) at a steady temperature for 2 h or more (the acceptance check "
      "needs 7200 s); a recording with motion cannot be used.";
  info.data_requirements = {{0, "duration_s", DataRequirement::Measure::DurationS, "with the IMU at rest"}};
  info.settings = {
      {"stream", "string", "", {}, true, "IMU stream; empty = stream bound to the task sensor"},
      {"start_s", "number", 0.0, {}, false, "Start of the analysed range [s from first sample]"},
      {"end_s", "number", 0.0, {}, false, "End of the analysed range [s]; 0 = to the end"},
      {"max_num_m", "int", 100, {}, true, "Number of log-spaced cluster sizes (MATLAB maxNumM)"},
      {"rw_tau_max_s", "number", 100.0, {}, true, "White-noise fit uses tau below this"},
      {"rrw_tau_min_s", "number", 10.0, {}, true, "Rate-random-walk fit uses tau above this"},
      {"bias_tau_min_s", "number", 1.0, {}, true, "Bias-instability range lower bound (ignored in MATLAB mode)"},
      {"bias_tau_max_s", "number", 1000.0, {}, true, "Bias-instability range upper bound"},
      {"matlab_bias_upper_only", "bool", true, {}, true, "Reproduce AllanVar.m's bias filter (upper bound only)"},
      {"split_check", "bool", true, {}, true, "Also fit white noise on each half (consistency evidence)"},
  };
  info.validator_id = kValidatorId;
  info.checks = {
      {"white_noise_fit", "White-noise (slope -1/2) fit found on all axes", CheckClass::Mandatory, Json(), "", "", false, true},
      {"duration_s", "Recording duration", CheckClass::Required, 7200.0, ">=", "s", true, true},
      {"rate_jitter", "Max sample-interval deviation / mean", CheckClass::Required, 0.2, "<=", "ratio", true, true},
      {"split_consistency", "White noise: max relative difference between halves", CheckClass::Optional, 0.2, "<=", "ratio", true, true},
      {"rate_random_walk_fit", "Rate-random-walk fit found on all axes", CheckClass::Advisory, Json(), "", "", false, true},
      {"bias_instability_fit", "Bias-instability fit found on all axes", CheckClass::Advisory, Json(), "", "", false, true},
      {"random_walk_slope", "Random walk: |slope - 1/2| where K is read (worst axis)", CheckClass::Advisory, 0.15, "<=", "", true, true},
      {"random_walk_clusters", "Random walk: independent clusters T/tau where K is read (fewest)", CheckClass::Advisory, 9.0, ">=", "",
       true, true},
      {"random_walk_halves", "Random walk: |log2(K first half / K second half)| (worst axis)", CheckClass::Advisory, 1.0, "<=", "", true,
       true},
      {"static_gravity_deviation", "| |mean accel| - g | (static recording)", CheckClass::Advisory, 0.3, "<=", "m/s^2", true, true},
  };
  return info;
}

void register_builtin(Registry& reg) {
  reg.add(std::make_shared<AllanAlgorithm>());
  reg.add(std::make_shared<AllanValidator>());
}

}  // namespace mscal::algorithms::imu_noise
