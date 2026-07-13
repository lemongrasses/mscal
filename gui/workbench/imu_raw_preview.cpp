// imu_raw_preview.cpp — IMU raw six-axis preview panel (M6i2).

#include "workbench/imu_raw_preview.hpp"
#include "workbench/imu_allan_curve_preview.hpp"
#include "workbench/imu_calibration_execution.hpp"
#include "workbench/ui_util.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include <imgui.h>
#include <implot.h>

#include <mscal/adapters/imu_csv/imu_csv_reader.hpp>
#include <mscal/reports/diagnostics.hpp>
#include <mscal/sensors/sensor_id.hpp>
#include <mscal/time/timestamp.hpp>

namespace mscal::gui::workbench {
namespace {

// Display samples cap — keeps ImPlot responsive on large files.
constexpr std::size_t kDisplayMax = 8000;

ImuRawPreviewState& panel_state() {
  static ImuRawPreviewState s;
  return s;
}

// ---------------------------------------------------------------------------
// Loading
// ---------------------------------------------------------------------------

struct LoadResult {
  bool        ok    = false;
  std::string error;
  std::vector<ImuSamplePreview> samples;
  ImuRawPreviewState stats;
};

LoadResult do_load_imu(const char* path, const char* sensor_id_str,
                       const char* /*format*/) {
  LoadResult out;
  if (!path || path[0] == '\0') {
    out.error = "Path is empty.";
    return out;
  }

  const mscal::SensorId sid{mscal::SensorKind::Imu,
                             sensor_id_str ? sensor_id_str : "imu0"};
  mscal::adapters::imu_csv::ImuCsvOptions opts;
  opts.gap_threshold_factor = 3.0;  // gap if dt > 3 × median_dt

  auto result = mscal::adapters::imu_csv::load_imu_csv(path, sid, opts);
  if (!result) {
    out.error = result.error().message();
    return out;
  }

  const auto& dataset = result.value().dataset;
  const auto& diag    = result.value().diagnostics;

  // Build preview samples (full resolution).
  out.samples.reserve(dataset.samples.size());
  std::size_t nonfinite = 0;
  for (const auto& s : dataset.samples) {
    const double t = static_cast<double>(s.t.nanoseconds()) * 1.0e-9;
    const double gx = s.gyro_rad_s[0];
    const double gy = s.gyro_rad_s[1];
    const double gz = s.gyro_rad_s[2];
    const double ax = s.accel_m_s2[0];
    const double ay = s.accel_m_s2[1];
    const double az = s.accel_m_s2[2];
    const bool finite_check =
        std::isfinite(t) && std::isfinite(gx) && std::isfinite(gy) &&
        std::isfinite(gz) && std::isfinite(ax) && std::isfinite(ay) &&
        std::isfinite(az);
    if (!finite_check) { ++nonfinite; }
    out.samples.push_back({t, gx, gy, gz, ax, ay, az});
  }

  // Populate stats from ImuDiagnostics.
  out.stats.row_count                 = static_cast<std::size_t>(diag.sample_count);
  out.stats.duration_s                = diag.duration_s;
  out.stats.median_dt_s               = diag.median_dt_s;
  out.stats.sample_rate_hz            = diag.sample_rate_hz;
  out.stats.timestamps_monotonic      = diag.timestamp_monotonic;
  out.stats.gap_count                 = static_cast<std::size_t>(diag.gap_count);
  out.stats.duplicate_timestamp_count =
      static_cast<std::size_t>(diag.duplicate_timestamp_count);
  out.stats.nonfinite_sample_count    = nonfinite;
  out.stats.gyro_unit                 = "rad/s";
  out.stats.accel_unit                = "m/s\xc2\xb2";  // UTF-8 m/s²

  if (!out.samples.empty()) {
    out.stats.start_time_s = out.samples.front().t_s;
    out.stats.end_time_s   = out.samples.back().t_s;
  }

  out.ok = true;
  return out;
}

// Build downsampled display_samples (≤ kDisplayMax points).
std::vector<ImuSamplePreview> make_display_samples(
    const std::vector<ImuSamplePreview>& full) {
  if (full.size() <= kDisplayMax) {
    return full;
  }
  std::vector<ImuSamplePreview> out;
  out.reserve(kDisplayMax);
  const double stride = static_cast<double>(full.size()) /
                        static_cast<double>(kDisplayMax);
  for (std::size_t i = 0; i < kDisplayMax; ++i) {
    const std::size_t idx = std::min(
        static_cast<std::size_t>(static_cast<double>(i) * stride),
        full.size() - 1);
    out.push_back(full[idx]);
  }
  return out;
}

void trigger_load() {
  auto& ps = panel_state();
  ps.loaded = false;
  ps.status_message.clear();
  ps.error_message.clear();
  ps.samples.clear();
  ps.display_samples.clear();
  ps.row_count = 0;
  ps.gap_count = 0;
  ps.duplicate_timestamp_count = 0;
  ps.nonfinite_sample_count    = 0;

  std::string norm_error;
  const std::string norm = normalized_picker_path(ps.path_input, &norm_error);
  if (!norm_error.empty()) {
    ps.error_message = "Path error: " + norm_error;
    return;
  }

  auto r = do_load_imu(norm.c_str(), ps.sensor_id_input, ps.format_input);
  if (!r.ok) {
    ps.error_message = r.error;
    return;
  }

  ps.samples         = std::move(r.samples);
  ps.display_samples = make_display_samples(ps.samples);

  ps.row_count                  = r.stats.row_count;
  ps.start_time_s               = r.stats.start_time_s;
  ps.end_time_s                 = r.stats.end_time_s;
  ps.duration_s                 = r.stats.duration_s;
  ps.median_dt_s                = r.stats.median_dt_s;
  ps.sample_rate_hz             = r.stats.sample_rate_hz;
  ps.timestamps_monotonic       = r.stats.timestamps_monotonic;
  ps.gap_count                  = r.stats.gap_count;
  ps.duplicate_timestamp_count  = r.stats.duplicate_timestamp_count;
  ps.nonfinite_sample_count     = r.stats.nonfinite_sample_count;
  ps.gyro_unit                  = r.stats.gyro_unit;
  ps.accel_unit                 = r.stats.accel_unit;

  ps.loaded = true;
  char buf[256];
  std::snprintf(buf, sizeof(buf),
                "Loaded %zu rows, %.2f s @ %.0f Hz",
                ps.row_count, ps.duration_s, ps.sample_rate_hz);
  ps.status_message = buf;
}

// ---------------------------------------------------------------------------
// Plotting helpers — extract one axis into a flat float array for ImPlot.
// ---------------------------------------------------------------------------

template <double ImuSamplePreview::*TAxis>
void extract_axis(const std::vector<ImuSamplePreview>& pts,
                  std::vector<float>& xs,
                  std::vector<float>& ys) {
  xs.resize(pts.size());
  ys.resize(pts.size());
  const double t0 = pts.empty() ? 0.0 : pts.front().t_s;
  for (std::size_t i = 0; i < pts.size(); ++i) {
    xs[i] = static_cast<float>(pts[i].t_s - t0);
    ys[i] = static_cast<float>(pts[i].*TAxis);
  }
}

// ---------------------------------------------------------------------------
// UI sections
// ---------------------------------------------------------------------------

void draw_data_source_section() {
  auto& ps = panel_state();

  ImGui::SeparatorText("IMU Data Source");

  {
    PathPickerOptions opt;
    opt.mode             = PathPickerMode::OpenFile;
    opt.filters          = {{"CSV", "csv"}};
    opt.require_existing = true;
    draw_path_picker_row("IMU input CSV", ps.path_input,
                         sizeof(ps.path_input), opt);
  }
  if (draw_action_button("Load IMU Data", ps.path_input[0] != '\0',
                         "Enter or browse an IMU CSV file first.")) {
    trigger_load();
  }

  ImGui::SetNextItemWidth(100.0f);
  ImGui::InputText("Sensor ID", ps.sensor_id_input, sizeof(ps.sensor_id_input));
  ImGui::SameLine();
  ImGui::SetNextItemWidth(80.0f);
  ImGui::InputText("Format##imu_fmt", ps.format_input, sizeof(ps.format_input));
  ImGui::SameLine();
  ImGui::TextDisabled("(auto or csv)");

  if (!ps.error_message.empty()) {
    ImGui::TextColored(ImVec4(1.0f, 0.4f, 0.4f, 1.0f), "%s",
                       ps.error_message.c_str());
  }
  if (!ps.status_message.empty()) {
    ImGui::TextColored(ImVec4(0.4f, 1.0f, 0.5f, 1.0f), "%s",
                       ps.status_message.c_str());
  }
}

void draw_dataset_summary_section() {
  const auto& ps = panel_state();
  if (!ps.loaded) return;

  ImGui::SeparatorText("Dataset Summary");

  if (ImGui::BeginTable("##imu_diag", 2,
                         ImGuiTableFlags_SizingFixedFit)) {
    auto row = [](const char* label, const char* value) {
      ImGui::TableNextRow();
      ImGui::TableSetColumnIndex(0);
      ImGui::TextUnformatted(label);
      ImGui::TableSetColumnIndex(1);
      ImGui::TextUnformatted(value);
    };

    char buf[128];

    std::snprintf(buf, sizeof(buf), "%zu", ps.row_count);
    row("Row count", buf);

    std::snprintf(buf, sizeof(buf), "%.4f s", ps.start_time_s);
    row("Start time", buf);

    std::snprintf(buf, sizeof(buf), "%.4f s", ps.end_time_s);
    row("End time", buf);

    std::snprintf(buf, sizeof(buf), "%.3f s", ps.duration_s);
    row("Duration", buf);

    std::snprintf(buf, sizeof(buf), "%.2f Hz", ps.sample_rate_hz);
    row("Sample rate", buf);

    std::snprintf(buf, sizeof(buf), "%.6f s", ps.median_dt_s);
    row("Median dt", buf);

    row("Timestamps monotonic", ps.timestamps_monotonic ? "yes" : "NO");

    std::snprintf(buf, sizeof(buf), "%zu", ps.gap_count);
    row("Gap count", buf);

    std::snprintf(buf, sizeof(buf), "%zu", ps.duplicate_timestamp_count);
    row("Duplicate timestamps", buf);

    std::snprintf(buf, sizeof(buf), "%zu", ps.nonfinite_sample_count);
    row("Non-finite samples", buf);

    if (!ps.gyro_unit.empty()) row("Gyro unit", ps.gyro_unit.c_str());
    if (!ps.accel_unit.empty()) row("Accel unit", ps.accel_unit.c_str());

    ImGui::EndTable();
  }
}

void draw_raw_six_axis_preview_section() {
  auto& ps = panel_state();
  if (!ps.loaded || ps.display_samples.empty()) return;

  ImGui::SeparatorText("Raw Six-Axis Preview");

  const std::size_t n = ps.display_samples.size();
  if (ps.samples.size() > kDisplayMax) {
    ImGui::TextDisabled("Showing %zu / %zu samples (downsampled).",
                        n, ps.samples.size());
  }

  static std::vector<float> xs, ys_gx, ys_gy, ys_gz;
  static std::vector<float> ys_ax, ys_ay, ys_az;

  // Re-extract on demand (only when data length changes).
  static std::size_t last_n = 0;
  if (n != last_n) {
    extract_axis<&ImuSamplePreview::gx>(ps.display_samples, xs, ys_gx);
    extract_axis<&ImuSamplePreview::gy>(ps.display_samples, xs, ys_gy);
    extract_axis<&ImuSamplePreview::gz>(ps.display_samples, xs, ys_gz);
    extract_axis<&ImuSamplePreview::ax>(ps.display_samples, xs, ys_ax);
    extract_axis<&ImuSamplePreview::ay>(ps.display_samples, xs, ys_ay);
    extract_axis<&ImuSamplePreview::az>(ps.display_samples, xs, ys_az);
    last_n = n;
  }

  const float plot_h = 130.0f;
  const float plot_w = -1.0f;
  const auto  isize  = static_cast<int>(n);

  // Gyroscope plot.
  if (ImPlot::BeginPlot("Gyroscope (x/y/z)", ImVec2(plot_w, plot_h),
                         ImPlotFlags_NoLegend)) {
    ImPlot::SetupAxes("time (s)", "rad/s", ImPlotAxisFlags_AutoFit,
                      ImPlotAxisFlags_AutoFit);
    ImPlot::PlotLine("gyro x", xs.data(), ys_gx.data(), isize);
    ImPlot::PlotLine("gyro y", xs.data(), ys_gy.data(), isize);
    ImPlot::PlotLine("gyro z", xs.data(), ys_gz.data(), isize);
    ImPlot::EndPlot();
  }

  ImGui::Spacing();

  // M6j10: accelerometer y-scale mode. With gravity on one axis
  // (az ~ 9.8 m/s^2, ax/ay ~ +/-0.04 m/s^2) a shared auto-fit y-axis pins
  // every trace to the plot edges; per-axis sub-plots make each trace's
  // structure visible. Raw values are plotted unmodified in both modes —
  // gravity is not removed.
  ImGui::TextUnformatted("Accel scale:");
  ImGui::SameLine();
  if (ImGui::RadioButton("Shared##accel_scale", !ps.accel_scale_per_axis)) {
    ps.accel_scale_per_axis = false;
  }
  ImGui::SameLine();
  if (ImGui::RadioButton("Per-axis##accel_scale", ps.accel_scale_per_axis)) {
    ps.accel_scale_per_axis = true;
  }
  ImGui::SameLine();
  ImGui::TextDisabled("(?)");
  if (ImGui::IsItemHovered()) {
    ImGui::SetTooltip(
        "Per-axis fits each accelerometer trace to its own y-range so small\n"
        "variations stay visible next to the gravity offset.\n"
        "Visualization only: raw values are unchanged, gravity is not "
        "removed.");
  }

  if (!ps.accel_scale_per_axis) {
    // Accelerometer plot — shared auto-fit y-axis (legacy default).
    if (ImPlot::BeginPlot("Accelerometer (x/y/z)", ImVec2(plot_w, plot_h),
                           ImPlotFlags_NoLegend)) {
      ImPlot::SetupAxes("time (s)", "m/s\xc2\xb2", ImPlotAxisFlags_AutoFit,
                        ImPlotAxisFlags_AutoFit);
      ImPlot::PlotLine("accel x", xs.data(), ys_ax.data(), isize);
      ImPlot::PlotLine("accel y", xs.data(), ys_ay.data(), isize);
      ImPlot::PlotLine("accel z", xs.data(), ys_az.data(), isize);
      ImPlot::EndPlot();
    }
  } else {
    // Accelerometer sub-plots — independent y-axes, linked time axis.
    ImGui::TextDisabled(
        "Per-axis y-ranges (visualization only; gravity is not removed).");
    const char* accel_names[3] = {"accel x", "accel y", "accel z"};
    const std::vector<float>* accel_series[3] = {&ys_ax, &ys_ay, &ys_az};
    if (ImPlot::BeginSubplots("##accel_per_axis", 3, 1,
                              ImVec2(plot_w, plot_h * 2.4f),
                              ImPlotSubplotFlags_LinkAllX)) {
      for (int k = 0; k < 3; ++k) {
        if (ImPlot::BeginPlot(accel_names[k], ImVec2(),
                              ImPlotFlags_NoLegend)) {
          ImPlot::SetupAxes(k == 2 ? "time (s)" : nullptr, "m/s\xc2\xb2",
                            ImPlotAxisFlags_AutoFit,
                            ImPlotAxisFlags_AutoFit);
          // Keep x/y/z line colors identical to the shared-scale plot.
          ImPlotSpec spec;
          spec.LineColor = ImPlot::GetColormapColor(k);
          ImPlot::PlotLine(accel_names[k], xs.data(),
                           accel_series[k]->data(), isize, spec);
          ImPlot::EndPlot();
        }
      }
      ImPlot::EndSubplots();
    }
  }
}

}  // namespace

// ---------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------

// M6j5 mockup-driven layout: two-zone page — left Workflow Controls,
// right raw plots, Allan curves, and noise summary.
void draw_imu_raw_preview_panel() {
  draw_page_title("IMU Calibration",
                  "Estimate IMU noise parameters using Allan variance.");

  // Workflow stepper.
  {
    const auto& ps = panel_state();
    const auto* exec = get_imu_calibration_execution_state();
    const bool  cal_done =
        exec && exec->status == ImuCalibrationRunStatus::Succeeded;
    const auto* allan = get_imu_allan_curve_preview_state();
    const bool  allan_loaded = allan && allan->loaded;
    const char* const step_labels[] = {"Data", "Raw Preview", "Calibrate",
                                       "Allan Review"};
    const bool step_done[] = {ps.loaded, ps.loaded, cal_done, allan_loaded};
    draw_stepper(step_labels, step_done, 4);
  }

  // M6j7: deterministic narrow fallback — the two zones stack vertically
  // below the threshold instead of overflowing horizontally.
  const bool  narrow = use_narrow_layout(720.0f);
  const float left_w = narrow ? 0.0f : 340.0f;
  const ImGuiChildFlags column_flags =
      ImGuiChildFlags_Borders | ImGuiChildFlags_AlwaysUseWindowPadding |
      (narrow ? ImGuiChildFlags_AutoResizeY : ImGuiChildFlags_None);

  // Left column: data source, dataset summary, calibration run, Allan loader.
  if (ImGui::BeginChild("##imu_controls", ImVec2(left_w, 0.0f),
                        column_flags)) {
    ImGui::SeparatorText("Workflow Controls");
    draw_data_source_section();
    ImGui::Spacing();
    draw_dataset_summary_section();
    ImGui::Spacing();
    draw_imu_calibration_execution_section();
    ImGui::Spacing();
    draw_imu_allan_artifact_source_section();
  }
  ImGui::EndChild();

  if (!narrow) {
    ImGui::SameLine();
  }

  // Right column: raw six-axis plots, Allan deviation plots, noise summary.
  if (ImGui::BeginChild("##imu_review", ImVec2(0.0f, 0.0f),
                        column_flags)) {
    draw_raw_six_axis_preview_section();
    ImGui::Spacing();
    draw_imu_allan_review_sections();
    if (!panel_state().loaded) {
      ImGui::TextDisabled(
          "Load an IMU CSV on the left to preview raw data and run "
          "Allan-variance calibration.");
    }
  }
  ImGui::EndChild();
}

const ImuRawPreviewState* get_imu_raw_preview_state() {
  return &panel_state();
}

bool preload_imu_data_source(const char* path) {
  auto& ps = panel_state();
  std::snprintf(ps.path_input, sizeof(ps.path_input), "%s",
                path ? path : "");
  trigger_load();
  return ps.loaded;
}

void set_imu_accel_scale_per_axis(bool per_axis) {
  panel_state().accel_scale_per_axis = per_axis;
}

ImuLoadSmokeResult smoke_load_imu(const char* path, const char* format) {
  ImuLoadSmokeResult out;
  const char* fmt = (format && format[0] != '\0') ? format : "auto";
  auto r = do_load_imu(path, "imu0", fmt);
  if (!r.ok) {
    out.error = r.error;
    return out;
  }
  out.ok                       = true;
  out.row_count                = r.stats.row_count;
  out.duration_s               = r.stats.duration_s;
  out.sample_rate_hz           = r.stats.sample_rate_hz;
  out.gap_count                = r.stats.gap_count;
  out.duplicate_timestamp_count = r.stats.duplicate_timestamp_count;
  out.nonfinite_sample_count   = r.stats.nonfinite_sample_count;
  return out;
}

}  // namespace mscal::gui::workbench
