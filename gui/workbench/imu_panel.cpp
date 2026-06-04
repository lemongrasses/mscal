// imu_panel.cpp — read-only IMU artifact UI (M5i).

#include "workbench/imu_panel.hpp"

#include "workbench/allan_plot.hpp"
#include "workbench/ui_util.hpp"

#include <implot.h>

#include <cstdio>
#include <string>

#include <imgui.h>

namespace mscal::gui::workbench {
namespace {

const char* na_or(const std::string& s) {
  return s.empty() ? "n/a" : s.c_str();
}

void draw_scalar_row(const char* label, const char* value) {
  ImGui::TableNextRow();
  ImGui::TableSetColumnIndex(0);
  ImGui::TextUnformatted(label);
  ImGui::TableSetColumnIndex(1);
  ImGui::TextUnformatted(value);
}

void draw_double_row(const char* label, double value, bool has) {
  char buf[64];
  if (has) {
    std::snprintf(buf, sizeof(buf), "%.6g", value);
  } else {
    std::snprintf(buf, sizeof(buf), "n/a");
  }
  draw_scalar_row(label, buf);
}

void draw_size_row(const char* label, std::size_t value, bool has) {
  char buf[64];
  if (has) {
    std::snprintf(buf, sizeof(buf), "%zu", value);
  } else {
    std::snprintf(buf, sizeof(buf), "n/a");
  }
  draw_scalar_row(label, buf);
}

void draw_bool_row(const char* label, bool value, bool has) {
  if (!has) {
    draw_scalar_row(label, "n/a");
    return;
  }
  draw_scalar_row(label, value ? "true" : "false");
}

void draw_string_list(const char* title, const std::vector<std::string>& items) {
  ImGui::TextUnformatted(title);
  if (items.empty()) {
    ImGui::TextDisabled("  (none)");
    return;
  }
  for (const auto& item : items) {
    ImGui::BulletText("%s", item.c_str());
  }
}

void draw_csv_table(const ParsedCsvTable& table, const char* table_id) {
  if (table.columns.empty()) {
    ImGui::TextDisabled("  n/a");
    return;
  }
  const int col_count = static_cast<int>(table.columns.size());
  if (ImGui::BeginTable(table_id, col_count,
                        ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg |
                            ImGuiTableFlags_ScrollX)) {
    for (const auto& col : table.columns) {
      ImGui::TableSetupColumn(col.c_str());
    }
    ImGui::TableHeadersRow();
    for (const auto& row : table.rows) {
      ImGui::TableNextRow();
      for (int c = 0; c < col_count; ++c) {
        ImGui::TableSetColumnIndex(c);
        if (static_cast<std::size_t>(c) < row.size()) {
          const std::string& cell = row[static_cast<std::size_t>(c)];
          if (cell.empty() ||
              cell == "nan" || cell == "NaN" || cell == "NAN") {
            ImGui::TextUnformatted("n/a");
          } else {
            ImGui::TextUnformatted(cell.c_str());
          }
        } else {
          ImGui::TextUnformatted("n/a");
        }
      }
    }
    ImGui::EndTable();
  }
}

void draw_imu_result_section(const ImuArtifactSummary& imu) {
  ImGui::TextUnformatted("IMU calibration result");
  ImGui::Separator();
  ImGui::TextUnformatted("status");
  ImGui::SameLine();
  draw_status_badge(imu.status);
  if (ImGui::BeginTable("imu_result", 2,
                        ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg)) {
    draw_scalar_row("schema", na_or(imu.schema));
    draw_scalar_row("sensor_id", na_or(imu.sensor_id));
    draw_scalar_row("run_id", na_or(imu.run_id));
    draw_size_row("sample_count", imu.sample_count, imu.has_sample_count);
    draw_double_row("duration_s", imu.duration_s, imu.has_duration_s);
    draw_double_row("sample_rate_hz", imu.sample_rate_hz,
                    imu.has_sample_rate_hz);
    ImGui::EndTable();
  }
  if (!imu.allan.method.empty() || imu.allan.has_integrated_signal ||
      imu.allan.has_mean_dt_t0 || imu.allan.has_max_num_m) {
    ImGui::TextUnformatted("Allan metadata");
    if (ImGui::BeginTable("imu_allan_meta", 2,
                          ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg)) {
      draw_scalar_row("method", na_or(imu.allan.method));
      draw_bool_row("integrated_signal", imu.allan.integrated_signal,
                    imu.allan.has_integrated_signal);
      draw_bool_row("mean_dt_t0", imu.allan.mean_dt_t0, imu.allan.has_mean_dt_t0);
      draw_size_row("max_num_m", imu.allan.max_num_m, imu.allan.has_max_num_m);
      ImGui::EndTable();
    }
  }
}

void draw_noise_coefficients_section(const ImuArtifactSummary& imu) {
  ImGui::Spacing();
  ImGui::TextUnformatted("Noise coefficients");
  ImGui::Separator();
  if (imu.axis_noise.empty()) {
    ImGui::TextDisabled("  n/a");
    return;
  }
  if (ImGui::BeginTable("imu_noise_coeffs", 12,
                        ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg |
                            ImGuiTableFlags_ScrollX)) {
    ImGui::TableSetupColumn("group");
    ImGui::TableSetupColumn("axis");
    ImGui::TableSetupColumn("N");
    ImGui::TableSetupColumn("K");
    ImGui::TableSetupColumn("B");
    ImGui::TableSetupColumn("B_tau_s");
    ImGui::TableSetupColumn("N_conv");
    ImGui::TableSetupColumn("K_conv");
    ImGui::TableSetupColumn("B_conv");
    ImGui::TableSetupColumn("rw_ok");
    ImGui::TableSetupColumn("rrw_ok");
    ImGui::TableSetupColumn("bias_ok");
    ImGui::TableHeadersRow();
    for (const auto& c : imu.axis_noise) {
      ImGui::TableNextRow();
      ImGui::TableSetColumnIndex(0);
      ImGui::TextUnformatted(c.group.c_str());
      ImGui::TableSetColumnIndex(1);
      ImGui::TextUnformatted(c.axis.c_str());
      auto draw_coeff = [](bool has, double v) {
        if (has) {
          ImGui::Text("%.6g", v);
        } else {
          ImGui::TextUnformatted("n/a");
        }
      };
      ImGui::TableSetColumnIndex(2);
      draw_coeff(c.has_noise_density, c.noise_density);
      ImGui::TableSetColumnIndex(3);
      draw_coeff(c.has_random_walk, c.random_walk);
      ImGui::TableSetColumnIndex(4);
      draw_coeff(c.has_bias_instability, c.bias_instability);
      ImGui::TableSetColumnIndex(5);
      draw_coeff(c.has_bias_instability_tau_s, c.bias_instability_tau_s);
      ImGui::TableSetColumnIndex(6);
      draw_coeff(c.has_noise_density_converted, c.noise_density_converted);
      ImGui::TableSetColumnIndex(7);
      draw_coeff(c.has_random_walk_converted, c.random_walk_converted);
      ImGui::TableSetColumnIndex(8);
      draw_coeff(c.has_bias_instability_converted, c.bias_instability_converted);
      ImGui::TableSetColumnIndex(9);
      if (c.random_walk_ok) {
        ImGui::TextUnformatted(*c.random_walk_ok ? "true" : "false");
      } else {
        ImGui::TextUnformatted("n/a");
      }
      ImGui::TableSetColumnIndex(10);
      if (c.rate_random_walk_ok) {
        ImGui::TextUnformatted(*c.rate_random_walk_ok ? "true" : "false");
      } else {
        ImGui::TextUnformatted("n/a");
      }
      ImGui::TableSetColumnIndex(11);
      if (c.bias_instability_ok) {
        ImGui::TextUnformatted(*c.bias_instability_ok ? "true" : "false");
      } else {
        ImGui::TextUnformatted("n/a");
      }
    }
    ImGui::EndTable();
  }
}

void draw_quality_section(const ImuArtifactSummary& imu) {
  ImGui::Spacing();
  ImGui::TextUnformatted("IMU quality summary");
  ImGui::Separator();
  if (ImGui::BeginTable("imu_quality", 2,
                        ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg)) {
    draw_scalar_row("status", na_or(imu.status));
    draw_scalar_row("profile", na_or(imu.profile));
    ImGui::EndTable();
  }
  draw_string_list("warnings:", imu.warnings);
  draw_string_list("rejection reasons:", imu.rejection_reasons);
  if (!imu.metrics.empty()) {
    ImGui::TextUnformatted("metrics");
    if (ImGui::BeginTable("imu_metrics", 2,
                          ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg |
                              ImGuiTableFlags_ScrollY,
                          ImVec2(0.0f, 120.0f))) {
      ImGui::TableSetupColumn("metric");
      ImGui::TableSetupColumn("value");
      ImGui::TableHeadersRow();
      for (const auto& entry : imu.metrics) {
        draw_scalar_row(entry.first.c_str(), entry.second.c_str());
      }
      ImGui::EndTable();
    }
  }
  if (!imu.checks.empty()) {
    ImGui::TextUnformatted("checks");
    if (ImGui::BeginTable("imu_checks", 2,
                          ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg)) {
      ImGui::TableSetupColumn("check");
      ImGui::TableSetupColumn("ok");
      ImGui::TableHeadersRow();
      for (const auto& entry : imu.checks) {
        ImGui::TableNextRow();
        ImGui::TableSetColumnIndex(0);
        ImGui::TextUnformatted(entry.first.c_str());
        ImGui::TableSetColumnIndex(1);
        ImGui::TextUnformatted(entry.second ? "true" : "false");
      }
      ImGui::EndTable();
    }
  }
}

void draw_diagnostics_section(const ImuArtifactSummary& imu) {
  const auto& d = imu.diagnostics;
  ImGui::Spacing();
  ImGui::TextUnformatted("Dataset diagnostics");
  ImGui::Separator();
  if (ImGui::BeginTable("imu_diagnostics", 2,
                        ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg)) {
    draw_scalar_row("schema", na_or(d.schema));
    draw_scalar_row("sensor_id", na_or(d.sensor_id));
    draw_scalar_row("run_id", na_or(d.run_id));
    draw_size_row("sample_count", d.sample_count, d.has_sample_count);
    draw_double_row("duration_s", d.duration_s, d.has_duration_s);
    draw_double_row("sample_rate_hz", d.sample_rate_hz, d.has_sample_rate_hz);
    draw_bool_row("timestamp_monotonic", d.timestamp_monotonic,
                  d.has_timestamp_monotonic);
    draw_size_row("duplicate_timestamp_count", d.duplicate_timestamp_count,
                  d.has_duplicate_timestamp_count);
    draw_size_row("non_monotonic_count", d.non_monotonic_count,
                  d.has_non_monotonic_count);
    ImGui::EndTable();
  }
  draw_string_list("warnings:", d.warnings);
  draw_string_list("rejection reasons:", d.rejection_reasons);
}

void draw_allan_noise_summary_section(const ImuArtifactSummary& imu) {
  ImGui::Spacing();
  ImGui::TextUnformatted("Allan noise summary");
  ImGui::Separator();
  ImGui::Text("rows: %zu", imu.allan_noise_summary.rows.size());
  draw_csv_table(imu.allan_noise_summary, "allan_noise_summary");
}

void draw_allan_curve_preview_section(const ImuArtifactSummary& imu) {
  const auto& curve = imu.allan_curve;
  ImGui::Spacing();
  ImGui::TextUnformatted("Allan curve preview");
  ImGui::Separator();
  if (ImGui::BeginTable("allan_curve_meta", 2,
                        ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg)) {
    draw_size_row("row_count", curve.row_count, true);
    draw_size_row("adev_finite_count", curve.adev_finite_count, true);
    draw_size_row("adev_nan_count", curve.adev_nan_count, true);
    draw_double_row("tau_min", curve.tau_min, curve.has_tau_min);
    draw_double_row("tau_max", curve.tau_max, curve.has_tau_max);
    ImGui::EndTable();
  }
  if (!curve.allan_curve.columns.empty()) {
    std::string cols;
    for (std::size_t i = 0; i < curve.allan_curve.columns.size(); ++i) {
      if (i > 0) {
        cols += ", ";
      }
      cols += curve.allan_curve.columns[i];
    }
    ImGui::TextUnformatted("columns:");
    ImGui::TextWrapped("%s", cols.c_str());
  }
  ImGui::TextUnformatted("first 10 rows:");
  draw_csv_table(curve.preview_rows, "allan_curve_preview");
}

struct AllanPlotUiState {
  int         selected_adev_index{0};
  bool        log_log{true};
  std::string bundle_key;
};

AllanPlotUiState& allan_plot_ui_state() {
  static AllanPlotUiState state;
  return state;
}

void draw_allan_deviation_plot_section(const ImuArtifactSummary& imu) {
  const ParsedCsvTable& table = imu.allan_curve.allan_curve;
  const auto adev_cols        = list_allan_adev_columns(table);

  ImGui::Spacing();
  ImGui::TextUnformatted("Allan deviation plot");
  ImGui::Separator();

  if (adev_cols.empty()) {
    ImGui::TextDisabled("No ADEV columns in allan_curve.csv.");
    return;
  }
  if (!find_allan_tau_column_index(table)) {
    ImGui::TextDisabled("No tau_s or tau column in allan_curve.csv.");
    return;
  }

  AllanPlotUiState& st = allan_plot_ui_state();
  const std::string key =
      imu.sensor_id + "|" + std::to_string(adev_cols.size());
  if (st.bundle_key != key) {
    st.bundle_key            = key;
    st.selected_adev_index   = 0;
  }
  if (st.selected_adev_index < 0 ||
      st.selected_adev_index >= static_cast<int>(adev_cols.size())) {
    st.selected_adev_index = 0;
  }

  const std::size_t sel =
      static_cast<std::size_t>(st.selected_adev_index);
  if (ImGui::BeginCombo("ADEV column", adev_cols[sel].c_str())) {
    for (int i = 0; i < static_cast<int>(adev_cols.size()); ++i) {
      const bool selected = (i == st.selected_adev_index);
      if (ImGui::Selectable(adev_cols[static_cast<std::size_t>(i)].c_str(),
                            selected)) {
        st.selected_adev_index = i;
      }
      if (selected) {
        ImGui::SetItemDefaultFocus();
      }
    }
    ImGui::EndCombo();
  }

  const std::string& col_name = adev_cols[sel];
  const auto           series   = make_allan_plot_series(table, col_name);
  const std::size_t    n_points = series ? series->tau.size() : 0;

  ImGui::Text("finite points: %zu", n_points);
  ImGui::Checkbox("log-log plot", &st.log_log);

  if (!series || n_points < 2) {
    ImGui::TextDisabled("Not enough valid points to plot (need >= 2).");
    return;
  }

  if (ImPlot::BeginPlot("##allan_deviation", ImVec2(-1.0f, 300.0f))) {
    ImPlot::SetupAxis(ImAxis_X1, "tau (s)");
    ImPlot::SetupAxis(ImAxis_Y1, col_name.c_str());
    if (st.log_log) {
      ImPlot::SetupAxisScale(ImAxis_X1, ImPlotScale_Log10);
      ImPlot::SetupAxisScale(ImAxis_Y1, ImPlotScale_Log10);
    }
    ImPlot::PlotLine("adev", series->tau.data(), series->adev.data(),
                     static_cast<int>(n_points));
    ImPlot::EndPlot();
  }
}

}  // namespace

void draw_imu_artifact_panel(const ImuArtifactSummary& imu) {
  draw_imu_result_section(imu);
  draw_noise_coefficients_section(imu);
  draw_quality_section(imu);
  draw_diagnostics_section(imu);
  draw_allan_noise_summary_section(imu);
  draw_allan_curve_preview_section(imu);
  draw_allan_deviation_plot_section(imu);
}

}  // namespace mscal::gui::workbench
