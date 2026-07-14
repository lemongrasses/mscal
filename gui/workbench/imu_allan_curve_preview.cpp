// imu_allan_curve_preview.cpp — IMU Allan curve review panel (M6i3).

#include "workbench/imu_allan_curve_preview.hpp"

#include "workbench/ui_util.hpp"

#include <yaml-cpp/yaml.h>
#include <imgui.h>
#include <implot.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <limits>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

namespace mscal::gui::workbench {
namespace {

ImuAllanCurvePreviewState& curve_state() {
  static ImuAllanCurvePreviewState s;
  return s;
}

// ---------------------------------------------------------------------------
// Minimal CSV reader
// ---------------------------------------------------------------------------

std::vector<std::string> split_csv_row(const std::string& line) {
  std::vector<std::string> cells;
  std::stringstream ss(line);
  std::string cell;
  while (std::getline(ss, cell, ',')) {
    const auto a = cell.find_first_not_of(" \t\r\n");
    if (a == std::string::npos) { cells.emplace_back(); continue; }
    const auto b = cell.find_last_not_of(" \t\r\n");
    cells.push_back(cell.substr(a, b - a + 1));
  }
  return cells;
}

struct CsvTable {
  std::vector<std::string>              columns;
  std::vector<std::vector<std::string>> rows;
};

CsvTable read_csv(const std::string& path, std::string* err) {
  CsvTable t;
  std::ifstream in(path);
  if (!in) { if (err) *err = "Cannot open: " + path; return t; }
  std::string line;
  if (!std::getline(in, line)) return t;
  t.columns = split_csv_row(line);
  while (std::getline(in, line)) {
    if (line.empty() || line == "\r") continue;
    t.rows.push_back(split_csv_row(line));
  }
  return t;
}

// find_col must be declared before safe_cell.
std::optional<std::size_t> find_col(const std::vector<std::string>& cols,
                                    const char* name);

double safe_cell(const std::vector<std::string>& row,
                 std::optional<std::size_t> idx) {
  if (!idx || *idx >= row.size()) return std::numeric_limits<double>::quiet_NaN();
  try {
    return std::stod(row[*idx]);
  } catch (...) {
    return std::numeric_limits<double>::quiet_NaN();
  }
}

std::optional<std::size_t> find_col(const std::vector<std::string>& cols,
                                    const char* name) {
  for (std::size_t i = 0; i < cols.size(); ++i) {
    if (cols[i] == name) return i;
  }
  return std::nullopt;
}

// ---------------------------------------------------------------------------
// Allan curve CSV loading
// ---------------------------------------------------------------------------

struct AllanLoadResult {
  bool ok = false;
  std::string error;
  std::vector<ImuAllanCurveSample> curves;
  std::size_t row_count = 0;
  double min_tau_s = 0.0;
  double max_tau_s = 0.0;
};

AllanLoadResult load_allan_curve_csv(const std::string& path) {
  AllanLoadResult out;
  std::string csv_err;
  const auto t = read_csv(path, &csv_err);
  if (!csv_err.empty()) { out.error = csv_err; return out; }

  const auto tau_idx = find_col(t.columns, "tau_s");
  const auto gx_idx  = find_col(t.columns, "gyro_x_adev_rad_per_s");
  const auto gy_idx  = find_col(t.columns, "gyro_y_adev_rad_per_s");
  const auto gz_idx  = find_col(t.columns, "gyro_z_adev_rad_per_s");
  const auto ax_idx  = find_col(t.columns, "accel_x_adev_m_per_s2");
  const auto ay_idx  = find_col(t.columns, "accel_y_adev_m_per_s2");
  const auto az_idx  = find_col(t.columns, "accel_z_adev_m_per_s2");

  if (!tau_idx) { out.error = "Missing tau_s column in allan_curve.csv"; return out; }
  if (!gx_idx || !gy_idx || !gz_idx || !ax_idx || !ay_idx || !az_idx) {
    out.error = "Missing adev columns in allan_curve.csv";
    return out;
  }

  double mn = std::numeric_limits<double>::max();
  double mx = std::numeric_limits<double>::lowest();

  for (const auto& row : t.rows) {
    const double tau = safe_cell(row, tau_idx);
    if (!std::isfinite(tau) || tau <= 0.0) continue;
    ImuAllanCurveSample s;
    s.tau_s   = tau;
    s.gyro_x  = safe_cell(row, gx_idx);
    s.gyro_y  = safe_cell(row, gy_idx);
    s.gyro_z  = safe_cell(row, gz_idx);
    s.accel_x = safe_cell(row, ax_idx);
    s.accel_y = safe_cell(row, ay_idx);
    s.accel_z = safe_cell(row, az_idx);
    out.curves.push_back(s);
    mn = std::min(mn, tau);
    mx = std::max(mx, tau);
  }

  if (out.curves.empty()) { out.error = "No valid rows in allan_curve.csv"; return out; }
  out.row_count = out.curves.size();
  out.min_tau_s = mn;
  out.max_tau_s = mx;
  out.ok = true;
  return out;
}

// ---------------------------------------------------------------------------
// Noise summary — CSV (imu-calibrate: allan_noise_summary.csv)
// CSV columns: sensor_type, axis, random_walk (=N/noise density),
//              rate_random_walk (=K/random walk), bias_instability (=B)
// ---------------------------------------------------------------------------

const char* kNoiseDensity    = "noise density";
const char* kRandomWalk      = "random walk";
const char* kBiasInstability = "bias instability";

std::vector<ImuNoiseSummaryValue> parse_noise_summary_csv(
    const std::string& path) {
  std::vector<ImuNoiseSummaryValue> out;
  const auto t = read_csv(path, nullptr);
  if (t.columns.empty()) return out;

  const auto type_idx = find_col(t.columns, "sensor_type");
  const auto axis_idx = find_col(t.columns, "axis");
  const auto nd_idx   = find_col(t.columns, "random_walk");
  const auto rw_idx   = find_col(t.columns, "rate_random_walk");
  const auto bi_idx   = find_col(t.columns, "bias_instability");

  if (!type_idx || !axis_idx) return out;

  for (const auto& row : t.rows) {
    if (*type_idx >= row.size() || *axis_idx >= row.size()) continue;
    const std::string label = row[*type_idx] + " " + row[*axis_idx];

    const auto push = [&](const char* name, std::optional<std::size_t> idx) {
      const double v = safe_cell(row, idx);
      if (std::isfinite(v)) {
        ImuNoiseSummaryValue nsv;
        nsv.name  = name;
        nsv.axis  = label;
        nsv.value = v;
        nsv.valid = true;
        out.push_back(std::move(nsv));
      }
    };
    push(kNoiseDensity,    nd_idx);
    push(kRandomWalk,      rw_idx);
    push(kBiasInstability, bi_idx);
  }
  return out;
}

// ---------------------------------------------------------------------------
// Noise summary — YAML (imu-allan-debug: allan_noise_summary.yaml)
// Keys per axis: N_raw (noise density), K_raw (random walk), B_raw (bias instability)
// ---------------------------------------------------------------------------

std::vector<ImuNoiseSummaryValue> parse_noise_summary_yaml(
    const std::string& path) {
  std::vector<ImuNoiseSummaryValue> out;
  YAML::Node root;
  try { root = YAML::LoadFile(path); } catch (const YAML::Exception&) { return out; }

  struct AxisSpec { const char* key; const char* label; };
  const AxisSpec axes[] = {
      {"gyro_x",  "gyro x"},  {"gyro_y",  "gyro y"},  {"gyro_z",  "gyro z"},
      {"accel_x", "accel x"}, {"accel_y", "accel y"}, {"accel_z", "accel z"},
  };

  for (const auto& sp : axes) {
    const YAML::Node ax = root[sp.key];
    if (!ax || !ax.IsMap()) continue;

    const auto get_d = [&](const char* k) -> std::optional<double> {
      if (!ax[k]) return std::nullopt;
      try {
        const double v = ax[k].as<double>();
        return std::isfinite(v) ? std::make_optional(v) : std::nullopt;
      } catch (const YAML::Exception&) { return std::nullopt; }
    };
    const auto get_s = [&](const char* k) -> std::string {
      if (!ax[k]) return "";
      try { return ax[k].as<std::string>(); } catch (...) { return ""; }
    };

    const auto push_yaml = [&](const char* name, const char* val_key,
                                const char* unit_key) {
      if (const auto v = get_d(val_key)) {
        ImuNoiseSummaryValue nsv;
        nsv.name  = name;
        nsv.axis  = sp.label;
        nsv.value = *v;
        nsv.unit  = get_s(unit_key);
        nsv.valid = true;
        out.push_back(std::move(nsv));
      }
    };
    // N_raw = noise density (angle/velocity random walk, slope -1/2)
    push_yaml(kNoiseDensity,    "N_raw", "N_unit_raw");
    // K_raw = random walk (rate random walk, slope +1/2)
    push_yaml(kRandomWalk,      "K_raw", "K_unit_raw");
    // B_raw = bias instability (slope ~0 at minimum)
    push_yaml(kBiasInstability, "B_raw", "B_unit_raw");
  }
  return out;
}

// ---------------------------------------------------------------------------
// Load trigger
// ---------------------------------------------------------------------------

void trigger_load() {
  auto& st = curve_state();
  st.loaded = false;
  st.status_message.clear();
  st.error_message.clear();
  st.load_warnings.clear();
  st.curves.clear();
  st.noise_summary.clear();
  st.row_count = 0;
  st.min_tau_s = 0.0;
  st.max_tau_s = 0.0;

  // Normalize the artifact directory (expand "~", resolve relative).
  std::string art_dir(st.artifact_dir_input);
  if (!art_dir.empty()) {
    std::string norm_error;
    const std::string norm =
        normalized_picker_path(st.artifact_dir_input, &norm_error);
    if (!norm_error.empty()) {
      st.error_message = "Artifact dir error: " + norm_error;
      return;
    }
    art_dir = norm;
  }

  const std::string curve_path =
      st.allan_curve_path_input[0] != '\0'
          ? std::string(st.allan_curve_path_input)
          : art_dir + "/allan_curve.csv";

  std::string summary_path;
  if (st.noise_summary_path_input[0] != '\0') {
    summary_path = st.noise_summary_path_input;
  } else {
    const std::string csv_p  = art_dir + "/allan_noise_summary.csv";
    const std::string yaml_p = art_dir + "/allan_noise_summary.yaml";
    if (std::filesystem::is_regular_file(csv_p)) {
      summary_path = csv_p;
    } else if (std::filesystem::is_regular_file(yaml_p)) {
      summary_path = yaml_p;
    }
  }

  const auto r = load_allan_curve_csv(curve_path);
  if (!r.ok) { st.error_message = r.error; return; }

  st.curves          = r.curves;
  st.row_count       = r.row_count;
  st.min_tau_s       = r.min_tau_s;
  st.max_tau_s       = r.max_tau_s;
  st.curve_unit_gyro  = "rad/s";
  st.curve_unit_accel = "m/s\xc2\xb2";

  if (!summary_path.empty()) {
    const bool is_yaml = summary_path.size() >= 5 &&
        summary_path.substr(summary_path.size() - 5) == ".yaml";
    st.noise_summary = is_yaml
        ? parse_noise_summary_yaml(summary_path)
        : parse_noise_summary_csv(summary_path);
    if (st.noise_summary.empty()) {
      st.load_warnings = "Noise summary file found but empty.";
    }
  } else {
    st.load_warnings =
        "No allan_noise_summary.csv or .yaml found in artifact directory.";
  }

  st.loaded = true;
  char buf[256];
  std::snprintf(buf, sizeof(buf), "Loaded %zu rows, tau [%.4f, %.4f] s",
                st.row_count, st.min_tau_s, st.max_tau_s);
  st.status_message = buf;
}

// ---------------------------------------------------------------------------
// UI sections
// ---------------------------------------------------------------------------

void draw_allan_artifact_source_section() {
  auto& st = curve_state();
  ImGui::SeparatorText("6. Results / Export");
  if (st.loaded) {
    ImGui::TextDisabled(
        "Allan curves and noise summary loaded automatically.");
  }
  if (!ImGui::CollapsingHeader("Advanced / Import Existing Results")) {
    return;
  }

  {
    PathPickerOptions opt;
    opt.mode             = PathPickerMode::SelectFolder;
    opt.require_existing = true;
    draw_path_picker_row("Artifact Dir", st.artifact_dir_input,
                         sizeof(st.artifact_dir_input), opt);
  }
  if (draw_action_button(
          "Load Allan Artifacts",
          st.artifact_dir_input[0] != '\0' ||
              st.allan_curve_path_input[0] != '\0',
          "Enter or browse an Allan artifact directory first.")) {
    if (st.artifact_dir_input[0] != '\0' &&
        st.allan_curve_path_input[0] == '\0') {
      std::snprintf(st.allan_curve_path_input,
                    sizeof(st.allan_curve_path_input), "%s/allan_curve.csv",
                    st.artifact_dir_input);
    }
    trigger_load();
  }
  ImGui::SameLine();
  if (ImGui::Button("Clear##ac")) {
    st = ImuAllanCurvePreviewState{};
  }

  ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x);
  ImGui::InputText("allan_curve.csv##ac_csv", st.allan_curve_path_input,
                   sizeof(st.allan_curve_path_input));

  ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x);
  ImGui::InputText("noise summary (optional)##ac_ns",
                   st.noise_summary_path_input,
                   sizeof(st.noise_summary_path_input));

  if (!st.error_message.empty()) {
    ImGui::TextColored({1.0f, 0.4f, 0.4f, 1.0f}, "%s",
                       st.error_message.c_str());
  }
  if (!st.status_message.empty()) {
    ImGui::TextColored({0.4f, 1.0f, 0.5f, 1.0f}, "%s",
                       st.status_message.c_str());
  }
  if (!st.load_warnings.empty()) {
    ImGui::TextColored({1.0f, 0.8f, 0.3f, 1.0f}, "%s",
                       st.load_warnings.c_str());
  }
}

void draw_gyroscope_allan_deviation_section() {
  const auto& st = curve_state();
  if (!st.loaded || st.curves.empty()) return;

  ImGui::SeparatorText("Gyroscope Allan Deviation");

  const std::size_t n = st.curves.size();

  static std::vector<double> dtau, dgx, dgy, dgz;
  static std::size_t last_n_gyro = 0;
  if (n != last_n_gyro) {
    dtau.resize(n); dgx.resize(n); dgy.resize(n); dgz.resize(n);
    for (std::size_t i = 0; i < n; ++i) {
      dtau[i] = st.curves[i].tau_s;
      dgx[i]  = st.curves[i].gyro_x;
      dgy[i]  = st.curves[i].gyro_y;
      dgz[i]  = st.curves[i].gyro_z;
    }
    last_n_gyro = n;
  }
  const int ni = static_cast<int>(n);

  if (ImPlot::BeginPlot("##gyro_allan_dev", ImVec2(-1.0f, 220.0f))) {
    ImPlot::SetupAxes("tau (s)", "rad/s", 0, 0);
    ImPlot::SetupAxisScale(ImAxis_X1, ImPlotScale_Log10);
    ImPlot::SetupAxisScale(ImAxis_Y1, ImPlotScale_Log10);
    ImPlot::PlotLine("gyro x", dtau.data(), dgx.data(), ni);
    ImPlot::PlotLine("gyro y", dtau.data(), dgy.data(), ni);
    ImPlot::PlotLine("gyro z", dtau.data(), dgz.data(), ni);
    ImPlot::EndPlot();
  }
}

void draw_accelerometer_allan_deviation_section() {
  const auto& st = curve_state();
  if (!st.loaded || st.curves.empty()) return;

  ImGui::SeparatorText("Accelerometer Allan Deviation");

  const std::size_t n = st.curves.size();

  static std::vector<double> dtau_a, dax, day, daz;
  static std::size_t last_n_accel = 0;
  if (n != last_n_accel) {
    dtau_a.resize(n); dax.resize(n); day.resize(n); daz.resize(n);
    for (std::size_t i = 0; i < n; ++i) {
      dtau_a[i] = st.curves[i].tau_s;
      dax[i]    = st.curves[i].accel_x;
      day[i]    = st.curves[i].accel_y;
      daz[i]    = st.curves[i].accel_z;
    }
    last_n_accel = n;
  }
  const int ni = static_cast<int>(n);

  if (ImPlot::BeginPlot("##accel_allan_dev", ImVec2(-1.0f, 220.0f))) {
    ImPlot::SetupAxes("tau (s)", "m/s\xc2\xb2", 0, 0);
    ImPlot::SetupAxisScale(ImAxis_X1, ImPlotScale_Log10);
    ImPlot::SetupAxisScale(ImAxis_Y1, ImPlotScale_Log10);
    ImPlot::PlotLine("accel x", dtau_a.data(), dax.data(), ni);
    ImPlot::PlotLine("accel y", dtau_a.data(), day.data(), ni);
    ImPlot::PlotLine("accel z", dtau_a.data(), daz.data(), ni);
    ImPlot::EndPlot();
  }
}

void draw_noise_summary_section() {
  const auto& st = curve_state();
  if (!st.loaded) return;
  if (st.noise_summary.empty()) return;

  ImGui::SeparatorText("Noise Summary");
  ImGui::TextDisabled(
      "noise density = N (slope -1/2)  |  "
      "random walk = K (slope +1/2)  |  "
      "bias instability = B (minimum)");

  if (ImGui::BeginTable("##noise_summary_tbl", 4,
                         ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg |
                             ImGuiTableFlags_SizingFixedFit)) {
    ImGui::TableSetupColumn("parameter");
    ImGui::TableSetupColumn("axis");
    ImGui::TableSetupColumn("value");
    ImGui::TableSetupColumn("unit");
    ImGui::TableHeadersRow();

    for (const auto& v : st.noise_summary) {
      if (!v.valid) continue;
      ImGui::TableNextRow();
      ImGui::TableSetColumnIndex(0); ImGui::TextUnformatted(v.name.c_str());
      ImGui::TableSetColumnIndex(1); ImGui::TextUnformatted(v.axis.c_str());
      ImGui::TableSetColumnIndex(2); ImGui::Text("%.6g", v.value);
      ImGui::TableSetColumnIndex(3);
      ImGui::TextUnformatted(v.unit.empty() ? "-" : v.unit.c_str());
    }
    ImGui::EndTable();
  }
}

}  // namespace

// ---------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------

void draw_imu_allan_curve_preview_panel() {
  draw_allan_artifact_source_section();
  draw_gyroscope_allan_deviation_section();
  draw_accelerometer_allan_deviation_section();
  draw_noise_summary_section();
}

// M6j5 split renderers: loader controls and plot/review sections can be
// placed in different layout columns.
void draw_imu_allan_artifact_source_section() {
  draw_allan_artifact_source_section();
}

void draw_imu_allan_review_sections() {
  if (curve_state().loaded) {
    ImGui::SeparatorText("Allan Curve Review");
  }
  draw_gyroscope_allan_deviation_section();
  draw_accelerometer_allan_deviation_section();
  draw_noise_summary_section();
}

const ImuAllanCurvePreviewState* get_imu_allan_curve_preview_state() {
  return &curve_state();
}

bool trigger_imu_allan_load_from_dir(const std::string& artifact_dir) {
  auto& st = curve_state();
  std::snprintf(st.artifact_dir_input, sizeof(st.artifact_dir_input),
                "%s", artifact_dir.c_str());
  st.allan_curve_path_input[0]  = '\0';  // auto-fill from artifact_dir
  st.noise_summary_path_input[0] = '\0';
  trigger_load();
  return st.loaded;
}

ImuAllanSmokeResult smoke_load_imu_allan(const char* artifact_dir) {
  ImuAllanSmokeResult out;
  if (!artifact_dir || artifact_dir[0] == '\0') {
    out.error = "artifact_dir is empty";
    return out;
  }

  const std::string dir(artifact_dir);
  const std::string curve_path = dir + "/allan_curve.csv";

  const auto r = load_allan_curve_csv(curve_path);
  if (!r.ok) { out.error = r.error; return out; }

  out.ok        = true;
  out.row_count = r.row_count;
  out.min_tau_s = r.min_tau_s;
  out.max_tau_s = r.max_tau_s;

  const std::string csv_p  = dir + "/allan_noise_summary.csv";
  const std::string yaml_p = dir + "/allan_noise_summary.yaml";
  if (std::filesystem::is_regular_file(csv_p)) {
    out.noise_summary_count = parse_noise_summary_csv(csv_p).size();
  } else if (std::filesystem::is_regular_file(yaml_p)) {
    out.noise_summary_count = parse_noise_summary_yaml(yaml_p).size();
  }

  return out;
}

}  // namespace mscal::gui::workbench
