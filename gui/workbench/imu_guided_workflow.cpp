#include "workbench/imu_guided_workflow.hpp"

#include "workbench/camera_guided_workflow.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <optional>
#include <sstream>
#include <unordered_set>

namespace mscal::gui::workbench {
namespace {

struct ParsedCsv {
  std::vector<std::string>              headers;
  std::vector<std::vector<std::string>> rows;
  std::string                           error;
};

std::string trim(const std::string& value) {
  const auto first = value.find_first_not_of(" \t\r\n");
  if (first == std::string::npos) return {};
  const auto last = value.find_last_not_of(" \t\r\n");
  return value.substr(first, last - first + 1);
}

std::vector<std::string> split_row(const std::string& line, char delimiter) {
  std::vector<std::string> out;
  std::stringstream stream(line);
  std::string cell;
  while (std::getline(stream, cell, delimiter)) {
    out.push_back(trim(cell));
  }
  if (!line.empty() && line.back() == delimiter) out.emplace_back();
  return out;
}

ParsedCsv read_csv(const std::string& path) {
  ParsedCsv out;
  std::ifstream input(path);
  if (!input) {
    out.error = "Cannot open IMU CSV: " + path;
    return out;
  }
  std::string line;
  while (std::getline(input, line)) {
    if (line.empty() || line.front() == '#') continue;
    if (line.find(',') == std::string::npos) {
      out.error =
          "Only comma-delimited IMU CSV files are supported by the current CLI.";
      return out;
    }
    out.headers = split_row(line, ',');
    break;
  }
  if (out.headers.empty()) {
    out.error = "IMU CSV has no header.";
    return out;
  }
  while (std::getline(input, line)) {
    if (line.empty() || line.front() == '#') continue;
    out.rows.push_back(split_row(line, ','));
  }
  return out;
}

std::string normalized_name(const std::string& value) {
  std::string out;
  for (const char raw : value) {
    const auto c = static_cast<unsigned char>(raw);
    if (std::isalnum(c)) {
      out.push_back(static_cast<char>(std::tolower(c)));
    }
  }
  return out;
}

std::string suggest(const std::vector<std::string>& headers,
                    const std::vector<std::string>& aliases) {
  for (const auto& alias : aliases) {
    const std::string wanted = normalized_name(alias);
    for (const auto& header : headers) {
      if (normalized_name(header) == wanted) return header;
    }
  }
  return {};
}

GuidedImuColumnMapping suggest_columns(
    const std::vector<std::string>& headers) {
  GuidedImuColumnMapping out;
  out.timestamp =
      suggest(headers, {"timestamp", "timestamp_ns", "stamp_ns", "stamp_us",
                        "stamp_ms", "time_s", "time", "stamp", "t"});
  out.gyro_x = suggest(headers, {"gyro_x", "wx", "angular_velocity_x",
                                 "angularvelocityx", "gyr_x"});
  out.gyro_y = suggest(headers, {"gyro_y", "wy", "angular_velocity_y",
                                 "angularvelocityy", "gyr_y"});
  out.gyro_z = suggest(headers, {"gyro_z", "wz", "angular_velocity_z",
                                 "angularvelocityz", "gyr_z"});
  out.accel_x = suggest(headers, {"accel_x", "ax", "linear_acceleration_x",
                                  "linearaccelerationx", "acc_x"});
  out.accel_y = suggest(headers, {"accel_y", "ay", "linear_acceleration_y",
                                  "linearaccelerationy", "acc_y"});
  out.accel_z = suggest(headers, {"accel_z", "az", "linear_acceleration_z",
                                  "linearaccelerationz", "acc_z"});
  return out;
}

std::optional<std::size_t> column_index(
    const std::vector<std::string>& headers, const std::string& name) {
  for (std::size_t i = 0; i < headers.size(); ++i) {
    if (headers[i] == name) return i;
  }
  return std::nullopt;
}

bool parse_finite(const std::string& text, double* value) {
  try {
    std::size_t used = 0;
    *value = std::stod(text, &used);
    return used == text.size() && std::isfinite(*value);
  } catch (...) {
    return false;
  }
}

std::string infer_time_unit(const std::string& header,
                            const std::vector<double>& timestamps) {
  const std::string name = normalized_name(header);
  if (name.find("nanosecond") != std::string::npos ||
      (name.size() >= 2 && name.substr(name.size() - 2) == "ns")) {
    return "ns";
  }
  if (name.find("microsecond") != std::string::npos ||
      (name.size() >= 2 && name.substr(name.size() - 2) == "us")) {
    return "us";
  }
  if (name.find("millisecond") != std::string::npos ||
      (name.size() >= 2 && name.substr(name.size() - 2) == "ms")) {
    return "ms";
  }
  if (name == "times" || name == "seconds" || name == "timestampseconds") {
    return "s";
  }
  if (timestamps.empty()) return {};
  std::vector<double> values;
  values.reserve(timestamps.size());
  for (const double value : timestamps) values.push_back(std::fabs(value));
  const auto mid = values.begin() +
                   static_cast<std::ptrdiff_t>(values.size() / 2);
  std::nth_element(values.begin(), mid, values.end());
  if (*mid >= 1.0e17) return "ns";
  if (*mid >= 1.0e14) return "us";
  if (*mid >= 1.0e11) return "ms";
  return "s";
}

double seconds_scale(const std::string& unit) {
  if (unit == "s") return 1.0;
  if (unit == "ms") return 1.0e-3;
  if (unit == "us") return 1.0e-6;
  if (unit == "ns") return 1.0e-9;
  return 0.0;
}

bool plausible_rate(double rate) {
  return std::isfinite(rate) && rate >= 0.1 && rate <= 100000.0;
}

struct ValidatedCsv {
  GuidedImuInspection inspection;
  ParsedCsv            csv;
  std::array<std::size_t, 7> indices{};
  std::vector<double> timestamps;
  std::string          effective_time_unit;
};

ValidatedCsv validate(const GuidedImuWorkflowState& state) {
  ValidatedCsv out;
  out.csv = read_csv(state.raw_csv_path);
  out.inspection.headers = out.csv.headers;
  out.inspection.suggestions = suggest_columns(out.csv.headers);
  if (!out.csv.error.empty()) {
    out.inspection.errors.push_back(out.csv.error);
    return out;
  }
  if (state.sensor_id.empty()) {
    out.inspection.errors.emplace_back("Sensor identifier is required.");
  }
  if (state.gyro_unit != "rad/s") {
    out.inspection.errors.emplace_back(
        "The current CLI accepts gyroscope input in rad/s only.");
  }
  if (state.accel_unit != "m/s2") {
    out.inspection.errors.emplace_back(
        "The current CLI accepts accelerometer input in m/s2 only.");
  }
  if (state.timestamp_unit != "auto" &&
      seconds_scale(state.timestamp_unit) == 0.0) {
    out.inspection.errors.emplace_back("Unsupported timestamp unit.");
  }
  if (state.manual_sample_rate &&
      (!std::isfinite(state.sample_rate_hz) || state.sample_rate_hz <= 0.0)) {
    out.inspection.errors.emplace_back(
        "Manual sample-rate override must be positive.");
  }

  const std::array<std::string, 7> names = {
      state.columns.timestamp, state.columns.gyro_x, state.columns.gyro_y,
      state.columns.gyro_z, state.columns.accel_x, state.columns.accel_y,
      state.columns.accel_z};
  std::unordered_set<std::string> unique;
  bool have_indices = true;
  for (std::size_t i = 0; i < names.size(); ++i) {
    if (names[i].empty()) {
      out.inspection.errors.emplace_back("All seven column mappings are required.");
      have_indices = false;
      break;
    }
    if (!unique.insert(names[i]).second) {
      out.inspection.errors.emplace_back(
          "Timestamp, gyroscope, and accelerometer columns must be distinct.");
      have_indices = false;
      break;
    }
    const auto index = column_index(out.csv.headers, names[i]);
    if (!index) {
      out.inspection.errors.push_back("Mapped column not found: " + names[i]);
      have_indices = false;
      continue;
    }
    out.indices[i] = *index;
  }
  if (!have_indices) return out;
  if (out.csv.rows.size() < 32) {
    out.inspection.errors.emplace_back(
        "At least 32 IMU samples are required for Allan calibration.");
  }
  if (out.csv.rows.size() < 2) {
    return out;
  }

  out.timestamps.reserve(out.csv.rows.size());
  double previous = -std::numeric_limits<double>::infinity();
  for (std::size_t row_index = 0; row_index < out.csv.rows.size(); ++row_index) {
    const auto& row = out.csv.rows[row_index];
    for (std::size_t i = 0; i < out.indices.size(); ++i) {
      if (out.indices[i] >= row.size()) {
        out.inspection.errors.push_back(
            "CSV row " + std::to_string(row_index + 2) +
            " has fewer columns than the header.");
        return out;
      }
      double value = 0.0;
      if (!parse_finite(row[out.indices[i]], &value)) {
        out.inspection.errors.push_back(
            "CSV row " + std::to_string(row_index + 2) +
            " contains a non-finite or non-numeric mapped value.");
        return out;
      }
      if (i == 0) {
        if (!(value > previous)) {
          out.inspection.errors.emplace_back(
              "Timestamps must be finite and strictly monotonic.");
          return out;
        }
        previous = value;
        out.timestamps.push_back(value);
      }
    }
  }

  out.effective_time_unit =
      state.timestamp_unit == "auto"
          ? infer_time_unit(state.columns.timestamp, out.timestamps)
          : state.timestamp_unit;
  out.inspection.inferred_timestamp_unit = out.effective_time_unit;
  const double scale = seconds_scale(out.effective_time_unit);
  if (scale == 0.0) {
    out.inspection.errors.emplace_back(
        "Timestamp unit could not be inferred reliably; select it manually.");
    return out;
  }
  std::vector<double> dts;
  dts.reserve(out.timestamps.size() - 1);
  for (std::size_t i = 1; i < out.timestamps.size(); ++i) {
    dts.push_back((out.timestamps[i] - out.timestamps[i - 1]) * scale);
  }
  const auto mid =
      dts.begin() + static_cast<std::ptrdiff_t>(dts.size() / 2);
  std::nth_element(dts.begin(), mid, dts.end());
  const double rate = *mid > 0.0 ? 1.0 / *mid : 0.0;
  out.inspection.inferred_sample_rate_hz = rate;
  if (!plausible_rate(rate)) {
    out.inspection.errors.emplace_back(
        "Inferred sample rate is not finite or plausible.");
  }
  if (state.manual_sample_rate && !plausible_rate(state.sample_rate_hz)) {
    out.inspection.errors.emplace_back(
        "Manual sample-rate override is outside the supported 0.1-100000 Hz range.");
  }
  out.inspection.sample_count = out.csv.rows.size();
  out.inspection.ok = out.inspection.errors.empty();
  return out;
}

bool adapter_recognizes(const GuidedImuWorkflowState& state) {
  const auto role = [](const std::string& name,
                       std::initializer_list<const char*> aliases) {
    std::string lower;
    for (const char raw : name) {
      const auto c = static_cast<unsigned char>(raw);
      lower.push_back(static_cast<char>(std::tolower(c)));
    }
    for (const char* alias : aliases) {
      if (lower == alias) return true;
    }
    return false;
  };
  return role(state.columns.timestamp,
              {"t", "timestamp", "time", "time_s", "timestamp_ns"}) &&
         role(state.columns.gyro_x, {"wx", "gyro_x"}) &&
         role(state.columns.gyro_y, {"wy", "gyro_y"}) &&
         role(state.columns.gyro_z, {"wz", "gyro_z"}) &&
         role(state.columns.accel_x, {"ax", "accel_x"}) &&
         role(state.columns.accel_y, {"ay", "accel_y"}) &&
         role(state.columns.accel_z, {"az", "accel_z"});
}

}  // namespace

ManagedImuWorkspace managed_imu_workspace(const std::string& session_name) {
  ManagedImuWorkspace out;
  out.root = managed_session_root(session_name);
  out.imu = out.root / "imu";
  out.normalized_input = out.imu / "guided_input.csv";
  out.calibration = out.imu / "calibration";
  out.reports = out.root / "reports";
  out.recording = out.imu / "recording";
  return out;
}

GuidedImuInspection inspect_guided_imu_csv(
    const GuidedImuWorkflowState& state) {
  return validate(state).inspection;
}

GuidedImuPreparation prepare_guided_imu_workspace(
    const GuidedImuWorkflowState& state) {
  GuidedImuPreparation out;
  out.workspace = managed_imu_workspace(state.session_name);
  auto validated = validate(state);
  if (!validated.inspection.ok) {
    out.error = validated.inspection.errors.empty()
                    ? "Guided IMU configuration is invalid."
                    : validated.inspection.errors.front();
    return out;
  }
  std::error_code ec;
  for (const auto& path :
       {out.workspace.imu, out.workspace.calibration, out.workspace.reports}) {
    std::filesystem::create_directories(path, ec);
    if (ec) {
      out.error = "Cannot create managed IMU workspace: " + ec.message();
      return out;
    }
  }
  out.output_dir = state.use_calibration_output_override
                       ? state.calibration_output_override
                       : out.workspace.calibration.string();
  if (out.output_dir.empty()) {
    out.error = "Advanced calibration output override is empty.";
    return out;
  }

  const bool can_use_source =
      adapter_recognizes(state) && state.timestamp_unit == "auto" &&
      state.gyro_unit == "rad/s" && state.accel_unit == "m/s2" &&
      !state.manual_sample_rate;
  if (can_use_source) {
    out.input_path = state.raw_csv_path;
  } else {
    std::ofstream generated(out.workspace.normalized_input);
    if (!generated) {
      out.error = "Cannot write normalized guided IMU CSV.";
      return out;
    }
    generated << "time_s,wx,wy,wz,ax,ay,az\n";
    generated << std::setprecision(17);
    const double scale = seconds_scale(validated.effective_time_unit);
    const double first_seconds = validated.timestamps.front() * scale;
    for (std::size_t row_index = 0; row_index < validated.csv.rows.size();
         ++row_index) {
      const auto& row = validated.csv.rows[row_index];
      const double time_s =
          state.manual_sample_rate
              ? first_seconds +
                    static_cast<double>(row_index) / state.sample_rate_hz
              : validated.timestamps[row_index] * scale;
      generated << time_s;
      for (std::size_t i = 1; i < validated.indices.size(); ++i) {
        generated << ',' << row[validated.indices[i]];
      }
      generated << '\n';
    }
    if (!generated.good()) {
      out.error = "Cannot finish normalized guided IMU CSV.";
      return out;
    }
    out.input_path = out.workspace.normalized_input.string();
    out.generated_input = true;
  }
  out.effective_sample_rate_hz =
      state.manual_sample_rate
          ? state.sample_rate_hz
          : validated.inspection.inferred_sample_rate_hz;
  out.ok = true;
  return out;
}

}  // namespace mscal::gui::workbench
