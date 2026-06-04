// allan_plot.cpp — Allan curve plot series helpers (M5j).

#include "workbench/allan_plot.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <string>

namespace mscal::gui::workbench {
namespace {

bool cell_is_nan(const std::string& cell) {
  if (cell.empty()) {
    return true;
  }
  std::string lower = cell;
  for (char& c : lower) {
    c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  }
  return lower == "nan" || lower == "-nan" || lower == "+nan";
}

bool cell_is_finite_positive_double(const std::string& cell, double* out) {
  if (cell_is_nan(cell)) {
    return false;
  }
  try {
    const double v = std::stod(cell);
    if (!std::isfinite(v) || v <= 0.0) {
      return false;
    }
    if (out) {
      *out = v;
    }
    return true;
  } catch (const std::exception&) {
    return false;
  }
}

std::optional<std::size_t> column_index(const ParsedCsvTable& table,
                                        const std::string& name) {
  for (std::size_t i = 0; i < table.columns.size(); ++i) {
    if (table.columns[i] == name) {
      return i;
    }
  }
  return std::nullopt;
}

}  // namespace

std::vector<std::string> list_allan_adev_columns(const ParsedCsvTable& table) {
  std::vector<std::string> out;
  for (const auto& col : table.columns) {
    if (col.find("adev") != std::string::npos) {
      out.push_back(col);
    }
  }
  return out;
}

std::optional<std::size_t> find_allan_tau_column_index(
    const ParsedCsvTable& table) {
  if (auto idx = column_index(table, "tau_s")) {
    return idx;
  }
  return column_index(table, "tau");
}

std::optional<AllanPlotSeries> make_allan_plot_series(
    const ParsedCsvTable& table, const std::string& adev_column) {
  const auto tau_idx = find_allan_tau_column_index(table);
  const auto adev_idx = column_index(table, adev_column);
  if (!tau_idx || !adev_idx) {
    return std::nullopt;
  }

  AllanPlotSeries series;
  series.tau.reserve(table.rows.size());
  series.adev.reserve(table.rows.size());

  for (const auto& row : table.rows) {
    if (*tau_idx >= row.size() || *adev_idx >= row.size()) {
      continue;
    }
    double tau = 0.0;
    double adev = 0.0;
    if (!cell_is_finite_positive_double(row[*tau_idx], &tau) ||
        !cell_is_finite_positive_double(row[*adev_idx], &adev)) {
      continue;
    }
    series.tau.push_back(tau);
    series.adev.push_back(adev);
  }

  if (series.tau.empty()) {
    return std::nullopt;
  }
  return series;
}

}  // namespace mscal::gui::workbench
