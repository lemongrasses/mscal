// allan_plot.hpp — Allan curve plot series helpers (M5j, no ImPlot).
#pragma once

#include "workbench/artifact_bundle_model.hpp"

#include <optional>
#include <string>
#include <vector>

namespace mscal::gui::workbench {

struct AllanPlotSeries {
  std::vector<double> tau;
  std::vector<double> adev;
};

/// Column names containing "adev" (preserves CSV order).
std::vector<std::string> list_allan_adev_columns(const ParsedCsvTable& table);

/// Index of tau_s, else tau; empty if not found.
std::optional<std::size_t> find_allan_tau_column_index(
    const ParsedCsvTable& table);

/// Build plot points for one ADEV column; skips tau<=0, adev<=0, NaN/non-finite.
std::optional<AllanPlotSeries> make_allan_plot_series(
    const ParsedCsvTable& table, const std::string& adev_column);

}  // namespace mscal::gui::workbench
