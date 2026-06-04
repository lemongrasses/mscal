// unit test for Allan plot series helpers (MSCAL_WITH_GUI builds only).

#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <string>

#include "workbench/allan_plot.hpp"
#include "workbench/artifact_bundle_loader.hpp"

namespace {

int fail(const std::string& msg) {
  std::cerr << "[fail] " << msg << '\n';
  return 1;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) {
    std::cerr << "usage: unit_allan_plot <repo_root>\n";
    return 2;
  }

  using mscal::gui::workbench::ParsedCsvTable;
  using mscal::gui::workbench::bundle_load_ok;
  using mscal::gui::workbench::find_allan_tau_column_index;
  using mscal::gui::workbench::list_allan_adev_columns;
  using mscal::gui::workbench::load_artifact_bundle_summary;
  using mscal::gui::workbench::make_allan_plot_series;

  const std::filesystem::path imu_dir =
      std::filesystem::path(argv[1]) /
      "examples/artifacts/imu_calibrate_minimal";

  const auto bundle = load_artifact_bundle_summary(imu_dir);
  if (!bundle_load_ok(bundle) || !bundle.imu) {
    return fail("failed to load imu sample bundle");
  }

  const auto& table = bundle.imu->allan_curve.allan_curve;
  const auto  cols  = list_allan_adev_columns(table);
  if (cols.size() != 6) {
    return fail("expected 6 ADEV columns");
  }

  const auto tau_idx = find_allan_tau_column_index(table);
  if (!tau_idx || table.columns[*tau_idx] != "tau_s") {
    return fail("expected tau_s column");
  }

  const auto series =
      make_allan_plot_series(table, "gyro_x_adev_rad_per_s");
  if (!series) {
    return fail("expected gyro_x series");
  }
  if (series->tau.size() != 23 || series->adev.size() != 23) {
    return fail("expected 23 finite plot points (NaN tail skipped)");
  }

  ParsedCsvTable empty;
  empty.columns = {"tau_s", "gyro_x_adev_rad_per_s"};
  if (make_allan_plot_series(empty, "gyro_x_adev_rad_per_s")) {
    return fail("empty table should not produce series");
  }

  ParsedCsvTable no_tau;
  no_tau.columns = {"cluster_size_m", "gyro_x_adev_rad_per_s"};
  no_tau.rows.push_back({"1", "0.001"});
  if (make_allan_plot_series(no_tau, "gyro_x_adev_rad_per_s")) {
    return fail("missing tau column should not produce series");
  }

  std::cout << "[pass] unit_allan_plot\n";
  return 0;
}
