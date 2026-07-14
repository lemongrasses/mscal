#include "check_macros.hpp"

#include <filesystem>
#include <fstream>
#include <string>

#include "workbench/imu_guided_workflow.hpp"

namespace fs = std::filesystem;
using namespace mscal::gui::workbench;

namespace {

void write_csv(const fs::path& path, bool custom_headers,
               bool non_monotonic = false) {
  std::ofstream out(path);
  out << (custom_headers
              ? "stamp_ms,angular_velocity_x,angular_velocity_y,"
                "angular_velocity_z,linear_acceleration_x,"
                "linear_acceleration_y,linear_acceleration_z,temperature\n"
              : "t,wx,wy,wz,ax,ay,az\n");
  for (int i = 0; i < 64; ++i) {
    const double timestamp =
        non_monotonic && i == 31 ? 29.0 : static_cast<double>(i);
    out << timestamp << ",0.1,0.2,0.3,1.0,2.0,9.8";
    if (custom_headers) out << ",25";
    out << '\n';
  }
}

}  // namespace

int main() {
  GuidedImuWorkflowState state;
  MSCAL_CHECK(state.guided_mode);
  MSCAL_CHECK(!state.show_advanced);
  MSCAL_CHECK(!state.use_calibration_output_override);

  const auto workspace = managed_imu_workspace(" IMU / guided .. ");
  MSCAL_CHECK(workspace.root == fs::path("/tmp/mscal/_IMU___guided_.._"));
  MSCAL_CHECK(workspace.calibration ==
              workspace.root / "imu" / "calibration");
  MSCAL_CHECK(workspace.reports == workspace.root / "reports");
  MSCAL_CHECK(workspace.root.string().find("/~") == std::string::npos);

  const fs::path source =
      fs::temp_directory_path() / "mscal_guided_imu_custom.csv";
  write_csv(source, true);
  state.session_name = "guided-imu-unit";
  state.raw_csv_path = source.string();

  auto inspected = inspect_guided_imu_csv(state);
  MSCAL_CHECK(!inspected.ok);
  MSCAL_CHECK(inspected.suggestions.timestamp == "stamp_ms");
  MSCAL_CHECK(inspected.suggestions.gyro_x == "angular_velocity_x");
  MSCAL_CHECK(inspected.suggestions.accel_z == "linear_acceleration_z");

  state.columns = inspected.suggestions;
  inspected = inspect_guided_imu_csv(state);
  MSCAL_CHECK(inspected.ok);
  MSCAL_CHECK(inspected.inferred_timestamp_unit == "ms");
  MSCAL_CHECK_NEAR(inspected.inferred_sample_rate_hz, 1000.0, 1e-9);
  MSCAL_CHECK_EQ(inspected.sample_count, 64U);

  const auto prepared = prepare_guided_imu_workspace(state);
  MSCAL_CHECK(prepared.ok);
  MSCAL_CHECK(prepared.generated_input);
  MSCAL_CHECK(fs::is_regular_file(prepared.input_path));
  MSCAL_CHECK(prepared.output_dir ==
              managed_imu_workspace(state.session_name).calibration.string());

  state.manual_sample_rate = true;
  state.sample_rate_hz = 200.0;
  const auto overridden = prepare_guided_imu_workspace(state);
  MSCAL_CHECK(overridden.ok);
  MSCAL_CHECK_NEAR(overridden.effective_sample_rate_hz, 200.0, 1e-12);
  state.sample_rate_hz = 0.0;
  MSCAL_CHECK(!prepare_guided_imu_workspace(state).ok);

  state.manual_sample_rate = false;
  state.columns.gyro_x = state.columns.timestamp;
  MSCAL_CHECK(!inspect_guided_imu_csv(state).ok);

  const fs::path bad =
      fs::temp_directory_path() / "mscal_guided_imu_nonmonotonic.csv";
  write_csv(bad, false, true);
  GuidedImuWorkflowState bad_state;
  bad_state.raw_csv_path = bad.string();
  MSCAL_CHECK(!inspect_guided_imu_csv(bad_state).ok);

  const fs::path header_only =
      fs::temp_directory_path() / "mscal_guided_imu_header_only.csv";
  std::ofstream(header_only) << "t,wx,wy,wz,ax,ay,az\n";
  GuidedImuWorkflowState header_only_state;
  header_only_state.raw_csv_path = header_only.string();
  MSCAL_CHECK(!inspect_guided_imu_csv(header_only_state).ok);

  const fs::path canonical =
      fs::temp_directory_path() / "mscal_guided_imu_canonical.csv";
  write_csv(canonical, false);
  GuidedImuWorkflowState canonical_state;
  canonical_state.session_name = "guided-imu-canonical-unit";
  canonical_state.raw_csv_path = canonical.string();
  const auto direct = prepare_guided_imu_workspace(canonical_state);
  MSCAL_CHECK(direct.ok);
  MSCAL_CHECK(!direct.generated_input);
  MSCAL_CHECK(direct.input_path == canonical.string());

  canonical_state.use_calibration_output_override = true;
  canonical_state.calibration_output_override =
      (fs::temp_directory_path() / "mscal-guided-imu-override").string();
  const auto advanced = prepare_guided_imu_workspace(canonical_state);
  MSCAL_CHECK(advanced.ok);
  MSCAL_CHECK(advanced.output_dir ==
              canonical_state.calibration_output_override);

  std::error_code ec;
  fs::remove(source, ec);
  fs::remove(bad, ec);
  fs::remove(header_only, ec);
  fs::remove(canonical, ec);
  fs::remove_all(workspace.root, ec);
  fs::remove_all(managed_imu_workspace("guided-imu-unit").root, ec);
  fs::remove_all(managed_imu_workspace("guided-imu-canonical-unit").root, ec);
  MSCAL_TEST_REPORT("imu_guided_workflow");
}
