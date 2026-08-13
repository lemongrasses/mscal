// mscal-gui — native mscal workbench (ImGui + GLFW + OpenGL3).
//
// M5f: menu bar, sessions panel, welcome summary, status bar (mock data).
// Does not run calibration or load real artifacts yet.
//
// M6g2: --smoke-exit and --open-artifacts <path> --smoke-exit-after-load for
// headless CI smoke validation without requiring a display.
// M6g4: --smoke-render-frames N (requires display/Xvfb) renders N frames with
// a loaded artifact bundle to catch ImGui Begin/End pairing bugs.
// M6h1: --open-artifacts sets mode to Existing Artifact Review on interactive
// launch. Default mode is Home / Session.
// M6h2: --camera-data-source <path> --camera-data-source-format <fmt>
// --smoke-exit-after-camera-load — headless dataset scan smoke.
// M6h3: --target-observations <path> --smoke-exit-after-target-load — headless
// target_observations.yaml parse smoke.
// M6h4: --smoke-exit-after-coverage [--smoke-image-width W --smoke-image-height H]
// — headless coverage computation smoke.
// M6h4b: --smoke-exit-after-config-load [--camera-data-source <path>
//   --camera-data-source-format <fmt>] — headless config candidate refresh smoke.
// M6h5: --calibration-input-observations <path> --calibration-camera-config <path>
//   --selection-output-dir <path> --calibration-output-dir <path>
//   --smoke-exit-after-calibration-run — headless selection + calibration smoke.
// M6i2: --imu-data-source <path> --imu-data-source-format <fmt>
//   --smoke-exit-after-imu-load — headless IMU CSV load smoke.
// M6i3: --imu-allan-artifact-dir <path>
//   --smoke-exit-after-imu-allan-load — headless Allan artifact load smoke.
// M6i4: --imu-calibrate-input <path> --imu-calibrate-output-dir <path>
//   --imu-calibrate-sensor-id <id> --imu-calibrate-profile <profile>
//   --smoke-exit-after-imu-calibrate — headless imu-calibrate execution smoke.
// M6j1: --unified-camera-artifacts <path> --unified-imu-artifacts <path-or-dir>
//   --unified-export-dir <path> --smoke-exit-after-unified-export — headless
//   unified manifest + Markdown export smoke.
// M6j7: --window-size <WxH> --start-page <home|camera|imu|artifact|reports> —
//   interactive/Xvfb window overrides for visual inspection (narrow-viewport
//   screenshots). Defaults unchanged; headless smoke behavior unaffected.
// M6j10: --imu-data-source without a smoke-exit mode preloads the CSV into
//   the IMU raw-preview panel; --imu-accel-scale <shared|per-axis> sets the
//   accelerometer preview scale mode (visualization only) for inspection.
// M8e: --smoke-exit-after-live-camera-record / --smoke-exit-after-live-imu-record
//   --live-capture-output-dir <dir> [--live-capture-fake-profile
//   <normal|disconnect|overflow>] — headless in-process fake capture +
//   manifest check, no subprocess, no display. --guided-camera-source-type
//   <image_folder|euroc_camera|live_camera|live_camera_opencv> /
//   --guided-imu-source-type <csv|live_imu> preset the Guided source-type
//   combo for interactive/screenshot runs; --live-capture-autorun
//   additionally drives a full deterministic fake capture to a Finalized
//   state before the first frame renders.
// M8f: --smoke-exit-after-opencv-camera-record --live-capture-output-dir
//   <dir> --opencv-camera-device <index-or-path> — headless in-process
//   OpenCV VideoCapture capture + manifest check, no display. Selecting
//   --guided-camera-source-type live_camera_opencv also makes
//   --live-capture-autorun drive the OpenCV backend (using
//   --opencv-camera-device) instead of the fake.
// M8g: --smoke-exit-after-serial-imu-record --live-capture-output-dir <dir>
//   --serial-imu-device <serial-path-or-fixture-file> — headless in-process
//   serial (UART) live IMU capture + manifest check, no display. Selecting
//   --guided-imu-source-type serial_imu also makes --live-capture-autorun
//   drive the serial IMU backend (using --serial-imu-device) instead of the
//   fake.
// M8h: --smoke-exit-after-basler-camera-record --live-capture-output-dir
//   <dir> --basler-camera-device <selector> — headless in-process Basler
//   pylon capture + manifest check, no display (set PYLON_CAMEMU for the
//   emulator). Selecting --guided-camera-source-type live_camera_basler_pylon
//   also makes --live-capture-autorun drive the Basler backend (using
//   --basler-camera-device) instead of the fake.

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <vector>

#include <GLFW/glfw3.h>

#include <imgui.h>
#include <imgui_impl_glfw.h>
#include <imgui_impl_opengl3.h>
#include <implot.h>

#include <mscal/capabilities.hpp>
#include "workbench/artifact_bundle_loader.hpp"
#include "workbench/artifact_bundle_model.hpp"
#include "workbench/camera_calibration_run.hpp"
#include "workbench/camera_coverage_guidance.hpp"
#include "workbench/camera_data_source_panel.hpp"
#include "workbench/camera_target_observation_panel.hpp"
#include "workbench/camera_workflow_config.hpp"
#include "workbench/camera_live_capture.hpp"
#include "workbench/camera_opencv_live_capture.hpp"
#include "workbench/imu_allan_curve_preview.hpp"
#include "workbench/imu_calibration_execution.hpp"
#include "workbench/imu_live_capture.hpp"
#include "workbench/imu_serial_live_capture.hpp"
#include "workbench/camera_basler_pylon_live_capture.hpp"
#include "workbench/frame_capture.hpp"
#include "workbench/imu_raw_preview.hpp"
#include "workbench/native_file_dialog.hpp"
#include "workbench/unified_workflow_summary.hpp"
#include "workbench/workbench_shell.hpp"

namespace {

void glfw_error_callback(int error, const char* description) {
  std::fprintf(stderr, "[glfw] error %d: %s\n", error, description);
}

}  // namespace

int main(int argc, char** argv) {
  bool        smoke_exit                         = false;
  bool        smoke_exit_after_load              = false;
  bool        smoke_exit_after_camera_load       = false;
  bool        smoke_exit_after_target_load       = false;
  bool        smoke_exit_after_coverage          = false;
  bool        smoke_exit_after_config_load       = false;
  bool        smoke_exit_after_calibration_run   = false;
  bool        smoke_exit_after_imu_load          = false;
  bool        smoke_exit_after_imu_allan_load    = false;
  bool        smoke_exit_after_imu_calibrate     = false;
  bool        smoke_exit_after_unified_export    = false;
  const char* imu_data_source                    = nullptr;
  const char* imu_data_source_format             = nullptr;
  const char* imu_allan_artifact_dir             = nullptr;
  const char* imu_calibrate_input                = nullptr;
  const char* imu_calibrate_output_dir           = nullptr;
  const char* imu_calibrate_sensor_id            = nullptr;
  const char* imu_calibrate_profile              = nullptr;
  const char* unified_camera_artifacts           = nullptr;
  const char* unified_imu_artifacts              = nullptr;
  const char* unified_export_dir                 = nullptr;
  const char* open_artifacts                     = nullptr;
  const char* camera_data_source                 = nullptr;
  const char* camera_data_source_format          = nullptr;
  const char* guided_target_type                 = nullptr;
  bool        guided_advanced                    = false;
  const char* target_observations                = nullptr;
  const char* calibration_input_observations     = nullptr;
  const char* calibration_camera_config          = nullptr;
  const char* calibration_selection_output_dir   = nullptr;
  const char* calibration_output_dir             = nullptr;
  int         smoke_image_width                  = 0;
  int         smoke_image_height                 = 0;
  int         smoke_render_frames                = 0;
  // M6j7: window size / start page overrides for visual inspection under
  // Xvfb (narrow-viewport screenshots). Interactive defaults are unchanged.
  int         window_width                       = 1280;
  int         window_height                      = 800;
  const char* start_page                         = nullptr;
  const char* screenshot_path                    = nullptr;
  // M6j10: accelerometer preview scale mode override for screenshot
  // inspection ("shared" or "per-axis"). Interactive default is unchanged.
  const char* imu_accel_scale                    = nullptr;
  // M8e: live-capture headless smoke + screenshot/inspection preload.
  bool        smoke_exit_after_live_camera_record = false;
  bool        smoke_exit_after_live_imu_record    = false;
  const char* live_capture_output_dir             = nullptr;
  const char* live_capture_fake_profile           = nullptr;
  const char* guided_camera_source_type           = nullptr;
  const char* guided_imu_source_type              = nullptr;
  bool        live_capture_autorun                = false;
  // M8f: OpenCV VideoCapture backend headless smoke + autorun.
  bool        smoke_exit_after_opencv_camera_record = false;
  const char* opencv_camera_device                  = nullptr;
  // M8g: serial (UART) live IMU backend headless smoke + autorun.
  bool        smoke_exit_after_serial_imu_record    = false;
  const char* serial_imu_device                     = nullptr;
  // M8h: Basler pylon live Camera backend headless smoke + autorun.
  bool        smoke_exit_after_basler_camera_record = false;
  const char* basler_camera_device                  = nullptr;

  for (int i = 1; i < argc; ++i) {
    if (std::strcmp(argv[i], "--smoke-exit") == 0) {
      smoke_exit = true;
    } else if (std::strcmp(argv[i], "--smoke-exit-after-load") == 0) {
      smoke_exit_after_load = true;
    } else if (std::strcmp(argv[i], "--smoke-exit-after-camera-load") == 0) {
      smoke_exit_after_camera_load = true;
    } else if (std::strcmp(argv[i], "--open-artifacts") == 0 && i + 1 < argc) {
      open_artifacts = argv[++i];
    } else if (std::strcmp(argv[i], "--camera-data-source") == 0 && i + 1 < argc) {
      camera_data_source = argv[++i];
    } else if (std::strcmp(argv[i], "--camera-data-source-format") == 0 && i + 1 < argc) {
      camera_data_source_format = argv[++i];
    } else if (std::strcmp(argv[i], "--guided-target") == 0 && i + 1 < argc) {
      guided_target_type = argv[++i];
    } else if (std::strcmp(argv[i], "--guided-advanced") == 0) {
      guided_advanced = true;
    } else if (std::strcmp(argv[i], "--smoke-render-frames") == 0 && i + 1 < argc) {
      smoke_render_frames = std::atoi(argv[++i]);
    } else if (std::strcmp(argv[i], "--target-observations") == 0 && i + 1 < argc) {
      target_observations = argv[++i];
    } else if (std::strcmp(argv[i], "--smoke-exit-after-target-load") == 0) {
      smoke_exit_after_target_load = true;
    } else if (std::strcmp(argv[i], "--smoke-exit-after-coverage") == 0) {
      smoke_exit_after_coverage = true;
    } else if (std::strcmp(argv[i], "--smoke-image-width") == 0 && i + 1 < argc) {
      smoke_image_width = std::atoi(argv[++i]);
    } else if (std::strcmp(argv[i], "--smoke-image-height") == 0 && i + 1 < argc) {
      smoke_image_height = std::atoi(argv[++i]);
    } else if (std::strcmp(argv[i], "--smoke-exit-after-config-load") == 0) {
      smoke_exit_after_config_load = true;
    } else if (std::strcmp(argv[i], "--smoke-exit-after-calibration-run") == 0) {
      smoke_exit_after_calibration_run = true;
    } else if (std::strcmp(argv[i], "--calibration-input-observations") == 0 && i + 1 < argc) {
      calibration_input_observations = argv[++i];
    } else if (std::strcmp(argv[i], "--calibration-camera-config") == 0 && i + 1 < argc) {
      calibration_camera_config = argv[++i];
    } else if (std::strcmp(argv[i], "--selection-output-dir") == 0 && i + 1 < argc) {
      calibration_selection_output_dir = argv[++i];
    } else if (std::strcmp(argv[i], "--calibration-output-dir") == 0 && i + 1 < argc) {
      calibration_output_dir = argv[++i];
    } else if (std::strcmp(argv[i], "--smoke-exit-after-imu-load") == 0) {
      smoke_exit_after_imu_load = true;
    } else if (std::strcmp(argv[i], "--imu-data-source") == 0 && i + 1 < argc) {
      imu_data_source = argv[++i];
    } else if (std::strcmp(argv[i], "--imu-data-source-format") == 0 && i + 1 < argc) {
      imu_data_source_format = argv[++i];
    } else if (std::strcmp(argv[i], "--smoke-exit-after-imu-allan-load") == 0) {
      smoke_exit_after_imu_allan_load = true;
    } else if (std::strcmp(argv[i], "--imu-allan-artifact-dir") == 0 && i + 1 < argc) {
      imu_allan_artifact_dir = argv[++i];
    } else if (std::strcmp(argv[i], "--smoke-exit-after-imu-calibrate") == 0) {
      smoke_exit_after_imu_calibrate = true;
    } else if (std::strcmp(argv[i], "--imu-calibrate-input") == 0 && i + 1 < argc) {
      imu_calibrate_input = argv[++i];
    } else if (std::strcmp(argv[i], "--imu-calibrate-output-dir") == 0 && i + 1 < argc) {
      imu_calibrate_output_dir = argv[++i];
    } else if (std::strcmp(argv[i], "--imu-calibrate-sensor-id") == 0 && i + 1 < argc) {
      imu_calibrate_sensor_id = argv[++i];
    } else if (std::strcmp(argv[i], "--imu-calibrate-profile") == 0 && i + 1 < argc) {
      imu_calibrate_profile = argv[++i];
    } else if (std::strcmp(argv[i], "--smoke-exit-after-unified-export") == 0) {
      smoke_exit_after_unified_export = true;
    } else if (std::strcmp(argv[i], "--unified-camera-artifacts") == 0 && i + 1 < argc) {
      unified_camera_artifacts = argv[++i];
    } else if (std::strcmp(argv[i], "--unified-imu-artifacts") == 0 && i + 1 < argc) {
      unified_imu_artifacts = argv[++i];
    } else if (std::strcmp(argv[i], "--unified-export-dir") == 0 && i + 1 < argc) {
      unified_export_dir = argv[++i];
    } else if (std::strcmp(argv[i], "--window-size") == 0 && i + 1 < argc) {
      int w = 0;
      int h = 0;
      if (std::sscanf(argv[++i], "%dx%d", &w, &h) == 2 && w > 0 && h > 0) {
        window_width  = w;
        window_height = h;
      }
    } else if (std::strcmp(argv[i], "--start-page") == 0 && i + 1 < argc) {
      start_page = argv[++i];
    } else if (std::strcmp(argv[i], "--screenshot") == 0 && i + 1 < argc) {
      screenshot_path = argv[++i];
    } else if (std::strcmp(argv[i], "--imu-accel-scale") == 0 && i + 1 < argc) {
      imu_accel_scale = argv[++i];
    } else if (std::strcmp(argv[i], "--smoke-exit-after-live-camera-record") == 0) {
      smoke_exit_after_live_camera_record = true;
    } else if (std::strcmp(argv[i], "--smoke-exit-after-live-imu-record") == 0) {
      smoke_exit_after_live_imu_record = true;
    } else if (std::strcmp(argv[i], "--live-capture-output-dir") == 0 && i + 1 < argc) {
      live_capture_output_dir = argv[++i];
    } else if (std::strcmp(argv[i], "--live-capture-fake-profile") == 0 && i + 1 < argc) {
      live_capture_fake_profile = argv[++i];
    } else if (std::strcmp(argv[i], "--guided-camera-source-type") == 0 && i + 1 < argc) {
      guided_camera_source_type = argv[++i];
    } else if (std::strcmp(argv[i], "--guided-imu-source-type") == 0 && i + 1 < argc) {
      guided_imu_source_type = argv[++i];
    } else if (std::strcmp(argv[i], "--live-capture-autorun") == 0) {
      live_capture_autorun = true;
    } else if (std::strcmp(argv[i], "--smoke-exit-after-opencv-camera-record") == 0) {
      smoke_exit_after_opencv_camera_record = true;
    } else if (std::strcmp(argv[i], "--opencv-camera-device") == 0 && i + 1 < argc) {
      opencv_camera_device = argv[++i];
    } else if (std::strcmp(argv[i], "--smoke-exit-after-serial-imu-record") == 0) {
      smoke_exit_after_serial_imu_record = true;
    } else if (std::strcmp(argv[i], "--serial-imu-device") == 0 && i + 1 < argc) {
      serial_imu_device = argv[++i];
    } else if (std::strcmp(argv[i], "--smoke-exit-after-basler-camera-record") == 0) {
      smoke_exit_after_basler_camera_record = true;
    } else if (std::strcmp(argv[i], "--basler-camera-device") == 0 && i + 1 < argc) {
      basler_camera_device = argv[++i];
    }
  }

  // Headless unified export smoke (M6j1): writes manifest + Markdown summary.
  if (smoke_exit_after_unified_export) {
    namespace wb = mscal::gui::workbench;
    const auto r = wb::smoke_run_unified_export(
        unified_camera_artifacts,
        unified_imu_artifacts,
        unified_export_dir);
    if (r.ok) {
      std::fprintf(stdout,
                   "smoke-exit-after-unified-export: ok"
                   " (manifest=%s markdown=%s)\n",
                   r.manifest_written ? "written" : "not_written",
                   r.markdown_written ? "written" : "not_written");
      return EXIT_SUCCESS;
    }
    std::fprintf(stderr, "smoke-exit-after-unified-export: failed: %s\n",
                 r.error.c_str());
    return EXIT_FAILURE;
  }

  // Headless IMU load smoke (M6i2): parses CSV, reports diagnostics.
  if (imu_data_source && smoke_exit_after_imu_load) {
    namespace wb = mscal::gui::workbench;
    const auto r = wb::smoke_load_imu(imu_data_source, imu_data_source_format);
    if (r.ok) {
      std::fprintf(
          stdout,
          "smoke-exit-after-imu-load: ok"
          " (rows=%zu duration=%.3fs rate=%.1fHz"
          " gaps=%zu dup=%zu nonfinite=%zu)\n",
          r.row_count, r.duration_s, r.sample_rate_hz,
          r.gap_count, r.duplicate_timestamp_count, r.nonfinite_sample_count);
      return EXIT_SUCCESS;
    }
    std::fprintf(stderr, "smoke-exit-after-imu-load: failed: %s\n",
                 r.error.c_str());
    return EXIT_FAILURE;
  }

  // Headless IMU Allan artifact load smoke (M6i3): loads allan_curve.csv.
  if (imu_allan_artifact_dir && smoke_exit_after_imu_allan_load) {
    namespace wb = mscal::gui::workbench;
    const auto r = wb::smoke_load_imu_allan(imu_allan_artifact_dir);
    if (r.ok) {
      std::fprintf(
          stdout,
          "smoke-exit-after-imu-allan-load: ok"
          " (rows=%zu tau=[%.4f,%.4f]s noise_summary=%zu)\n",
          r.row_count, r.min_tau_s, r.max_tau_s, r.noise_summary_count);
      return EXIT_SUCCESS;
    }
    std::fprintf(stderr, "smoke-exit-after-imu-allan-load: failed: %s\n",
                 r.error.c_str());
    return EXIT_FAILURE;
  }

  // Headless IMU calibration execution smoke (M6i4): runs imu-calibrate.
  if (imu_calibrate_input && imu_calibrate_output_dir && smoke_exit_after_imu_calibrate) {
    namespace wb = mscal::gui::workbench;
    const auto r = wb::smoke_run_imu_calibrate(
        imu_calibrate_input,
        imu_calibrate_output_dir,
        imu_calibrate_sensor_id,
        imu_calibrate_profile);
    if (r.ok) {
      std::fprintf(stdout,
                   "smoke-exit-after-imu-calibrate: ok"
                   " (exit=%d allan_curve=%s dir=%s)\n",
                   r.exit_code,
                   r.allan_curve_exists ? "found" : "not_found",
                   r.artifact_dir.c_str());
      return EXIT_SUCCESS;
    }
    std::fprintf(stderr, "smoke-exit-after-imu-calibrate: failed: %s\n",
                 r.error.c_str());
    return EXIT_FAILURE;
  }

  // Headless calibration run smoke (M6h5): runs select-target-observations
  // then camera-calibrate; no display required.
  if (smoke_exit_after_calibration_run) {
    namespace wb = mscal::gui::workbench;
    const auto r = wb::smoke_run_calibration(
        calibration_input_observations,
        calibration_camera_config,
        calibration_selection_output_dir,
        calibration_output_dir);
    if (r.ok) {
      std::fprintf(stdout,
                   "smoke-exit-after-calibration-run: ok"
                   " (sel_exit=%d cal_exit=%d artifacts=%s)\n",
                   r.selection_exit_code,
                   r.calibration_exit_code,
                   r.artifacts_exist ? "found" : "not_found");
      return EXIT_SUCCESS;
    }
    std::fprintf(stderr,
                 "smoke-exit-after-calibration-run: failed: %s\n",
                 r.error.c_str());
    return EXIT_FAILURE;
  }

  // Headless artifact load smoke: no display required.
  if (open_artifacts && smoke_exit_after_load) {
    namespace wb = mscal::gui::workbench;
    std::filesystem::path p(open_artifacts);
    // Accept either the directory or the artifacts.yaml file inside it.
    if (std::filesystem::is_regular_file(p) && p.filename() == "artifacts.yaml") {
      p = p.parent_path();
    }
    auto bundle = wb::load_artifact_bundle_summary(p);
    if (wb::bundle_load_ok(bundle)) {
      std::fprintf(stdout, "smoke-exit-after-load: ok (type=%s dir=%s)\n",
                   wb::artifact_bundle_type_name(bundle.type),
                   bundle.directory.string().c_str());
      return EXIT_SUCCESS;
    }
    std::fprintf(stderr, "smoke-exit-after-load: failed (%zu error(s))\n",
                 bundle.errors.size());
    for (const auto& e : bundle.errors) {
      std::fprintf(stderr, "  error: %s\n", e.c_str());
    }
    return EXIT_FAILURE;
  }

  // Headless config candidate refresh smoke (M6h4b): no display required.
  if (camera_data_source && smoke_exit_after_config_load) {
    namespace wb = mscal::gui::workbench;
    const auto r = wb::smoke_refresh_config_candidates(
        camera_data_source, camera_data_source_format);
    if (r.ok) {
      std::fprintf(stdout,
                   "smoke-exit-after-config-load: ok"
                   " (sensor_yaml=%s target_configs=%zu)\n",
                   r.sensor_yaml_found ? "found" : "not_found",
                   r.target_config_count);
      return EXIT_SUCCESS;
    }
    std::fprintf(stderr, "smoke-exit-after-config-load: failed: %s\n",
                 r.error.c_str());
    return EXIT_FAILURE;
  }

  // Headless coverage computation smoke: no display required.
  if (target_observations && smoke_exit_after_coverage) {
    namespace wb = mscal::gui::workbench;
    const auto r = wb::smoke_compute_coverage(
        target_observations, smoke_image_width, smoke_image_height);
    if (r.ok) {
      if (smoke_image_width > 0 && smoke_image_height > 0) {
        std::fprintf(stdout,
                     "smoke-exit-after-coverage: ok"
                     " (covered_cells=%zu coverage=%.0f%% status=%s)\n",
                     r.covered_cells,
                     r.coverage_ratio * 100.0,
                     r.status.c_str());
      } else {
        std::fprintf(stdout,
                     "smoke-exit-after-coverage: ok (status=%s)\n",
                     r.status.c_str());
      }
      return EXIT_SUCCESS;
    }
    std::fprintf(stderr, "smoke-exit-after-coverage: failed: %s\n",
                 r.error.c_str());
    return EXIT_FAILURE;
  }

  // Headless target_observations.yaml parse smoke: no display required.
  if (target_observations && smoke_exit_after_target_load) {
    namespace wb = mscal::gui::workbench;
    const auto r = wb::smoke_scan_target_observations(target_observations);
    if (r.ok) {
      std::fprintf(stdout,
                   "smoke-exit-after-target-load: ok"
                   " (frames=%zu obs=%zu target=%s)\n",
                   r.frame_count, r.obs_count, r.target_type.c_str());
      return EXIT_SUCCESS;
    }
    std::fprintf(stderr, "smoke-exit-after-target-load: failed: %s\n",
                 r.error.c_str());
    return EXIT_FAILURE;
  }

  // Headless camera dataset scan smoke: no display required.
  if (camera_data_source && smoke_exit_after_camera_load) {
    namespace wb = mscal::gui::workbench;
    const auto r = wb::smoke_scan_camera_dataset(camera_data_source,
                                                  camera_data_source_format);
    if (r.ok) {
      std::fprintf(stdout,
                   "smoke-exit-after-camera-load: ok (frames=%zu format=%s)\n",
                   r.frame_count, r.adapter_name.c_str());
      return EXIT_SUCCESS;
    }
    std::fprintf(stderr, "smoke-exit-after-camera-load: failed: %s\n",
                 r.error.c_str());
    return EXIT_FAILURE;
  }

  // Headless live-Camera recording smoke (M8e): runs a full fake
  // configure/open/start/allow/wait/stop cycle in-process (no subprocess,
  // no display) and checks the finalized manifest status.
  if (live_capture_output_dir && smoke_exit_after_live_camera_record) {
    namespace wb = mscal::gui::workbench;
    const auto profile = wb::parse_live_fake_profile(
        live_capture_fake_profile ? live_capture_fake_profile : "normal");
    const auto r =
        wb::smoke_run_live_camera_record(live_capture_output_dir, profile);
    if (r.ok) {
      std::fprintf(stdout,
                   "smoke-exit-after-live-camera-record: ok"
                   " (status=%s frames_written=%llu)\n",
                   r.manifest_status.c_str(),
                   static_cast<unsigned long long>(r.frames_written));
      return EXIT_SUCCESS;
    }
    std::fprintf(stderr, "smoke-exit-after-live-camera-record: failed: %s\n",
                 r.error.c_str());
    return EXIT_FAILURE;
  }

  // Headless live-IMU recording smoke (M8e): same shape as the Camera
  // smoke above.
  if (live_capture_output_dir && smoke_exit_after_live_imu_record) {
    namespace wb = mscal::gui::workbench;
    const auto profile = wb::parse_live_fake_profile(
        live_capture_fake_profile ? live_capture_fake_profile : "normal");
    const auto r =
        wb::smoke_run_live_imu_record(live_capture_output_dir, profile);
    if (r.ok) {
      std::fprintf(stdout,
                   "smoke-exit-after-live-imu-record: ok"
                   " (status=%s rows_written=%llu)\n",
                   r.manifest_status.c_str(),
                   static_cast<unsigned long long>(r.rows_written));
      return EXIT_SUCCESS;
    }
    std::fprintf(stderr, "smoke-exit-after-live-imu-record: failed: %s\n",
                 r.error.c_str());
    return EXIT_FAILURE;
  }

  // Headless OpenCV live-Camera recording smoke (M8f): runs a full
  // configure/open/start/wait/stop cycle against a real device index or a
  // video-file/image-sequence path, in-process, no subprocess, no display.
  if (live_capture_output_dir && smoke_exit_after_opencv_camera_record) {
    namespace wb = mscal::gui::workbench;
    const auto r = wb::smoke_run_opencv_camera_record(
        live_capture_output_dir,
        opencv_camera_device ? opencv_camera_device : "0");
    if (r.ok) {
      std::fprintf(stdout,
                   "smoke-exit-after-opencv-camera-record: ok"
                   " (status=%s frames_written=%llu)\n",
                   r.manifest_status.c_str(),
                   static_cast<unsigned long long>(r.frames_written));
      return EXIT_SUCCESS;
    }
    std::fprintf(stderr,
                 "smoke-exit-after-opencv-camera-record: failed: %s\n",
                 r.error.c_str());
    return EXIT_FAILURE;
  }

  // Headless serial (UART) live-IMU recording smoke (M8g): runs a full
  // configure/open/start/wait/stop cycle against a real serial device path
  // or a deterministic CSV fixture file, in-process, no subprocess, no
  // display.
  if (live_capture_output_dir && smoke_exit_after_serial_imu_record) {
    namespace wb = mscal::gui::workbench;
    const auto r = wb::smoke_run_serial_imu_record(
        live_capture_output_dir,
        serial_imu_device ? serial_imu_device : "/dev/ttyACM0");
    if (r.ok) {
      std::fprintf(stdout,
                   "smoke-exit-after-serial-imu-record: ok"
                   " (status=%s rows_written=%llu)\n",
                   r.manifest_status.c_str(),
                   static_cast<unsigned long long>(r.rows_written));
      return EXIT_SUCCESS;
    }
    std::fprintf(stderr,
                 "smoke-exit-after-serial-imu-record: failed: %s\n",
                 r.error.c_str());
    return EXIT_FAILURE;
  }

  // Headless Basler pylon live-Camera recording smoke (M8h): runs a full
  // configure/open/start/grab/stop cycle against a real Basler device or the
  // pylon camera emulator (PYLON_CAMEMU), in-process, no subprocess, no
  // display.
  if (live_capture_output_dir && smoke_exit_after_basler_camera_record) {
    namespace wb = mscal::gui::workbench;
    const auto r = wb::smoke_run_basler_pylon_camera_record(
        live_capture_output_dir,
        basler_camera_device ? basler_camera_device : "0");
    if (r.ok) {
      std::fprintf(stdout,
                   "smoke-exit-after-basler-camera-record: ok"
                   " (status=%s frames_written=%llu)\n",
                   r.manifest_status.c_str(),
                   static_cast<unsigned long long>(r.frames_written));
      return EXIT_SUCCESS;
    }
    std::fprintf(stderr,
                 "smoke-exit-after-basler-camera-record: failed: %s\n",
                 r.error.c_str());
    return EXIT_FAILURE;
  }

  // Binary startup smoke: no display required.
  if (smoke_exit) {
    std::fprintf(stdout, "smoke-exit: ok\n");
    return EXIT_SUCCESS;
  }

  glfwSetErrorCallback(&glfw_error_callback);

  if (!glfwInit()) {
    std::fprintf(stderr, "Failed to initialize GLFW.\n");
    return EXIT_FAILURE;
  }

  glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
  glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 2);
  glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
  glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GL_TRUE);

  GLFWwindow* window = glfwCreateWindow(window_width, window_height,
                                        "mscal Workbench", nullptr, nullptr);
  if (!window) {
    glfwTerminate();
    std::fprintf(stderr, "Failed to create GLFW window.\n");
    return EXIT_FAILURE;
  }

  glfwMakeContextCurrent(window);
  glfwSwapInterval(1);

  IMGUI_CHECKVERSION();
  ImGui::CreateContext();
  ImGuiIO& io = ImGui::GetIO();
  io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;
  // Fixed-layout application: disable docking, disable ini layout persistence.
  // DockingEnable and ViewportsEnable are intentionally not set.
  io.IniFilename = nullptr;

  ImGui::StyleColorsDark();

  // M6j5 mockup-driven layout: soften the raw debug look — rounded widgets
  // and roomier padding. Theme colors stay dark.
  // M6j7 polish: readable disabled controls, consistent table/scrollbar
  // metrics, and rounded popups/tooltips.
  {
    ImGuiStyle& style       = ImGui::GetStyle();
    style.FrameRounding     = 4.0f;
    style.GrabRounding      = 4.0f;
    style.ChildRounding     = 6.0f;
    style.PopupRounding     = 4.0f;
    style.WindowPadding     = ImVec2(12.0f, 12.0f);
    style.FramePadding      = ImVec2(8.0f, 5.0f);
    style.ItemSpacing       = ImVec2(8.0f, 7.0f);
    style.ItemInnerSpacing  = ImVec2(6.0f, 5.0f);
    style.CellPadding       = ImVec2(6.0f, 4.0f);
    style.ScrollbarSize     = 13.0f;
    style.ScrollbarRounding = 6.0f;
    style.DisabledAlpha     = 0.45f;
  }

  ImPlot::CreateContext();

  ImGui_ImplGlfw_InitForOpenGL(window, true);
  ImGui_ImplOpenGL3_Init("#version 150");

  mscal::gui::workbench::initialize();

  if (auto* guided =
          mscal::gui::workbench::get_guided_camera_workflow()) {
    if (guided_target_type != nullptr &&
        std::strcmp(guided_target_type, "aprilgrid") == 0) {
      guided->target.type =
          mscal::gui::workbench::GuidedTargetType::AprilGrid;
    }
    guided->show_advanced = guided_advanced;
  }
  if (auto* guided =
          mscal::gui::workbench::get_guided_imu_workflow()) {
    guided->show_advanced = guided_advanced;
  }

  if (camera_data_source && !smoke_exit_after_camera_load &&
      !smoke_exit_after_config_load) {
    if (!mscal::gui::workbench::preload_guided_camera_data_source(
            camera_data_source_format != nullptr ? camera_data_source_format
                                                 : "image_folder",
            camera_data_source)) {
      std::fprintf(stderr, "camera-data-source preload failed: %s\n",
                   camera_data_source);
    }
  }

  // --open-artifacts: load bundle and switch to Existing Artifact Review mode.
  // Applies for interactive launch and --smoke-render-frames; both need the
  // artifact loaded and mode set before the render loop starts.
  if (open_artifacts) {
    std::filesystem::path p(open_artifacts);
    if (std::filesystem::is_regular_file(p) && p.filename() == "artifacts.yaml") {
      p = p.parent_path();
    }
    mscal::gui::workbench::workbench_load_artifact_directory(p.string().c_str());
    mscal::gui::workbench::workbench_set_mode(
        mscal::gui::workbench::CalibrationWorkflowMode::ArtifactReview);
  }

  // --target-observations without a smoke-exit mode (M7b): preload the
  // observations into the camera panel for interactive / screenshot runs
  // (coverage guidance + dataset preflight), like --imu-data-source.
  // Headless smoke exits above are unaffected.
  if (target_observations) {
    if (!mscal::gui::workbench::trigger_load_camera_target_observations(
            target_observations)) {
      std::fprintf(stderr, "target-observations preload failed: %s\n",
                   target_observations);
    }
  }

  // --imu-data-source without a smoke-exit mode (M6j10): preload the CSV
  // into the IMU raw-preview panel for interactive / screenshot runs, like
  // --open-artifacts. Headless smoke exits above are unaffected.
  if (imu_data_source) {
    if (!mscal::gui::workbench::preload_imu_data_source(imu_data_source)) {
      std::fprintf(stderr, "imu-data-source preload failed: %s\n",
                   imu_data_source);
    }
  }
  if (imu_allan_artifact_dir && !smoke_exit_after_imu_allan_load) {
    if (!mscal::gui::workbench::trigger_imu_allan_load_from_dir(
            imu_allan_artifact_dir)) {
      std::fprintf(stderr, "imu-allan artifact preload failed: %s\n",
                   imu_allan_artifact_dir);
    }
  }
  // --imu-accel-scale: accelerometer preview scale mode (M6j10,
  // visualization only).
  if (imu_accel_scale) {
    mscal::gui::workbench::set_imu_accel_scale_per_axis(
        std::strcmp(imu_accel_scale, "per-axis") == 0);
  }

  // --guided-camera-source-type / --guided-imu-source-type (M8e): preset
  // which source-type combo entry is selected for interactive/screenshot
  // runs. --live-capture-autorun additionally drives a full deterministic
  // fake capture to a Finalized state before the first frame renders, so
  // Xvfb screenshots can show post-finalize handoff without manual timing.
  if (guided_camera_source_type) {
    mscal::gui::workbench::apply_guided_camera_source_type(
        guided_camera_source_type);
  }
  if (guided_imu_source_type) {
    mscal::gui::workbench::apply_guided_imu_source_type(
        guided_imu_source_type);
  }
  if (live_capture_autorun) {
    namespace wb = mscal::gui::workbench;
    const auto profile = wb::parse_live_fake_profile(
        live_capture_fake_profile ? live_capture_fake_profile : "normal");
    if (guided_camera_source_type &&
        std::strcmp(guided_camera_source_type, "live_camera") == 0) {
      if (auto* guided = wb::get_guided_camera_workflow()) {
        const std::string dir =
            wb::managed_camera_workspace(guided->session_name).recording.string();
        wb::camera_live_capture_autorun(dir, profile);
      }
    }
    if (guided_imu_source_type &&
        std::strcmp(guided_imu_source_type, "live_imu") == 0) {
      if (auto* guided = wb::get_guided_imu_workflow()) {
        const std::string dir =
            wb::managed_imu_workspace(guided->session_name).recording.string();
        wb::imu_live_capture_autorun(dir, profile);
      }
    }
    if (guided_camera_source_type &&
        std::strcmp(guided_camera_source_type, "live_camera_opencv") == 0) {
      if (auto* guided = wb::get_guided_camera_workflow()) {
        const std::string dir =
            wb::managed_camera_workspace(guided->session_name).recording.string();
        wb::camera_opencv_live_capture_autorun(
            dir, opencv_camera_device ? opencv_camera_device : "0");
      }
    }
    if (guided_imu_source_type &&
        std::strcmp(guided_imu_source_type, "serial_imu") == 0) {
      if (auto* guided = wb::get_guided_imu_workflow()) {
        const std::string dir =
            wb::managed_imu_workspace(guided->session_name).recording.string();
        wb::imu_serial_live_capture_autorun(
            dir, serial_imu_device ? serial_imu_device : "/dev/ttyACM0");
      }
    }
    if (guided_camera_source_type &&
        std::strcmp(guided_camera_source_type, "live_camera_basler_pylon") == 0) {
      if (auto* guided = wb::get_guided_camera_workflow()) {
        const std::string dir =
            wb::managed_camera_workspace(guided->session_name).recording.string();
        wb::camera_basler_pylon_live_capture_autorun(
            dir, basler_camera_device ? basler_camera_device : "0");
      }
    }
  }

  // --start-page: open a specific workflow page (M6j7 visual inspection).
  if (start_page) {
    namespace wb = mscal::gui::workbench;
    if (std::strcmp(start_page, "camera") == 0) {
      wb::workbench_set_mode(wb::CalibrationWorkflowMode::CameraCalibration);
    } else if (std::strcmp(start_page, "imu") == 0) {
      wb::workbench_set_mode(wb::CalibrationWorkflowMode::ImuCalibration);
    } else if (std::strcmp(start_page, "artifact") == 0) {
      wb::workbench_set_mode(wb::CalibrationWorkflowMode::ArtifactReview);
    } else if (std::strcmp(start_page, "reports") == 0) {
      wb::workbench_set_mode(wb::CalibrationWorkflowMode::ReportsExport);
    } else if (std::strcmp(start_page, "home") == 0) {
      wb::workbench_set_mode(wb::CalibrationWorkflowMode::Home);
    }
  }

  int frames_rendered = 0;
  while (!glfwWindowShouldClose(window)) {
    glfwPollEvents();

    ImGui_ImplOpenGL3_NewFrame();
    ImGui_ImplGlfw_NewFrame();
    ImGui::NewFrame();

    mscal::gui::workbench::render_frame();

    ImGui::Render();
    int display_w = 0;
    int display_h = 0;
    glfwGetFramebufferSize(window, &display_w, &display_h);
    glViewport(0, 0, display_w, display_h);
    glClearColor(0.10f, 0.11f, 0.13f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT);
    ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());

    // --screenshot: capture the final smoke frame from the back buffer
    // before it is swapped out (M6j7 Xvfb visual inspection).
    const bool final_smoke_frame =
        smoke_render_frames > 0 && frames_rendered + 1 >= smoke_render_frames;
    if (final_smoke_frame && screenshot_path) {
      std::vector<unsigned char> rgb(static_cast<std::size_t>(display_w) *
                                     static_cast<std::size_t>(display_h) * 3u);
      glPixelStorei(GL_PACK_ALIGNMENT, 1);
      glReadPixels(0, 0, display_w, display_h, GL_RGB, GL_UNSIGNED_BYTE,
                   rgb.data());
      const bool ok = mscal::gui::workbench::save_rgb_frame_png(
          screenshot_path, display_w, display_h, rgb.data());
      std::fprintf(ok ? stdout : stderr, "screenshot: %s (%s)\n",
                   ok ? "written" : "failed", screenshot_path);
    }

    glfwSwapBuffers(window);

    if (smoke_render_frames > 0 && ++frames_rendered >= smoke_render_frames) {
      std::fprintf(stdout, "smoke-render-frames: ok (%d frame(s) rendered)\n",
                   frames_rendered);
      break;
    }
  }

  ImGui_ImplOpenGL3_Shutdown();
  ImGui_ImplGlfw_Shutdown();
  ImPlot::DestroyContext();
  ImGui::DestroyContext();

  // M6j6: release the native file dialog backend (no-op if never opened).
  mscal::gui::workbench::shutdown_native_file_dialogs();

  // M8h: tear down the Basler/pylon live-capture source (if any) here, while
  // the pylon SDK libraries are still fully initialized. The panel holds it
  // in a function-local static; letting that static's destructor run during
  // library teardown at process exit calls pylon Close/DestroyDevice after
  // pylon's own logging statics are gone, which crashes. An explicit reset
  // before returning avoids that ordering entirely (no-op / safe stub when
  // the backend is absent or was never configured).
  mscal::gui::workbench::camera_basler_pylon_live_capture_reset();

  glfwDestroyWindow(window);
  glfwTerminate();
  return EXIT_SUCCESS;
}
