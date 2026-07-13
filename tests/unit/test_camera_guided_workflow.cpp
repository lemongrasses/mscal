#include "check_macros.hpp"

#include <filesystem>
#include <fstream>

#include <yaml-cpp/yaml.h>
#include "workbench/camera_guided_workflow.hpp"
#include "mscal/backend/target_detection/target_config_yaml.hpp"

#ifndef MSCAL_TEST_FIXTURE_ROOT
#error "MSCAL_TEST_FIXTURE_ROOT must be defined"
#endif

namespace fs = std::filesystem;
using namespace mscal::gui::workbench;

int main() {
  GuidedCameraWorkflowState state;
  MSCAL_CHECK(state.guided_mode);
  MSCAL_CHECK(state.configuration_source ==
              GuidedConfigurationSource::Generated);

  {
    GuidedTargetConfiguration config;
    MSCAL_CHECK(validate_guided_target(config).ok);
    const YAML::Node yaml = YAML::Load(serialize_guided_target_yaml(config));
    MSCAL_CHECK(yaml["target_type"].as<std::string>() == "checkerboard");
    MSCAL_CHECK_EQ(yaml["targetRows"].as<int>(), 7);
    MSCAL_CHECK_EQ(yaml["targetCols"].as<int>(), 10);
    config.rows = 1;
    MSCAL_CHECK(!validate_guided_target(config).ok);
  }

  {
    GuidedTargetConfiguration config;
    config.type        = GuidedTargetType::AprilGrid;
    config.rows        = 6;
    config.columns     = 7;
    config.tag_size_m  = 0.066;
    config.tag_spacing = 0.303;
    MSCAL_CHECK(validate_guided_target(config).ok);
    const YAML::Node yaml = YAML::Load(serialize_guided_target_yaml(config));
    MSCAL_CHECK(yaml["target_type"].as<std::string>() == "aprilgrid");
    MSCAL_CHECK_EQ(yaml["tagRows"].as<int>(), 6);
    MSCAL_CHECK_EQ(yaml["tagCols"].as<int>(), 7);
    config.tag_spacing = -0.1;
    MSCAL_CHECK(!validate_guided_target(config).ok);
  }

  {
    GuidedCameraConfiguration config;
    config.image_width  = 752;
    config.image_height = 480;
    MSCAL_CHECK(validate_guided_camera(config).ok);
    const YAML::Node yaml = YAML::Load(serialize_guided_camera_yaml(config));
    MSCAL_CHECK(yaml["sensor_type"].as<std::string>() == "camera");
    MSCAL_CHECK(yaml["camera_model"].as<std::string>() == "pinhole");
    MSCAL_CHECK(yaml["distortion_model"].as<std::string>() == "radtan");
    MSCAL_CHECK_EQ(yaml["resolution"][0].as<int>(), 752);
    MSCAL_CHECK_EQ(yaml["resolution"][1].as<int>(), 480);
    config.image_width = 0;
    MSCAL_CHECK(!validate_guided_camera(config).ok);
  }

  {
    const auto paths = managed_camera_workspace(" Demo / Camera .. ");
    MSCAL_CHECK(paths.root == fs::path("/tmp/mscal/_Demo___Camera_.._"));
    MSCAL_CHECK(paths.target_config.parent_path() == paths.generated);
    MSCAL_CHECK(paths.detect == paths.root / "camera" / "detect");
    MSCAL_CHECK(paths.reports == paths.root / "reports");
    MSCAL_CHECK(paths.root.string().find("/~") == std::string::npos);
  }

  {
    const fs::path image =
        fs::temp_directory_path() / "mscal_guided_dimensions.pgm";
    {
      std::ofstream out(image, std::ios::binary);
      out << "P5\n8 6\n255\n";
      const std::string pixels(48, '\0');
      out.write(pixels.data(), static_cast<std::streamsize>(pixels.size()));
    }
    int width = 0;
    int height = 0;
    MSCAL_CHECK(discover_first_image_dimensions(
        {"/tmp/not-an-image", image.string()}, &width, &height));
    MSCAL_CHECK_EQ(width, 8);
    MSCAL_CHECK_EQ(height, 6);
    std::error_code remove_ec;
    fs::remove(image, remove_ec);
  }

  const fs::path tmp =
      fs::temp_directory_path() / "mscal" / "guided-workflow-unit";
  std::error_code ec;
  fs::remove_all(tmp, ec);
  state.session_name       = "guided-workflow-unit";
  state.camera.image_width = 640;
  state.camera.image_height = 480;
  {
    const auto prepared = prepare_guided_workspace(state);
    MSCAL_CHECK(prepared.ok);
    MSCAL_CHECK(fs::is_regular_file(prepared.target_config_path));
    MSCAL_CHECK(fs::is_regular_file(prepared.camera_config_path));
    MSCAL_CHECK(fs::is_directory(prepared.workspace.detect));
    MSCAL_CHECK(fs::is_directory(prepared.workspace.selected));
    MSCAL_CHECK(fs::is_directory(prepared.workspace.calibration));
    MSCAL_CHECK(
        mscal::backend::target_detection::load_target_config_from_file(
            prepared.target_config_path)
            .ok());
  }

  {
    const fs::path imported_target = tmp / "import_target.yaml";
    const fs::path imported_camera = tmp / "import_camera.yaml";
    std::ofstream(imported_target) << "target_type: checkerboard\n";
    std::ofstream(imported_camera) << "sensor_type: camera\n";
    state.configuration_source = GuidedConfigurationSource::Imported;
    state.imported_target_config = imported_target.string();
    state.imported_camera_config = imported_camera.string();
    const auto prepared = prepare_guided_workspace(state);
    MSCAL_CHECK(prepared.ok);
    MSCAL_CHECK(prepared.target_config_path == imported_target.string());
    MSCAL_CHECK(prepared.camera_config_path == imported_camera.string());
    state.imported_camera_config.clear();
    MSCAL_CHECK(!validate_guided_configuration_choice(state).ok);
  }

  fs::remove_all(tmp, ec);
  MSCAL_TEST_REPORT("camera_guided_workflow");
}
