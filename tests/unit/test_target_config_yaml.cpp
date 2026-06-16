// Unit tests for the Kalibr-style target-config YAML parser.
//
// M5ax: AprilGrid parser (cases 1–15).
// M5ay: Checkerboard parser (cases 16–26).
//
// Writes small YAML files at runtime and parses them via
// load_target_config_from_file. Also parses committed fixtures:
//   tests/fixtures/target_configs/aprilgrid_3x3.yaml
//   tests/fixtures/target_configs/checkerboard_7x10.yaml

#include "check_macros.hpp"

#include <filesystem>
#include <fstream>
#include <string>

#include "mscal/backend/target_detection/target_config_yaml.hpp"
#include "mscal/core/error_codes.hpp"
#include "mscal/targets/target_config.hpp"
#include "mscal/targets/target_type.hpp"

#ifndef MSCAL_TEST_FIXTURE_ROOT
#error "MSCAL_TEST_FIXTURE_ROOT must be defined"
#endif

namespace fs = std::filesystem;

using mscal::AprilGridConfig;
using mscal::CheckerboardConfig;
using mscal::ErrorCode;
using mscal::TargetType;
using mscal::target_type_of;
using mscal::backend::target_detection::load_target_config_from_file;

namespace {

fs::path write_tmp(const fs::path& dir, const std::string& name,
                   const std::string& contents) {
  const fs::path p = dir / name;
  std::ofstream out{p};
  out << contents;
  out.close();
  return p;
}

}  // namespace

int main() {
  const fs::path tmp = fs::temp_directory_path() / "mscal_target_config_yaml_test";
  std::error_code ec;
  fs::remove_all(tmp, ec);
  fs::create_directories(tmp, ec);

  // 1. Parse valid AprilGrid YAML (Kalibr field names + quotes + comments).
  {
    const auto p = write_tmp(tmp, "ok.yaml",
        "target_type: 'aprilgrid'  # gridtype\n"
        "tagCols: 6\n"
        "tagRows: 6\n"
        "tagSize: 0.088\n"
        "tagSpacing: 0.3\n");
    auto r = load_target_config_from_file(p.string());
    MSCAL_CHECK(r.ok());
    MSCAL_CHECK(target_type_of(r.value()) == TargetType::AprilGrid);
    const auto& cfg = std::get<AprilGridConfig>(r.value());
    MSCAL_CHECK_EQ(cfg.tag_rows, 6);
    MSCAL_CHECK_EQ(cfg.tag_cols, 6);
    MSCAL_CHECK_NEAR(cfg.tag_size_m, 0.088, 1e-12);
    MSCAL_CHECK_NEAR(cfg.tag_spacing, 0.3, 1e-12);
    // 2. Default family applied when YAML omits it.
    MSCAL_CHECK(cfg.tag_family == "tag36h11");
  }

  // 3. Missing target_type rejects.
  {
    const auto p = write_tmp(tmp, "no_type.yaml",
        "tagCols: 6\ntagRows: 6\ntagSize: 0.088\ntagSpacing: 0.3\n");
    auto r = load_target_config_from_file(p.string());
    MSCAL_CHECK(!r.ok());
    MSCAL_CHECK_EQ(r.code(), ErrorCode::TargetConfigInvalid);
  }

  // 4. Unsupported target_type rejects.
  {
    const auto p = write_tmp(tmp, "aruco.yaml",
        "target_type: 'aruco'\ntagCols: 6\ntagRows: 6\n");
    auto r = load_target_config_from_file(p.string());
    MSCAL_CHECK(!r.ok());
    MSCAL_CHECK_EQ(r.code(), ErrorCode::TargetTypeUnsupported);
  }

  // 4b. Checkerboard with targetType alias and no size -> TargetConfigInvalid
  //     (parser dispatches to parse_checkerboard; fails on missing square size).
  {
    const auto p = write_tmp(tmp, "checker_no_size.yaml",
        "targetType: 'checkerboard'\ntargetCols: 6\ntargetRows: 7\n");
    auto r = load_target_config_from_file(p.string());
    MSCAL_CHECK(!r.ok());
    MSCAL_CHECK_EQ(r.code(), ErrorCode::TargetConfigInvalid);
  }

  // 5-8. Each missing required geometry field rejects.
  struct MissingCase { const char* name; const char* body; };
  const MissingCase missing[] = {
      {"no_rows.yaml",
       "target_type: 'aprilgrid'\ntagCols: 6\ntagSize: 0.088\ntagSpacing: 0.3\n"},
      {"no_cols.yaml",
       "target_type: 'aprilgrid'\ntagRows: 6\ntagSize: 0.088\ntagSpacing: 0.3\n"},
      {"no_size.yaml",
       "target_type: 'aprilgrid'\ntagRows: 6\ntagCols: 6\ntagSpacing: 0.3\n"},
      {"no_spacing.yaml",
       "target_type: 'aprilgrid'\ntagRows: 6\ntagCols: 6\ntagSize: 0.088\n"},
  };
  for (const auto& mc : missing) {
    const auto p = write_tmp(tmp, mc.name, mc.body);
    auto r = load_target_config_from_file(p.string());
    MSCAL_CHECK(!r.ok());
    MSCAL_CHECK_EQ(r.code(), ErrorCode::TargetConfigInvalid);
  }

  // 9. Non-positive rows/cols/size rejects (validation).
  {
    const auto p = write_tmp(tmp, "zero_rows.yaml",
        "target_type: 'aprilgrid'\ntagRows: 0\ntagCols: 6\n"
        "tagSize: 0.088\ntagSpacing: 0.3\n");
    auto r = load_target_config_from_file(p.string());
    MSCAL_CHECK(!r.ok());
    MSCAL_CHECK_EQ(r.code(), ErrorCode::TargetConfigInvalid);
  }
  {
    const auto p = write_tmp(tmp, "zero_size.yaml",
        "target_type: 'aprilgrid'\ntagRows: 6\ntagCols: 6\n"
        "tagSize: 0.0\ntagSpacing: 0.3\n");
    auto r = load_target_config_from_file(p.string());
    MSCAL_CHECK(!r.ok());
    MSCAL_CHECK_EQ(r.code(), ErrorCode::TargetConfigInvalid);
  }

  // 10. Negative spacing rejects.
  {
    const auto p = write_tmp(tmp, "neg_spacing.yaml",
        "target_type: 'aprilgrid'\ntagRows: 6\ntagCols: 6\n"
        "tagSize: 0.088\ntagSpacing: -0.1\n");
    auto r = load_target_config_from_file(p.string());
    MSCAL_CHECK(!r.ok());
    MSCAL_CHECK_EQ(r.code(), ErrorCode::TargetConfigInvalid);
  }

  // 11. Local EuRoC-style field names + explicit family parse.
  {
    const auto p = write_tmp(tmp, "with_family.yaml",
        "target_type: 'aprilgrid'\ntagCols: 6\ntagRows: 6\n"
        "tagSize: 0.088\ntagSpacing: 0.3\ntagFamily: 'tag36h11'\n");
    auto r = load_target_config_from_file(p.string());
    MSCAL_CHECK(r.ok());
    MSCAL_CHECK(std::get<AprilGridConfig>(r.value()).tag_family == "tag36h11");
  }

  // 12. Unknown extra fields are ignored (permissive policy).
  {
    const auto p = write_tmp(tmp, "extra.yaml",
        "target_type: 'aprilgrid'\ntagCols: 6\ntagRows: 6\n"
        "tagSize: 0.088\ntagSpacing: 0.3\n"
        "codeOffset: 0\ndistanceFromCamera: 1.5\n");
    auto r = load_target_config_from_file(p.string());
    MSCAL_CHECK(r.ok());
    MSCAL_CHECK_EQ(std::get<AprilGridConfig>(r.value()).tag_cols, 6);
  }

  // 13. Missing file rejects with IoError.
  {
    auto r = load_target_config_from_file((tmp / "does_not_exist.yaml").string());
    MSCAL_CHECK(!r.ok());
    MSCAL_CHECK_EQ(r.code(), ErrorCode::IoError);
  }

  // 14. Invalid YAML rejects with ParseError.
  {
    const auto p = write_tmp(tmp, "broken.yaml",
        "target_type: 'aprilgrid'\n  tagCols: [unterminated\n");
    auto r = load_target_config_from_file(p.string());
    MSCAL_CHECK(!r.ok());
    MSCAL_CHECK_EQ(r.code(), ErrorCode::ParseError);
  }

  // 15. Committed fixture parses to the synthetic 3x3 geometry.
  {
    const fs::path fixture = fs::path{MSCAL_TEST_FIXTURE_ROOT} /
                             "target_configs" / "aprilgrid_3x3.yaml";
    MSCAL_CHECK(fs::exists(fixture));
    auto r = load_target_config_from_file(fixture.string());
    MSCAL_CHECK(r.ok());
    const auto& cfg = std::get<AprilGridConfig>(r.value());
    MSCAL_CHECK_EQ(cfg.tag_rows, 3);
    MSCAL_CHECK_EQ(cfg.tag_cols, 3);
    MSCAL_CHECK(cfg.tag_family == "tag36h11");
  }

  // ── Checkerboard parser (M5ay) ──────────────────────────────────────────────

  // 16. Valid Kalibr checkerboard: rowSpacingMeters + colSpacingMeters (equal).
  {
    const auto p = write_tmp(tmp, "cb_ok.yaml",
        "target_type: 'checkerboard'\n"
        "targetRows: 7\n"
        "targetCols: 10\n"
        "rowSpacingMeters: 0.040\n"
        "colSpacingMeters: 0.040\n");
    auto r = load_target_config_from_file(p.string());
    MSCAL_CHECK(r.ok());
    MSCAL_CHECK(target_type_of(r.value()) == TargetType::Checkerboard);
    const auto& cfg = std::get<CheckerboardConfig>(r.value());
    MSCAL_CHECK_EQ(cfg.rows, 7);
    MSCAL_CHECK_EQ(cfg.cols, 10);
    MSCAL_CHECK_NEAR(cfg.square_size_m, 0.040, 1e-12);
  }

  // 17. Valid: squareSizeMeters alias.
  {
    const auto p = write_tmp(tmp, "cb_ssm.yaml",
        "target_type: 'checkerboard'\n"
        "targetRows: 5\ntargetCols: 8\n"
        "squareSizeMeters: 0.025\n");
    auto r = load_target_config_from_file(p.string());
    MSCAL_CHECK(r.ok());
    MSCAL_CHECK_NEAR(std::get<CheckerboardConfig>(r.value()).square_size_m, 0.025, 1e-12);
  }

  // 18. Valid: squareSize alias.
  {
    const auto p = write_tmp(tmp, "cb_ss.yaml",
        "target_type: 'checkerboard'\n"
        "targetRows: 6\ntargetCols: 9\n"
        "squareSize: 0.030\n");
    auto r = load_target_config_from_file(p.string());
    MSCAL_CHECK(r.ok());
    MSCAL_CHECK_NEAR(std::get<CheckerboardConfig>(r.value()).square_size_m, 0.030, 1e-12);
  }

  // 19. Valid: snake_case aliases (target_rows, target_cols, square_size).
  {
    const auto p = write_tmp(tmp, "cb_snake.yaml",
        "target_type: 'checkerboard'\n"
        "target_rows: 4\ntarget_cols: 5\n"
        "square_size: 0.050\n");
    auto r = load_target_config_from_file(p.string());
    MSCAL_CHECK(r.ok());
    const auto& cfg = std::get<CheckerboardConfig>(r.value());
    MSCAL_CHECK_EQ(cfg.rows, 4);
    MSCAL_CHECK_EQ(cfg.cols, 5);
    MSCAL_CHECK_NEAR(cfg.square_size_m, 0.050, 1e-12);
  }

  // 20. Non-equal row/col spacing -> TargetConfigInvalid.
  {
    const auto p = write_tmp(tmp, "cb_unequal.yaml",
        "target_type: 'checkerboard'\n"
        "targetRows: 6\ntargetCols: 9\n"
        "rowSpacingMeters: 0.040\n"
        "colSpacingMeters: 0.050\n");
    auto r = load_target_config_from_file(p.string());
    MSCAL_CHECK(!r.ok());
    MSCAL_CHECK_EQ(r.code(), ErrorCode::TargetConfigInvalid);
  }

  // 21. Missing targetRows -> TargetConfigInvalid.
  {
    const auto p = write_tmp(tmp, "cb_no_rows.yaml",
        "target_type: 'checkerboard'\ntargetCols: 9\nsquareSizeMeters: 0.04\n");
    auto r = load_target_config_from_file(p.string());
    MSCAL_CHECK(!r.ok());
    MSCAL_CHECK_EQ(r.code(), ErrorCode::TargetConfigInvalid);
  }

  // 22. Missing targetCols -> TargetConfigInvalid.
  {
    const auto p = write_tmp(tmp, "cb_no_cols.yaml",
        "target_type: 'checkerboard'\ntargetRows: 6\nsquareSizeMeters: 0.04\n");
    auto r = load_target_config_from_file(p.string());
    MSCAL_CHECK(!r.ok());
    MSCAL_CHECK_EQ(r.code(), ErrorCode::TargetConfigInvalid);
  }

  // 23. Missing all size fields -> TargetConfigInvalid.
  {
    const auto p = write_tmp(tmp, "cb_no_size.yaml",
        "target_type: 'checkerboard'\ntargetRows: 6\ntargetCols: 9\n");
    auto r = load_target_config_from_file(p.string());
    MSCAL_CHECK(!r.ok());
    MSCAL_CHECK_EQ(r.code(), ErrorCode::TargetConfigInvalid);
  }

  // 24. Rows < 2 fails validate().
  {
    const auto p = write_tmp(tmp, "cb_one_row.yaml",
        "target_type: 'checkerboard'\ntargetRows: 1\ntargetCols: 9\n"
        "squareSizeMeters: 0.04\n");
    auto r = load_target_config_from_file(p.string());
    MSCAL_CHECK(!r.ok());
    MSCAL_CHECK_EQ(r.code(), ErrorCode::TargetConfigInvalid);
  }

  // 25. Zero square size fails validate().
  {
    const auto p = write_tmp(tmp, "cb_zero_size.yaml",
        "target_type: 'checkerboard'\ntargetRows: 6\ntargetCols: 9\n"
        "squareSizeMeters: 0.0\n");
    auto r = load_target_config_from_file(p.string());
    MSCAL_CHECK(!r.ok());
    MSCAL_CHECK_EQ(r.code(), ErrorCode::TargetConfigInvalid);
  }

  // 26. Committed fixture checkerboard_7x10.yaml parses correctly.
  {
    const fs::path fixture = fs::path{MSCAL_TEST_FIXTURE_ROOT} /
                             "target_configs" / "checkerboard_7x10.yaml";
    MSCAL_CHECK(fs::exists(fixture));
    auto r = load_target_config_from_file(fixture.string());
    MSCAL_CHECK(r.ok());
    const auto& cfg = std::get<CheckerboardConfig>(r.value());
    MSCAL_CHECK_EQ(cfg.rows, 7);
    MSCAL_CHECK_EQ(cfg.cols, 10);
    MSCAL_CHECK_NEAR(cfg.square_size_m, 0.040, 1e-12);
  }

  fs::remove_all(tmp, ec);
  MSCAL_TEST_REPORT("target_config_yaml");
}
