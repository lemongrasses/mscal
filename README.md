# mscal 文件包

這是一組用來初始化新專案 `mscal` 的基底文件。

建議放置位置：

```text
/home/point001/lemongrass/mscal/
```

建議 repo 佈局：

```text
mscal/
  README.md
  docs/
  prompts/
```

這組文件的目的不是開始實作，而是先固定專案方向，避免新的 agent / Cursor session 又把專案帶回「繼續重構 Kalibr」的方向。

## 核心決策

- `mscal` 是新產品，不是 Kalibr rewrite。
- `/home/point001/lemongrass/kalibr` 是 reference / backend source / testdata source，預設 read-only。
- Phase 1 先做單一感測器率定與 GUI：
  - IMU Allan variance / noise calibration
  - Camera target-based intrinsics
  - Dataset inspection
  - ImGui / GLFW / OpenGL GUI
- Phase 2 才開始 pairwise extrinsics：
  - Camera-IMU
  - LiDAR-IMU
  - Camera-LiDAR
- Phase 3 才做 full-rig orchestration / joint optimization。

## 建議閱讀順序

1. `docs/01_product_charter.md`
2. `docs/02_architecture_principles.md`
3. `docs/03_reference_kalibr_boundary.md`
4. `docs/04_backend_policy.md`
5. `docs/05_roadmap.md`
6. `docs/06_phase1_requirements.md`
7. `docs/07_imu_calibration_design.md`
8. `docs/08_camera_intrinsics_design.md`
9. `docs/09_gui_direction.md`
10. `docs/10_data_formats.md`
11. `docs/11_testing_strategy.md`
12. `docs/12_licensing_policy.md`
13. `docs/13_initial_repo_layout.md`
14. `docs/14_version_control_policy.md`
15. `prompts/cursor_plan_mode_prompt.md`

## 建議使用方式

先建立新資料夾：

```bash
cd /home/point001/lemongrass
mkdir -p mscal
cd mscal
git init
```

把此文件包內容放入 `mscal/`，然後在 Cursor Plan Mode 中貼上：

```text
prompts/cursor_plan_mode_prompt.md
```

並要求 agent 先產出架構計畫，不要直接寫程式。


## 版本控制要求

請務必閱讀：

```text
docs/14_version_control_policy.md
```

Agent / Cursor 不會可靠地自動建立 branch 或 commit。每個 wave prompt 都應明確要求：

- 開始前檢查 `git status`
- 建立 dedicated branch
- 完成且測試通過後 commit
- 不修改舊 Kalibr repo
- 不提交 build artifacts 或大型資料集
