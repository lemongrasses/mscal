# Version Control Policy

## 1. 目的

`mscal` 專案必須從第一天開始使用明確的 Git 版本控制流程。

Agent / Cursor 不應該只修改檔案而不建立 branch、commit 或變更紀錄。

每一個實作 wave 都必須留下：

- branch
- commit
- 簡短變更摘要
- 測試結果
- 若需要，migration note

## 2. 基本原則

1. 不直接在 `main` / `master` 上開發。
2. 每個任務使用獨立 branch。
3. 每個邏輯變更至少一個 commit。
4. commit message 必須能說明目的，不只是 `update files`。
5. 大型 wave 可以拆成多個 commit。
6. 不允許混合無關變更。
7. 不允許在未經確認下修改 `/home/point001/lemongrass/kalibr`。
8. 舊 Kalibr repo 預設 read-only reference。

## 3. Branch 命名規則

建議格式：

```text
phase/<phase-name>
wave/<wave-name>
docs/<topic>
fix/<issue>
experiment/<topic>
```

範例：

```text
phase/phase1-scaffold
wave/imu-allan-variance
wave/camera-target-detectors
docs/product-charter
fix/imu-csv-parser
experiment/targetless-camera-calib
```

## 4. Commit message 規則

建議使用 conventional-style，但不用過度形式化。

格式：

```text
<type>: <short summary>
```

常用 type：

```text
docs
build
core
adapter
backend
gui
cli
test
fix
refactor
chore
```

範例：

```text
docs: add mscal product charter and backend policy
build: add initial cmake scaffold
core: add calibration request and quality report models
adapter: add imu csv parser
backend: add allan deviation estimator
gui: add initial imgui workbench shell
test: add imu diagnostics unit tests
```

## 5. 每個 wave 的 Git 流程

Agent 在開始一個 wave 前必須執行：

```bash
git status --short
git branch --show-current
```

如果目前不在正確 branch，應建立 branch：

```bash
git switch -c wave/<wave-name>
```

或如果 branch 已存在：

```bash
git switch wave/<wave-name>
```

開發完成後執行：

```bash
git status --short
git diff --stat
```

然後執行相關測試。

測試通過後 commit：

```bash
git add <changed-files>
git commit -m "<type>: <summary>"
```

## 6. 不乾淨工作區規則

如果 `git status --short` 顯示已有未提交變更，agent 必須先分類：

1. 是本 wave 的變更。
2. 是使用者手動變更。
3. 是前一個 wave 未完成變更。
4. 是 build artifact 或不該追蹤檔案。

Agent 不應直接覆蓋不明變更。

若不確定，應停止並回報：

```text
Working tree is not clean. I found these changes:
...
Please confirm whether to include, stash, or leave them.
```

## 7. Commit 時機

應該 commit 的時機：

- 初始 repo scaffold 完成。
- 核心資料模型完成。
- 每個 adapter 完成。
- 每個 backend MVP 完成。
- GUI skeleton 完成。
- 測試通過後。
- docs 更新完成後。

不應該 commit 的時機：

- build 失敗。
- 測試仍失敗且沒有明確標示為 WIP。
- 混入 unrelated changes。
- 有大檔案 / dataset 誤加入。

## 8. WIP Commit

允許 WIP commit，但必須清楚標記：

```text
wip: add partial imu allan variance implementation
```

正式完成時應再 commit：

```text
backend: complete imu allan variance estimator
```

如果要整理歷史，可後續 squash，但不是必要。

## 9. Tag 規則

Phase milestone 可以打 tag。

範例：

```bash
git tag phase0-scaffold
git tag phase1-imu-mvp
git tag phase1-camera-intrinsics-mvp
```

不要每個小 wave 都打 tag。

## 10. 舊 Kalibr repo 的版本控制

舊 repo：

```text
/home/point001/lemongrass/kalibr
```

預設不修改。

如果必須修改舊 repo，agent 必須先明確說明：

- 為什麼不能只讀取？
- 修改目的？
- 是否會影響 reference state？
- 是否需要建立 snapshot branch？

建議第一次遷移前在 Kalibr repo 建立 snapshot：

```bash
cd /home/point001/lemongrass/kalibr
git status --short
git branch snapshot/before-mscal-pivot
git tag kalibr-before-mscal-pivot
```

之後新功能不應進 Kalibr repo。

## 11. 忽略檔案策略

新 repo 應建立 `.gitignore`。

至少忽略：

```text
build/
cmake-build-*/
out/
reports/
*.log
*.tmp
.cache/
.vscode/
.idea/
__pycache__/
*.pyc
.DS_Store
```

對大型資料集：

```text
testdata/external/
datasets/
*.bag
*.bag.active
*.mcap
*.pcap
```

若需要追蹤小型 fixture，放入：

```text
testdata/fixtures/
```

並在 README 中說明來源與授權。

## 12. Agent 回報格式

每個 wave 完成時，agent 必須回報：

```text
Branch:
Commit(s):
Files changed:
Tests run:
Build status:
Known failures:
Next recommended branch:
```

範例：

```text
Branch: wave/phase1-scaffold
Commit: a1b2c3d docs: add product architecture baseline
Files changed: docs/*, README.md
Tests run: not applicable, docs only
Build status: not applicable
Known failures: none
Next recommended branch: wave/phase1-cmake-scaffold
```

## 13. Cursor / Agent 明確指令

在任何 implementation wave prompt 中都應包含：

```text
Before editing, check git status and create a dedicated branch.
After completing the wave and passing tests, create a git commit with a clear message.
Do not commit generated build artifacts or large datasets.
Do not modify the old Kalibr repo unless explicitly approved.
```

## 14. Done Criteria

版本控制完成標準：

1. 正確 branch。
2. working tree 在 commit 後乾淨，或只剩明確未追蹤且應忽略的檔案。
3. commit message 清楚。
4. 測試結果已回報。
5. 沒有大檔案誤加入。
6. 沒有修改舊 Kalibr repo。
