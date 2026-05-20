# Licensing Policy

## 1. 背景

目前專案雖然是私用、非商用，但未來可能商用。

因此從一開始就應採用商用友善的架構邊界。

## 2. 核心原則

`mscal_core` 應保持 permissive-license friendly。

建議未來考慮：

- MIT
- Apache-2.0
- BSD-3-Clause

實際 license 可稍後決定，但架構上應避免 GPL / restrictive code 進 core。

## 3. 不可進 core 的類型

- GPL implementation code
- 授權不明 code
- 大型研究 repo 的 copied source
- third-party solver internals
- ROS-specific code
- vendor SDK code

## 4. 可以作為 optional backend 的類型

若授權不確定或不適合商用：

- 放在 external backend
- 放在 process bridge
- 不 link 到 core
- 不作為 default required dependency

## 5. External Bridge 的授權優勢

外部 bridge 結構：

```text
mscal core
  export dataset
  call external tool
  import result
```

優點：

- core 不直接 link 對方 library
- 較容易替換
- 商用時可以移除
- 可以保留 private / research dependency 隔離

## 6. Clean-room Rewrite

若未來需要商用並深度整合某研究方法，建議：

1. 讀 paper / method
2. 寫 design spec
3. 寫 independent implementation
4. 使用自己的 tests
5. 不複製原始 repo source

## 7. Dependency Table Template

每個 dependency 都應記錄：

| Dependency | Role | License | Linked into core? | Optional? | Commercial risk | Notes |
|---|---|---|---|---|---|---|

## 8. 初步分類

| Dependency | 建議角色 | 備註 |
|---|---|---|
| Eigen | Core math dependency | 通常商用友善 |
| yaml-cpp | Core IO | 檢查 license |
| OpenCV | Backend / utility | 商用通常可用，但注意 modules |
| Ceres | Backend dependency | 通常可用 |
| Sophus | Geometry | 檢查 license |
| ImGui | GUI | 商用友善，但記錄版本 |
| GLFW | GUI | 商用友善 |
| Kalibr | Reference / backend bridge | 不進 core |
| iKalibr | External bridge first | 不進 core |
| LI-Calib | External bridge first | 不進 core |
| ROS | Adapter only | 不進 core |
| PCL | Adapter/backend only | 不進 core |

## 9. 實作要求

任何新增 dependency 必須說明：

- 為什麼需要
- 放在哪一層
- 是否 optional
- build flag
- license
- 是否進 public API

## 10. 商用前 Checklist

若未來要商用：

- audit all dependencies
- remove GPL-linked components from distributed binary
- replace bridges if necessary
- verify source attribution
- verify dataset licenses
- verify third-party target detector licenses
