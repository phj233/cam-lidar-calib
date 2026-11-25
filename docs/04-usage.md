# 04 · 标定结果的使用

> 标定完成后，下游只需要认识**一个文件**：`data/result/extrinsic.yaml`。
> 本文说明产物规格、下游工具用法、Python 集成代码、去畸变规则与常见坑。采集与验收流程见 [00](00-calibration-procedure.md)，坐标推导见 [02](02-calibration-plan.md)。

---

## 1. 三份 YAML 产物的作用与分工

标定与去畸变流程一共涉及三份 YAML，各自职责明确、**外参 `T_l2c` 全程不变**：

| 文件 | 装了什么 | 对应哪类图像 | 核心使用场景 |
|---|---|---|---|
| **`extrinsic.yaml`**（主交付单文件） | 相机**原生** `K + D`、雷相外参 `T_l2c`（`R, t`）、精度指标与设备元信息 | **未去畸变的相机原图** | ① 实时点云投影（`projectPoints(..., K, D)`，免整图重采样不损画质）；② 像素/检测框反查 3D 距离（`undistortPoints` + `lookup`）；③ 纯 3D 坐标转换（`p_cam = R·p_lid + t` 及 `ex.inverse()`）；④ 工作室长期归档凭证 |
| **`intrinsics.yaml`** | 相机**原生** `K + D`、分辨率、视场角与重投影 RMS | **未去畸变的相机原图** | 供 `calib extract`（解外参）、`calib rectify`（去畸变）、`calib compare`（矫正对比）读取；注意 `rectify` 与 `compare` 现在也**支持直接传入 `extrinsic.yaml`** |
| **`intrinsics_rectified.yaml`** | 去畸变后的等效内参 **`K_new`** + **`D = [0,0,0,0,0]`** | **经 `rectify` 去畸变后的图** | 仅当你**先对图像做了去畸变**，又要往去畸变图上投点云或反查 3D 时使用（配 `extrinsic.yaml` 的 `T_l2c`），避免二次去畸变导致边缘偏移 |

> **为什么 `rectify` 会多出一份 `intrinsics_rectified.yaml`？**
> 3.6 mm 广角镜头桶形畸变较强，默认去畸变（`--alpha 0`）为了去掉四周黑边会把有效画面裁切并缩回 `1920×1080`（例如 `fx` 从 `1341` 变为 `K_new fx = 1040`），原图坐标映射关系随之改变，但原 `intrinsics.yaml` 与 `extrinsic.yaml` **不会被覆盖**。

### 1.1 主产物规格：`data/result/extrinsic.yaml`

一份文件同时包含外参、内参、精度指标与元信息，自描述、可归档、可复现：

```yaml
schema: v1
generated: '2026-11-20T14:44:32+08:00'
convention: 'p_cam = R @ p_lid + t | camera: OpenCV (x right, y down, z forward) | lidar: Livox (x forward, y left, z up)'
units: metre

T_lidar_to_camera:            # 4×4，LiDAR -> Camera
- [-0.025866, -0.999505,  0.017904,  0.12]
- [-0.035122, -0.016990, -0.999239, -0.04]
- [ 0.999048, -0.026475, -0.034665,  0.06]
- [ 0.0,       0.0,       0.0,       1.0]

R: [...]                      # 3×3，即 T_lidar_to_camera 左上角
t: [0.12, -0.04, 0.06]        # 平移，米

camera:
  width: 1920
  height: 1080
  distortion_model: brown5
  K: [[2069.0, 0.0, 959.5], [0.0, 2069.0, 539.5], [0.0, 0.0, 1.0]]
  D: [k1, k2, p1, p2, k3]
  hfov_deg: 49.782
  vfov_deg: 29.255

quality:                      # 标定可信度指标
  rms_m: 0.011
  rms_point_plane_cm: 1.1
  n_poses: 18
  rot_std_deg: 0.09
  trans_std_cm: 0.31

meta:
  board: 6x8x100mm
  camera_sn: 7F06590PAG94A91
  lidar_sn: 5CWD23324B04DQ1
  notes: 现场 A，三脚架，晴天
  source_files: [T_l2c.npz, intrinsics.yaml, T_l2c_report.md]
```

**必须记住的约定**

| 项 | 值 |
|---|---|
| 方向 | `T_lidar_to_camera`：`p_cam = R · p_lid + t`（反向用 `ex.inverse()`） |
| 相机系 | OpenCV：x 右、y 下、z 沿光轴向前 |
| 雷达系 | Livox：x 前、y 左、z 上（与 OpenCV 存在约 90° 固有轴系旋转，非装歪） |
| 单位 | **米**（Livox SDK 原始毫米已在 `livox_capture` 换算） |

---

## 2. 下游命令行工具

```powershell
$py = '.venv\Scripts\python.exe'

# 1) export：汇总 T_l2c.npz + intrinsics.yaml + report 为单文件 extrinsic.yaml
& $py -m calib export --board 6x8x100mm --cam-sn 7F06590PAG94A91 --lidar-sn 5CWD23324B04DQ1 `
    --notes "现场 A，三脚架" --out data\result\extrinsic.yaml

# 2) overlay：点云按距离染色（近红远蓝）叠加到图像
& $py -m calib overlay --image data\frames\scene.jpg --cloud data\clouds\scene.pcd `
    --out data\result\overlay.png --max-range 30 --radius 1 --alpha 0.85

# 3) lookup：像素反查 3D（支持单点、多点、矩形框、--json）
& $py -m calib lookup --cloud scene.pcd --pixel 1177 612
& $py -m calib lookup --cloud scene.pcd --box 1080 520 1280 700 --json

# 4) rectify：单张 / 递归整目录 / 视频去畸变（默认自动读取 data/result/extrinsic.yaml，也可显式指定 --extrinsic / --intrinsics）
#    单张
& $py -m calib rectify --src data\frames\scene.jpg --out data\frames\undist.jpg
#    批量递归矫正整个目录（保留子目录结构，如 pose_XX/image.jpg；加 --no-recursive 可仅扫顶层）
& $py -m calib rectify --src data\sessions_r2 --out data\sessions_r2_undist
#    批量去畸变 + 自动配对同目录 cloud.pcd / 同名 .pcd 生成「去畸变图 + 点云叠加」（自动用 K_new + D=0）
& $py -m calib rectify --src data\sessions_r2 --out data\sessions_r2_undist --overlay-cloud
#    直接对视频去畸变（支持 .mp4 / .avi / .mkv / .mov，映射表仅算一次）
& $py -m calib rectify --src raw.mp4 --out undist.mp4
#    保持原 K 与视野完全不变（四角可能留黑边，等价于 K_new = K, D = 0）
& $py -m calib rectify --src data\raw_images --out data\undist_images --keep-k

# 5) compare：生成畸变矫正前后对比图（BEFORE | AFTER | DIFF，默认读取 data/result/extrinsic.yaml）
& $py -m calib compare --src data\frames\scene.jpg --out data\result\cmp.png --no-grid --diff
# 无实测内参时可先合成畸变再矫正预览效果（图上会标注 SIMULATED）
& $py -m calib compare --src data\frames\scene.jpg --out data\result\cmp.png --simulate -0.22,0.06,0,0,0 --diff
```

> **批量去畸变说明**：
> - `--intrinsics` 与 `--extrinsic` 均支持直接传入 `extrinsic.yaml`（自动读取 `camera.K / camera.D`，启用 `--overlay-cloud` 或 `--cloud` 时同时读取 `T_lidar_to_camera`）；
> - `--src` 传目录时默认**递归扫描所有子目录**并在 `--out` 下保持原有相对目录结构，同分辨率图像自动复用 `initUndistortRectifyMap` 映射表；
> - 启用 `--overlay-cloud` 时，会在每张去畸变图旁同步生成 `<文件名>_overlay.png`（即使叠加 `--crop` 裁剪也会自动校正 `K_new` 光心偏移）；
> - 矫正后的等效内参默认写入 `data/result/intrinsics_rectified.yaml`（可用 `--out-intrinsics` 自定义路径）。

`lookup` 输出示例（合成场景，板心真值 4.000 m）：

```text
像素 1177,612  ->  距离 3.988 m
   相机系 (m): [0.4096, 0.1359, 3.9645]
   雷达系 (m): [3.8871, -0.3958, -0.3059]
   与视线夹角 0.11°，邻域内 7 点
```

---

## 3. Python 集成示例

### 3.1 读取产物

```python
from calib.common.artifacts import load

ex = load("data/result/extrinsic.yaml")
R, t, K, D = ex.R, ex.t, ex.K, ex.D
T_inv = ex.inverse()  # Camera -> LiDAR
```

### 3.2 点云 → 图像（叠加 / 可视化 / ROI）

```python
import cv2
import numpy as np

P = np.stack([cloud["x"], cloud["y"], cloud["z"]], axis=-1)  # 雷达系，米
Pc = P @ R.T + t
Pc = Pc[Pc[:, 2] > 0.2]                                     # 去掉相机身后
uv, _ = cv2.projectPoints(Pc, np.zeros(3), np.zeros(3), K, D)
```

### 3.3 图像像素 → 3D 射线（目标定位）

```python
# 1) 像素 -> 相机系单位射线（必须先去畸变）
xy = cv2.undistortPoints(np.array([[[u, v]]], np.float32), K, D).reshape(-1, 2)[0]
ray = np.array([xy[0], xy[1], 1.0])
ray /= np.linalg.norm(ray)

# 2) 用 lookup.py 的 KD 树在射线邻域匹配雷达点后，再转回雷达系：
# p_lid = R.T @ (p_cam - t)
```

### 3.4 什么时候需要去畸变（内参 vs 外参）

| 需求 | 使用产物 | 说明 |
|---|---|---|
| 把**雷达点云**投到原图上 | `T_l2c` + `K` + `D` | 直接 `projectPoints(..., K, D)`，**不要**先矫正图像（避免多余重采样损锐度） |
| 给下游检测/测量算法提供**无畸变直线图** | `K` + `D`（`calib rectify`） | 默认 `--alpha 0` 去黑边（视野略变）；`--keep-k` 视野不变（四角可能留黑边） |

**二次投影关键规则**：图像经 `calib rectify` 矫正后，畸变已归零且几何由 `K_new` 描述。若再往**已矫正图**上投点云，必须读取 `data/result/intrinsics_rectified.yaml` 的 **`K_new` + `D=0`**，否则等于二次矫正，边缘会系统性偏移：

```python
import yaml, numpy as np, cv2

d = yaml.safe_load(open("data/result/intrinsics_rectified.yaml", encoding="utf-8"))
K_new = np.array(d["K"], float).reshape(3, 3)
uv, _ = cv2.projectPoints(Pc, np.zeros(3), np.zeros(3), K_new, np.zeros(5))
```

---

## 4. 快速目视判据与经验换算

- **经验公式**：**4 m 处，外参平移差 1 cm ≈ 图像偏 3.4 px（3.6 mm 实测镜头 `f≈1341`）或 5 px（6 mm 镜头 `f≈2069`）**（`Δu ≈ f·Δx/Z`）。
- 看叠图时：偏几像素属正常；偏几十像素说明平移错了；越往画面边缘偏越多则多半是内参/畸变或图像缩放问题。
- 合成反证（`t.x` 故意错 20 cm）：叠图质心偏移 **97 px**（理论 103 px），正确外参仅偏 **6 px**；`lookup` 单点测距 3.988 m vs 真值 4.000 m（误差 0.3%）。

---

## 5. 常见坑与重标时机

| 坑 | 症状 | 处理 |
|---|---|---|
| **方向搞反** | 点云跑出画面或呈镜像 | 用 `T_l2c`；反向用 `ex.inverse()` |
| **图像被缩放** | 系统性偏移，越靠边越大 | `K`（含 `cx, cy`）需同步缩放，或直接用原分辨率 |
| **投影漏传 `D`** | 中心勉强对上、边缘明显偏移 | 原图投影必须 `projectPoints(..., K, D)` |
| **动态场景未同步** | 运动目标拖影/错位 | 相机 30 fps vs 雷达 10 Hz，需做时间同步（见 [02 §6](02-calibration-plan.md)） |
| **支架松动/拆装** | 全场景固定方向偏移 | 只要相机与雷达相对支架未动，标定长期有效；动过则需重标 |
