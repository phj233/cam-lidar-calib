# 03 · 实现状态、自测报告与真机记录

> 单一事实来源：代码模块清单、4 套自动化测试结果、关键性能优化与 Bug 修复、C++ 工具说明、真机联调与外部数据评估。

---

## 1. 已实现模块

统一入口 `python -m calib <命令>`（`python -m calib --help` 查看全部），默认路径均基于仓库根目录 `ROOT` 解析，可在任意目录运行：

| 分组 | 模块 / 工具 | 说明 | 状态 |
|---|---|---|---|
| 采集 | `calib/capture/auto.py` + `preview.py` | **全自动连续采集 + 网页实时预览 + 一键标定**（静稳触发、防拖影、采后防晃、5 区覆盖、自动解算打包叠图） | ✅ 单测通过 |
| 采集 | `calib/capture/collect.py` | **一键同步采集**（并发抓图 + 雷达点云 + 现场棋盘快检 + 失败自动清理） | ✅ 单测通过 |
| 采集 | `calib/capture/grab.py` | 相机 ISAPI 抓图 / 设备信息 / RTSP | ✅ 真机实测 |
| 采集 | `calib/capture/import_raw.py` | 外部图像 + PCD 按名/按序配对与头部校验 | ✅ 单测通过 |
| 相机 | `calib/camera/client.py` | ISAPI Digest + RTSP（URL 凭证转义 + 日志脱敏） | ✅ 真机实测 |
| 相机 | `calib/camera/intrinsics.py` | 双向棋盘标定 + 离群图自动剔除 + FOV 反推焦段 | ✅ 自测通过 |
| 相机 | `calib/camera/{board,measure,rectify,compare}.py` | 1:1 制板（带 100 mm 校验尺）/ 单图反推焦距 / 畸变矫正与对比 | ✅ 自测通过 |
| 外参 | `calib/extrinsic/{extract,solve,synth}.py` | 迭代缓存提取 + 向量化凸包圈点 + Kabsch/Huber 求解 | ✅ 自测通过 |
| 外参 | `calib/extrinsic/{export,overlay,lookup}.py` | 打包 `extrinsic.yaml` / 向量化叠图 / 像素反查 3D | ✅ 单测通过 |
| 公共 | `calib/common/{config,pcd,geometry,artifacts}.py` | `.env` 配置（GBK 容错）/ PCD 读写 / 几何工具 / 产物读写 | ✅ 单测通过 |
| C++ | `tools/livox_capture/` | Livox SDK2 点云采集（0 warning，binary PCD，单位已转米） | ✅ 真机出流 |
| C++ | `tools/cam_probe/` | 大华 NetSDK 探针（0 warning，默认不登录防账号锁定） | ✅ 真机探通 |

---

## 2. 自动化测试结果（2026-11-24）

### 2.1 总览

| 命令 | 覆盖内容 | 结果与耗时 |
|---|---|---|
| `python -m calib test-unit` | `config` / `extract` / `overlay` / `lookup` / `import_raw` / `collect` / `auto` / `preview` / `rectify` / `6×8&8×6` 混摆与递归扫图（22 用例） | ✅ 22/22 |
| `python -m calib test-solver` | 标称、噪声敏感性、留出法、退化检测、位姿数量对比 | ✅ 全绿，**16.4 s** |
| `python -m calib test-intrinsics` | 12 / 25 张 1080p 合成棋盘（含 50% 旋转 90°） | ✅ 通过，**33.9 s** |
| `python -m calib test-pipeline` | 10 位姿合成会话目录（含 90° 混摆），3 轮迭代 | ✅ 通过，**7.2 s** |

### 2.2 外参求解器（`test-solver`）
标称条件：12 位姿，雷达测距噪声 1.5 cm，像素噪声 0.2 px，30% 背景离群点。

| 用例 | 结果 |
|---|---|
| 1 · 标称条件 | 旋转误差 **0.41°**，平移误差 **2.02 cm**，点到面 RMS **1.06 cm** |
| 2 · 噪声敏感性（0.5→5.0 cm） | 0.28°/1.4 cm → 1.20°/5.9 cm，单调递增 |
| 3 · 留出法（留 3 位姿） | 旋转 **0.10°**，平移 **1.86 cm**，留出 P95 残差 2.11 cm |
| 4 · 退化场景 | 秩 1（全平行）直接拒绝；秩 2 识别弱约束方向并告警 |
| 5 · 位姿数量 vs 精度 | 6 位姿 0.26°/1.53 cm；**18 位姿 0.22°/1.12 cm；24 位姿 0.20°/0.70 cm** |

### 2.3 端到端会话流水线（`test-pipeline`）
生成标准 `image.png + cloud.pcd` 会话目录，用卷尺级粗初值（偏 **8.00° / 21.66 cm**）启动：

| 迭代 | RMS | 旋转误差 | 平移误差 |
|---|---|---|---|
| 初值 | — | 8.00° | 21.66 cm |
| 第 1 轮 | 8.32 cm | 0.791° | 5.55 cm |
| 第 2 轮 | 1.04 cm | **0.230°** | **1.20 cm** |
| 第 3 轮 | 1.04 cm | **0.194°** | **1.73 cm** |

### 2.4 内参流水线（`test-intrinsics`）与双向朝向
1920×1080 合成图，真值 `fx=2069`（6 mm 镜头，一半图像旋转 90°）：
- **12 张**：`fx=2065.3`（误差 **0.178%**），RMS **0.212 px**；
- **25 张**：`fx=2070.9`（误差 **0.090%**），RMS **0.224 px**；FOV 反推 49.7°×29.2°（与 6 mm 理论值吻合 0.1°）。
- **双向朝向结论**：`findChessboardCornersSB` 对 `(c-1, r-1)` 与 `(r-1, c-1)` 常同时返回 True，正方形格子下两者位姿等价；内参阶段用单应残差兜底 + 离群图自动剔除（>5× 中位数且 >1 px），外参阶段用 PnP 重投影残差裁决。

### 2.5 关键性能优化记录
- **角点快检**：`detect_corners` 改为常规 flags（`NORMALIZE_IMAGE | ACCURACY`）优先，失败才降级 `CALIB_CB_EXHAUSTIVE`；`detect_board` / `_board_pose` 在首朝向残差 `<= 0.5 px` 时提前终止。
- **迭代缓存与向量化**：`extract.py` 迭代前一次性加载 PCD 并缓存 PnP 位姿（`PreparedSession`），凸包判点改为纯 NumPy 叉积向量化；`overlay.py` 改为按距离由远到近的圆盘偏移批量着色。

---

## 3. 开发与冒烟中修掉的关键 Bug

1. **固有 约 90° 轴系旋转**：第一版合成真值误设旋转接近单位阵，暴露了“卷尺平移 + 无旋转”初值必然发散的问题。
2. **平移方程符号反转**：平面约束 `n·t = d_lid − d_cam` 误写为 `-(d_lid + d_cam)`，表现为残差大且对噪声不敏感。
3. **未剔除背景离群点**：把 RANSAC 全部输入点送进优化导致 RMS 53 cm，改为仅用内点后降至 约 1.0 cm。
4. **圈点过严与降级路径漏转法向**：原始四边形容差不足，改为质心放大 1.3× 并加降级路径；修复降级路径中雷达系法向未先左乘 `R_l2c` 再与相机法向比对的 bug。
5. **OpenCV / YAML 边界问题**：`SOLVEPNP_IPPE` 传 float32 静默失败（已强制 float64）；PnP 残差上限改为 `--max-pnp-rms`（默认 3.0 px）；内参改用 `yaml.safe_load` 支持跨行数组。
6. **配置与路径健壮性**：统一默认板规格为 `6×8 / 100 mm`；修复空环境变量误回退 `.env`；RTSP URL 凭证改用 `urllib.parse.quote` 转义；所有 CLI 默认路径改基于 `config.ROOT`。

---

## 4. C++ 工具说明

- **`tools/livox_capture`**：链 `livox_lidar_sdk_static.lib`，输出 binary PCD（26 字节/点：`x,y,z` float32 米、`intensity` float32、`tag` uint16、`t` float64 相对首点秒数）。退出码：`0` 成功 / `1` 参数错 / `2` SDK 初始化失败 / `3` 未发现雷达 / `4` 无数据 / `5` 写盘失败。
- **`tools/cam_probe`**：默认不登录（防 5 次失败锁定 5 分钟）；通过 PE `VS_FIXEDFILEINFO` 读准确版本号（3.6.1.26538）。因 `dhnetsdk.h` 为 GBK 而源码为 UTF-8，编译需带 `/utf-8 /wd4819 /wd4828`。

---

## 5. 真机联调与外部数据评估

### 5.1 Livox HAP TX 真机联调（2026-11-25 复核通过）
- **双端已稳定打通**：SN `5CWD23324B04DQ1`，**`dev_type=10`（Industrial HAP）**（SDK2 v1.2.5 直接兼容）；早期供电不足掉电问题已解决，2 秒实采稳定收到 **905,329 点 / 2.027 s**（约 446.6k 点/s，接近标称 452k），`ping` 0% 丢包，PCD 写出与 Python 解析均正常。
- **叠加预检确认**：用粗初值（`R_axis + [0, -18, 0] cm`）叠加实景确认镜头为 **3.6 mm 广角**（雷达竖直重叠区位于画面中间约 55% 高度），支架安装偏角仅约 2–3°，远在求解器 ±10° 收敛容差内。
- **采集参数注意**：实测 `frames=1`（SDK 未按帧切分），现场采集统一使用 `--duration` 累积模式，不要使用 `--frames`。

### 5.2 外部数据集评估（历史记录，原目录已清理）
343 组图像+PCD 可被 `import` 直接导入且棋盘 343/343 检出，但**不可用于正式标定**（仅作冒烟测试）：

| 问题 | 实测数据 | 后果 |
|---|---|---|
| 点云严重丢包 | 中位仅 **2,972 点/帧**（正常 约 4.5 万） | 板面拟合噪声大，单帧残差最高 13.7 cm |
| 位姿多样性不足 | 距离仅 **3.23–3.76 m**，法向奇异值比 `[1, 0.244, 0.078]` | 接近秩 2，沿视线平移失控，解出不可能的 `z=+123 cm` |
| 无法做内参 | 板心全在画面中心区域（x 37–44%，y 35–58%） | 四角无覆盖，畸变系数无法约束 |

---

## 6. 下一步（直接进入现场举板标定）

双端硬件与参数均已对齐，举标定板运行一键全自动标定即可产出正式 `intrinsics.yaml`、`extrinsic.yaml` 与 `overlay.png`：

```powershell
.venv\Scripts\python.exe -m calib auto --target 26 --duration 0.5 --cam-sn 7F06590PAG94A91 --lidar-sn 5CWD23324B04DQ1
```
（其中约 20 个位姿放在画面中间 55% 雷达重叠带，另补 4–6 个位姿覆盖 3.6 mm 镜头上下四角边缘畸变。）
