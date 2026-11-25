# 00 · 标定作业手册

> 从零到交付的现场操作手册：做什么 → 敲什么 → 期望输出 → 不合格怎么查。
> 硬件与网络参数见 [01](01-status-and-sdk.md)，原理与判据见 [02](02-calibration-plan.md)，产物与集成见 [04](04-usage.md)。

---

## 1. 全流程总览

| 阶段 | 耗时 | 核心命令 | 主要产出 |
|---|---|---|---|
| 0 · 准备与自检 | 5 min | `config` / `test-unit` / `grab info` | 配置与设备可达 |
| 1 · **全自动一键标定（推荐）** | **3–5 min** | `auto --target 24 --interval 3 --duration 1` | 全部位姿 + `intrinsics.yaml` + `extrinsic.yaml` + `overlay.png` |
| 2 · 或分步执行（排查/补采） | 5–15 min | `collect` → `intrinsics` → `extract` → `export` | 同上 |
| 3 · 人工核验与归档 | 5 min | 检查 `overlay.png` / `lookup` | 归档三件套 |

全程场景静止，**不需要**相机与雷达硬件时间同步；**相机+雷达支架全程固定不动，只移动标定板**。

---

## 2. 事前准备与自检

### 2.1 器材清单
- **标定板**：6 列 × 8 行、格距 **100 mm**（板面 600 × 800 mm，内角点 5×7），贴在**硬质平板**上（铝塑板/亚克力/五合板，平整度 ≤2 mm，勿用纸板）。
- **标定板固定方式**：全程**只移动标定板，切勿移动相机+雷达支架**。标定板可固定在独立支架或靠在椅子/箱子上；若两人配合手持，需抵稳身体/固定物保持静止，并用 `--duration 0.5` 缩短单次累积时间。
- **雷达电源**：**12 V / ≥3 A（建议 4 A）** + M12 航插线（针脚 1 红正、2/3 黑地，锁紧螺母用扳手拧紧；上电后等 30 s 再连）。
- **卷尺（≥5 m）** 与电脑：将电脑与相机（`192.168.1.107`）、雷达（`192.168.1.99`）接入同一 `192.168.1.0/24` 网段，并将电脑 IP 填入 `.env` 的 `HOST_IP`。

### 2.2 配置 `.env` 与环境自检

首次运行前确保仓库根目录存在 `.env`（从 `.env.example` 复制，用编辑器填写 `CAM_PASS`、`HOST_IP`、标定板规格等），并用 `config` 确认读取无误：

```powershell
$py = '.venv\Scripts\python.exe'

# 0) 检查生效配置（密码自动脱敏）
& $py -m calib config

# 1) 无硬件自测
& $py -m calib test-unit          # 期望：22/22 OK
& $py -m calib test-solver        # 期望：用例 1–4 True
& $py -m calib test-pipeline      # 期望：0.194° / 1.73 cm 通过（约 7 s）

# 2) 相机与雷达连通性
& $py -m calib grab info          # 期望：型号 DH-P20A1 + SN
ping 192.168.1.99
& $py -m calib collect --dry-run  # 预检同步采集命令与输出目录
```

> 若更换标定板，需同步修改 `.env` 的 `BOARD_COLS` / `BOARD_ROWS` / `SQUARE_MM`（`SQUARE_MM=0` 时脚本会主动中止防误算）。不确定格距时，量 4 格总长除以 4，或正对镜头 2.0 m 拍一张跑 `python -m calib measure <img> --distance 2.0 --auto` 反推。任何子命令均可加 `--help` 查看完整参数。

### 2.3 导入外部数据（可选）

若图像与点云来自其他程序，用 `import` 统一配对、校验 PCD 头部并落成标准会话目录：

```powershell
& $py -m calib import --src data\raw --dry-run                      # 先看配对，不写盘
& $py -m calib import --src data\raw --mode sessions --pair name    # 按文件名数字配对（或 --pair order）
& $py -m calib import --src data\raw_intr --mode intrinsics         # 仅导入内参图（检查同分辨率）
```

| 类型 | 支持格式 | 说明 |
|---|---|---|
| 图像 | `.jpg .jpeg .png .bmp .tif .tiff` | 内参与外参必须同相机、同分辨率 |
| 点云 | `.pcd`（`ascii` / `binary` 未压缩） | 必须含 `x y z` 字段 |
| 不支持 | `binary_compressed`、`.lvx2 .bag .ply` | 用 `pcl_convert_pcd_ascii_binary` 或 Open3D / LivoxViewer2 先转为未压缩 PCD |

---

## 3. 内参标定

抓图统一走 `snapshot.cgi`（全分辨率 JPEG，勿从 H.265 RTSP 提帧）；确认曝光不过曝/不欠曝（白色格不能糊成一片）。

### 3.1 采集（20–25 张）
- 覆盖画面 **四角 + 中心**，左右/上下倾角 ±30°；
- 距离 **1.6–4 m**，每张板宽占画面 **≥15%**；
- 横竖混摆均可（自动识别 5×7 / 7×5）。

```powershell
# 每摆好一个位姿执行一次（文件名自动递增 b_000.jpg, b_001.jpg, ...）
& $py -m calib grab snap --count 1 --out data\intrinsics --prefix b_

# 解算内参并反推焦段（支持递归扫描，也可直接传 data\sessions 复用外参采集图）
& $py -m calib intrinsics --images data\intrinsics --out data\result\intrinsics.yaml
```

### 3.2 期望输出与判据

```text
图 22 张，重投影 RMS 0.213 px  (1920x1080)
fx=2065.5  fy=2065.3  cx=959.8  cy=539.2
反推视场: 水平 49.7°  垂直 29.2°
  6 mm @2.9um(1/2.8"): 理论 49.8°x29.2°  差 +0.1°/+0.0°  <- 最接近
```

| 项 | 合格线 | 不合格处理 |
|---|---|---|
| 重投影 RMS | **< 0.3 px** | 加拍边缘位姿；删掉输出中误差最大的 2–3 张重跑 |
| 可用张数 | **≥ 12** | 补拍 |
| FOV 与理论值吻合 | **差 < 2°** | 差太大说明 `.env` 中 `SQUARE_MM` 填错 |

> 记下焦段：**6 mm**（垂直 29.2°）与雷达 25° 基本重合；**3.6 mm**（垂直 47°）画面上下各约 23% 无雷达点。

---

## 4. 外参采集与解算

### 4.1 位姿约束与分布（18–24 个）
- **在雷达竖直 ±12.5° 带内**：6 mm 镜头≈全画面；3.6 mm 镜头≈中间 53%。
- **距离 2.0–6.0 m**：不要近于 1.8 m（800 mm 高的板上下沿会超出雷达视场），板宽占画面 ≥15%。
- **姿态分散**：至少 3 组法向两两夹角 >30°（绕两轴各倾 20–30°，但板面仍大致朝向镜头，勿侧放）。

| 距离 | 位姿数 | 摆放 |
|---|---|---|
| 2.0–2.5 m | 5 | 左/中/右 + 上倾/下俯 |
| 3.0–3.5 m | 6 | 左/中/右 × 上倾/下俯 |
| 4.5–5.0 m | 5 | 左/中/右 |
| 5.5–6.0 m | 4 | 中、左/右（远距约束） |

### 4.2 全自动连续采集与一键标定（推荐）

默认采用 **静稳自动触发模式（`--mode still`）**：不用追着倒计时跑，人按自己节奏挪板，停稳后自动触发采集，自带**防照片拖影检测**与**采后防晃校验**（阈值默认已适配手持微晃）：

```powershell
# 预检参数与命令（不连硬件）
& $py -m calib auto --dry-run

# 默认静稳模式：停稳自动采，空画面/拖影/大幅晃动/重复帧自动丢弃，满 24 个有效位姿自动停并解算打包
& $py -m calib auto --target 24 --duration 1.0

# 手持标定板推荐：静稳触发 + 0.5 s 累积 + 开启低延迟本地网页预览（浏览器打开 http://127.0.0.1:8765 或手机访问同局域网 IP）
& $py -m calib auto --target 26 --duration 0.5 --preview --cam-sn 7F06590PAG94A91 --lidar-sn 5CWD23324B04DQ1

# 如偏好固定间隔倒计时，可切定时模式（同样带防拖影、采后防晃校验与可选 --preview）
& $py -m calib auto --mode timer --interval 3.0 --duration 1.0 --preview
```

- **三道自动质检**：
  1. **拍前静稳**：连续两帧角点位移 `≤ 12 px`（`--still-px`）才触发采集，从源头避免拖影；
  2. **防照片拖影/虚焦**：计算棋盘区域两正交方向的锐度，低于 `--min-sharpness 2.0` 直接丢弃；
  3. **采后防晃校验**：雷达采集结束瞬间再抓一张图比对，若位移超过 `--max-drift-px 15` px（手持 3 m 处约 2 cm，适配微晃同时拦住提前放板或大幅抖动）或板已离画，自动丢弃该位姿；传 `0` 可关闭单项校验。
- **自动去重与 5 区覆盖**：空画面自动删；相对上一位姿板心位移 `< 35 px` 的重复帧自动忽略；每帧实时提示 `左上 / 右上 / 中心 / 左下 / 右下` 覆盖进度。
- **提前结束与续采**：随时 `Ctrl+C` 停止（满 `--min-poses 12` 仍会自动解算），中断后可加 `--resume` 续采。
- **单次手动采集（备选）**：用 `python -m calib collect --duration 1.0`（支持 `--dry-run` / `--name pose_07` / `--no-check` / `--keep-failed`），采完再依次跑 `intrinsics --images data\sessions`、`extract --iter 3`、`export`。
- 采集失败默认自动清理半成品目录；若不小心碰了相机+雷达支架，**前面数据全部作废，从头重来**。
- 如需手动分步排查单侧问题：先 `calib grab snap --count 1 --out data\sessions\pose_07 --prefix image`，再 `livox_capture.exe --host-ip <本机IP> --duration 2 --out data\sessions\pose_07\cloud.pcd --lidar-ip 192.168.1.99`。

### 4.3 解算

```powershell
& $py -m calib extract --sessions data\sessions --iter 3 --out data\result\T_l2c.npz
```

期望每轮收敛输出：`[第 2 轮] 位姿 20，RMS 1.03 cm，旋转±0.079° 平移±0.31 cm`。

| 指标 | 合格线 | 常见原因 |
|---|---|---|
| 有效位姿数 | **≥ 18** | 个别位姿被跳过（见下方跳过原因） |
| 点到面 RMS | **≤ 1.5 cm** | 板翘曲、采集时抖动、位姿太少 |
| 初值→精修修正量 | 几度 / 十几厘米量级 | 修正过大说明初值离谱或提取异常 |

**跳过原因速查**：
- `深度筛选后只剩 N 点` → 初值偏差过大，或该位姿板太远；
- `落在板四边形内的点只有 N 个` → 板超出雷达 ±12.5° 视场或太小；
- `降级路径法向差 X°` → 该位姿提取错误，剔除该目录；
- 图像模糊导致 PnP 误杀时可适当放宽 `--max-pnp-rms 4.0`（默认 3.0）。

---

## 5. 验证与归档

```powershell
# 1) 点云叠图（4 m 处平移差 1 cm ≈ 图像偏 5 px）
& $py -m calib overlay --image data\sessions\pose_03\image.jpg `
    --cloud data\sessions\pose_03\cloud.pcd --out data\result\overlay.png

# 2) 像素反查距离，拿卷尺抽查比对（差 > 5 cm 需排查）
& $py -m calib lookup --cloud data\sessions\pose_03\cloud.pcd --pixel 960 540

# 3) 打包单文件产物
& $py -m calib export --npz data\result\T_l2c.npz `
    --intrinsics data\result\intrinsics.yaml --report data\result\T_l2c_report.md `
    --board 6x8x100mm --cam-sn 7F06590PAG94A91 --lidar-sn 5CWD23324B04DQ1 `
    --notes "现场 A，三脚架" --out data\result\extrinsic.yaml
```

- **留出法**：临时移走 3 个位姿目录重跑 `extract`，预测残差应 ≤3 cm / ≤0.4°。
- **验证不合格排查顺序**：
  - 整片点云固定方向偏移 → 查平移 `t` / 采集时板是否晃动 / 外参方向是否用反；
  - 越靠边缘偏越多 → 查内参 `K`/`D` 或图像是否被缩放；
  - 仅个别位姿残差极大 → 剔除该位姿重算；
  - 旋转对但平移漂移 → 查位姿法向多样性是否不足（秩 2）。
- **产物文件分工**（详见 [04 §1](04-usage.md)）：
  - `extrinsic.yaml`：主交付单文件（含原生 `K + D` 与外参 `T_l2c`），直接用于原图点云投影、像素反查 3D 与坐标转换；
  - `intrinsics.yaml`：相机原生内参，供 `extract`、`rectify`（批量去畸变）、`compare` 使用；
  - `intrinsics_rectified.yaml`：执行 `calib rectify` 后自动生成（`K_new + D=0`），仅用于往**已去畸变图像**上投影点云。
- **归档三件套**：`extrinsic.yaml` + `overlay.png` + 一张现场支架照片。

---

## 6. 全流程故障速查

| 阶段 | 现象 | 原因与处理 |
|---|---|---|
| 雷达 | `exit=3` 未发现设备 | 查供电、网段、`HOST_IP` / `--host-ip` 是否为当前电脑在 `192.168.1.0/24` 的实际 IP |
| 雷达 | 跑 1–2 s 失联 / `exit=4` 无点云 | **供电不足**：换 ≥12V/3A（建议 4A）电源、拧紧 M12 螺母、上电等 30 s；必要时退出代理软件 |
| 相机 | HTTP 401 | 填 `.env` 的 `CAM_PASS`（连续错 5 次锁 5 分钟） |
| 内参 | 检出少 / RMS 大 / FOV 不符 | 查板平整度、光照、留边；FOV 差大则复核 `SQUARE_MM` |
| 外参 | 位姿被跳过 / RMS 偏大 | 确认板在雷达 ±12.5° 内、距离 ≥2 m、采集期间完全静止 |
| 外参 | 报“法向秩 2/3”或不可观测 | 姿态过于单一，补拍不同倾角位姿 |
| 使用 | 点云跑出画面 / 边缘对不上 | 确认用 `T_l2c`（反向 `ex.inverse()`），且投影带 `D` |
