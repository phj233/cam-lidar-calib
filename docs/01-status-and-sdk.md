# 01 · 硬件现状、网络与 SDK

> 单一事实来源：设备实测参数、网络拓扑、两套 SDK 验证记录、本机开发环境。

---

## 1. 硬件参数

### 1.1 相机：大华 DH-P20A1（`192.168.1.107`）

定焦枪机（无云台、无变焦），与雷达刚性固定，属一次性离线外参标定。以下为 2026-11-18 实测确认值：

| 项 | 实测 / 规格 | 说明 |
|---|---|---|
| 型号 / SN | `DH-P20A1` / `7F06590PAG94A91` | 实测为 **3.6 mm 广角镜头**（水平视场约 72°，存在明显桶形畸变） |
| 固件 / 硬件 / SoC | `2.800.0000000.12.R`（2021-04-30）/ V1.00 / `SSC335` | 厂商 Dahua |
| 主码流 / 子码流 | 1920×1080@30fps H.265 CBR 4 Mbps / 704×480 H.264 | **勿从 RTSP 提标定帧**（有压缩损失） |
| 抓图接口 | `snapshot.cgi?channel=1`（HTTP Digest） | 独立编码 1920×1080 JPEG（约 150–160 KB），本项目采用 |
| 曝光与图像选项 | 手动曝光（`ExposureMode=0, GainAuto=false, ExposureValue2=33` 最长 33 ms）；**无 WDR / 3DNR / LDC** | 桶形畸变真实存在，内参必须标 `k1,k2,p1,p2` |
| 登录锁定 | `LockLoginTimes=5`，`LoginFailLockTime=300` | 连续错 5 次锁 5 分钟，切忌盲试密码 |

- **可用 ISAPI 接口**：`magicBox.cgi`（`getDeviceType` / `getSystemInfo` / `getSoftwareVersion`）、`configManager.cgi`（`Encode` / `VideoInOptions` / `General`）、`snapshot.cgi`、RTSP。
- **本固件返回 HTTP 400 的接口**：`getProductDefinition`、`devVideoInput.cgi?action=getCaps`、`configManager` 的 `Picture` / `Camera` / `CameraParam`。

### 1.2 激光雷达：Livox HAP TX（`192.168.1.99`）

来源：HAP(TX) 用户手册 V1.2 + 2026-11-19 真机实测（SN `5CWD23324B04DQ1`，`dev_type=10` Industrial HAP）。

| 项 | 规格 | 对标定的影响 |
|---|---|---|
| 波长 / 量程 | 905 nm Class 1 / 150 m @10% | 避免直视窗口 |
| 近处盲区 | **0.5 m**（0.5–2 m 存在畸变） | 标定板必须放 **≥2 m** |
| FOV | **120°(H) × 25°(V)** | 竖直仅 ±12.5°，是重叠区瓶颈 |
| 测距精度 | 系统 **< ±3 cm**，随机 < 2 cm (1σ) @20 m | 外参精度的物理上限 |
| 角度精度 / 发散角 | 随机 < 0.1°；0.03°(H) × 0.28°(V) | — |
| 点云输出 | **452,000 点/秒**，10 Hz（约 4.5 万点/帧） | 单帧稀疏，静态累积 1–2 s |
| 供电与航插 | 9–18 V DC，典型 12 W，**峰值 26–40 W**；M12 针脚 1 红正、2/3 黑地 | 需 **≥12V/3A（建议 4A）**，锁紧螺母用扳手拧紧 |
| 数据同步 | 仅 **AUTOSAR 版 gPTP**（无 Announce/BMCA/PPS） | 静态标定不需要；动态融合需特配 `ptp4l` |

---

## 2. 网络要求与固定设备地址

相机与雷达位于同一局域网 **`192.168.1.0/24`**，电脑接入该网段即可（`.env` 中的 `HOST_IP` 可留空，工具会自动探测本机出口网卡 IP；仅多网卡冲突时需手动填写）：

| 设备 | 固定 IP / 端口 | 说明 |
|---|---|---|
| 大华相机 DH-P20A1 | `192.168.1.107`（80 / 554 / 37777） | Web/ISAPI、RTSP、大华私有协议 |
| Livox HAP TX | `192.168.1.99`（UDP 56000 / 57000） | 出厂默认 IP 为 `192.168.1.100`，本设备已固定为 `.99` |

- **带宽与防火墙**：HAP 点流约 6.3 MB/s（50–60 Mbps），优先走有线交换机（Wi-Fi 6 静态累积也可）。若 `livox_capture` 发现不了雷达，检查防火墙放行 UDP，并临时关闭 VPN / 代理软件的 TUN 模式。

---

## 3. SDK 获取与验证

### 3.1 Livox SDK2（✅ 已编译通过）
- 官方仓库：<https://github.com/Livox-SDK/Livox-SDK2>（放置于 `sdk/Livox-SDK2/`，实测 tag `v1.2.5` / commit `c0796f0`）。
- VS2022 x64 Release 已编出 `livox_lidar_sdk_static.lib`（12.6 MB）、`livox_lidar_sdk_shared.dll` 与 8 个示例；配套 HAP 官方手册 PDF 可从 <https://www.livoxtech.com/hap/downloads> 下载并放于 `sdk/livox/`。
- **编译注意**：SDK 写着 `cmake_minimum_required(VERSION 3.0)`，CMake ≥4.0 会报错，必须用 VS 自带 CMake 3.31.6。

### 3.2 大华 NetSDK（✅ 探针已验证）
- 官方下载：<https://support.dahuatech.com/tools/sdkExploit>（或大华开放平台 <https://open.dahuatech.com>），选择 Windows 64 位设备网络 SDK（C++），实测版本 `V3.061.0000001.0`。
- **本地路径（须重命名）**：解压后的原中文/长版本号目录必须重命名为纯 ASCII 路径 `sdk/dahua_netsdk_v3.061/`（其下包含 `Include/Common/dhnetsdk.h`、`Lib/Win64/dhnetsdk.lib`、`Bin/`）。
- `tools/cam_probe` 已实测：`dhnetsdk.dll` 文件版本 `3.6.1.26538`、`192.168.1.107:37777` 可连、`CLIENT_Init` 成功（默认不登录防锁定）。
- **选型**：静态标定走 ISAPI `snapshot.cgi` 足够（零第三方依赖），NetSDK 仅在未来需要帧级时间戳或硬触发时引入。

---

## 4. 构建与运行环境要求

| 工具 | 要求 | 说明 |
|---|---|---|
| CMake | **3.x**（如 VS 2022 自带 CMake 3.31） | CMake ≥4.0 不兼容 Livox SDK2（`cmake_minimum_required(VERSION 3.0)`） |
| MSVC | Visual Studio 2022 Build Tools（x64） | `livox_capture` / `cam_probe` 均为 0 warning |
| Python | 3.11+（仓库 `.venv` 为 3.14） | 仅依赖 `numpy` / `scipy` / `opencv-python-headless` / `PyYAML`（见 `requirements.txt`） |

> **Windows PowerShell 5.1 编码注意**：`Get-Content`/`Set-Content` 默认按 GBK 读写且写 UTF-8 带 BOM，中转含中文的文件会永久损毁字符。**所有源码与 `.env` 修改请用编辑器。**
