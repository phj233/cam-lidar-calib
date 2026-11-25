# cam-lidar-calib · 相机–激光雷达离线标定工具箱

相机 `192.168.1.107`（大华 DH-P20A1，200 万定焦枪机，与雷达同一刚性支架）
激光雷达 `192.168.1.99`（Livox HAP TX，120°×25°，45.2 万点/秒）

> 文档文件名用英文（避免路径问题），**正文为中文**。

## 文档导航

**每个主题只在一处展开，其它文档只做引用**。按场景查阅：

| 想做什么 | 看哪篇 | 负责的主题（单一事实来源） |
|---|---|---|
| **第一次上手 / 现场标定** | [docs/00-calibration-procedure.md](docs/00-calibration-procedure.md) | 现场作业手册：`.env` 配置、自检、一遍同步采集、解算验收、故障速查 |
| **查设备参数 / 网络 / SDK** | [docs/01-status-and-sdk.md](docs/01-status-and-sdk.md) | 硬件实测参数、固定设备 IP 与网络要求、两套 SDK 与构建环境 |
| **了解算法原理 / 精度上限** | [docs/02-calibration-plan.md](docs/02-calibration-plan.md) | 坐标系约定、视场与密度分析、平面标定原理、可观测性、精度上限、时间同步 |
| **查实现细节 / 测试与真机记录** | [docs/03-implementation-and-selftest.md](docs/03-implementation-and-selftest.md) | 模块清单、4 套自测结果、性能优化与关键 Bug、真机联调记录 |
| **标完后在业务里集成使用** | [docs/04-usage.md](docs/04-usage.md) | `extrinsic.yaml` / `intrinsics*.yaml` 分工、批量去畸变、下游工具与 Python 集成示例 |

> 新人建议顺序：先看本页「首次配置与快速开始」跑通无硬件自测 → 现场按 [00 作业手册](docs/00-calibration-procedure.md) 执行 → 标定完成后按 [04 使用指南](docs/04-usage.md) 接入下游。

## 现状

| 项 | 状态 |
|---|---|
| Livox SDK2 | ✅ 官方仓库 v1.2.5，VS2022 x64 编译通过 |
| 大华 NetSDK | ✅ `sdk/dahua_netsdk_v3.061/`，探针验证 DLL/端口/Init 全通 |
| 标定算法 + 工具链 | ✅ 4 套无硬件测试全绿（单测 24/24，端到端 0.19° / 1.7 cm） |
| 相机链路 | ✅ **已通**：DH-P20A1 / FW 2.800（实测 3.6 mm 广角），快照 1920×1080，RTSP 可解 |
| 标定板 | ✅ 现场板 **6 列 × 8 行，格距 100 mm**（板面 600 × 800 mm，内角点 5×7），已写入 `.env`；横竖两种朝向自动识别 |
| 雷达链路 | ✅ **已稳定打通**：SN `5CWD23324B04DQ1`，`dev_type=10`，实测 905k 点 / 2.03 s（约 447k 点/s），无掉电 |
| 网络 | ✅ 固定网段 `192.168.1.0/24`（相机 `.107`，雷达 `.99`），接入同网段后自动探测本机 IP（`HOST_IP` 可留空） |

## 首次配置与快速开始

### 1. 环境与 `.env` 配置

依赖：`numpy` / `scipy` / `opencv-python-headless` / `PyYAML`，见 [requirements.txt](requirements.txt)（支持 Python 3.11+）。

Windows x64 仓库已附带静态链接的 `tools/livox_capture/build/Release/livox_capture.exe`，**仅运行采集/标定/去畸变/叠图时无需安装 Visual Studio 或下载任何 SDK**，装好 Python 依赖即可开箱使用：

```powershell
# 1) 创建虚拟环境并安装依赖（使用 uv 或标准 python -m venv 均可）
uv venv .venv --python 3.12
uv pip install -r requirements.txt
# 若未安装 uv，可改用：
# python -m venv .venv ; .venv\Scripts\pip.exe install -r requirements.txt

$py = '.venv\Scripts\python.exe'

# 2) 复制模板并按现场填写（用编辑器打开，勿用 PowerShell Set-Content）
Copy-Item .env.example .env
# 必填项：CAM_PASS（相机密码）；其余默认已配好（HOST_IP 留空会自动探测本机网口 IP）

# 3) 验证生效配置（密码自动脱敏）
& $py -m calib config
```

### 2. 快速命令

统一入口 `python -m calib <命令>`（默认路径基于仓库根目录解析，可在任意目录执行；`python -m calib --help` 或 `<命令> --help` 查看全部参数）：

```powershell
$py = '.venv\Scripts\python.exe'

# 1) 无硬件自测
& $py -m calib test-unit          # 单元测试（24 用例）
& $py -m calib test-solver        # 外参求解器 5 个用例
& $py -m calib test-intrinsics    # 内参流水线
& $py -m calib test-pipeline      # 端到端（会话目录 -> 解算）

# 2) 相机连接与型号
& $py -m calib grab info

# 3) 全自动连续采集 + 一键完成内外参标定、叠图与打包（推荐）
#    默认静稳自动触发（停稳才拍、带防照片拖影与采后防晃校验），满 24 个有效位姿自动停并解算
& $py -m calib auto --dry-run                       # 预检参数与命令
& $py -m calib auto --target 26 --duration 0.5 --preview  # 附带本地网页实时预览 http://127.0.0.1:8765

# 3.5) 或按位姿手动单次采集，再分步解算
& $py -m calib collect --duration 1.0               # 单个位姿自动递增 pose_00, pose_01, ...
& $py -m calib intrinsics --images data/sessions    # 递归扫描 sessions 解内参
& $py -m calib extract --sessions data/sessions --iter 3
& $py -m calib overlay --image data\sessions\pose_00\image.jpg --cloud data\sessions\pose_00\cloud.pcd
& $py -m calib export --board 6x8x100mm --cam-sn 7F06590PAG94A91 --lidar-sn 5CWD23324B04DQ1

# 4) 已有外部数据导入成标准会话目录（可选）
& $py -m calib import --src data\raw --mode sessions --pair name

# 附：大华 NetSDK 探针（默认不登录，避免账号锁定）
tools\cam_probe\build\Release\cam_probe.exe
```

### 3. 全部子命令速查

| 分组 | 命令 | 用途 |
|---|---|---|
| 采集 | `auto` / `collect` / `grab` / `import` | 全自动连续定时采集并一键标定 / 单次同步采集 / 相机抓图 / 外部数据导入 |
| 相机 | `board` / `measure` / `intrinsics` / `rectify` / `compare` | 生成标定板 / 单图反推焦距 / 内参标定 / 图像去畸变 / 矫正前后对比 |
| 外参 | `extract` / `export` / `overlay` / `lookup` | 外参提取与解算 / 打包 `extrinsic.yaml` / 点云叠图 / 像素反查 3D |
| 自测与配置 | `test-unit` / `test-solver` / `test-intrinsics` / `test-pipeline` / `config` | 4 套无硬件自测 / 查看生效配置（密码脱敏） |

## 目录

```
calib/      标定工具包（Python，仅 numpy/scipy/opencv/PyYAML）
  common/     配置、PCD 读写、几何工具、产物读写
  camera/     设备访问、标定板、内参、畸变矫正
  capture/    抓图、一键同步采集、外部数据导入
  extrinsic/  求解、板面提取、打包、叠加、查询
  tests/      4 套自测（unit / solver / intrinsics / pipeline）
  cli.py      统一入口（python -m calib <命令>）
tools/
  livox_capture/   点云采集（C++ / Livox SDK2）
  cam_probe/       大华 NetSDK 探针（C++，默认不登录）
sdk/        第三方 SDK 本地目录（已 gitignore，仅重编 C++ 工具时需要，见下方下载与命名说明）
data/       标定板、抓图、点云、标定结果（默认产物在 data/result/）
docs/       中文文档
```

## SDK 获取与 C++ 编译（仅需重编采集工具时执行）

> 日常采集与标定直接复用 `tools/livox_capture/build/Release/livox_capture.exe` 即可，**无需下载 SDK 或编译**。只有在需要修改 C++ 源码或换平台重编时，才按以下步骤准备 `sdk/` 目录。

### 1. 下载与目录命名（⚠️ 注意大华 SDK 必须改名）

| SDK / 资料 | 用途 | 官方下载链接 | 必须放置的本地路径 |
| --- | --- | --- | --- |
| **Livox SDK2**（v1.2.5） | 编译 `tools/livox_capture`（必需） | <https://github.com/Livox-SDK/Livox-SDK2> | `sdk/Livox-SDK2/` |
| **Livox HAP 手册 & Viewer2** | 雷达排查与规格参考（可选） | <https://www.livoxtech.com/hap/downloads> | `sdk/livox/`（可选） |
| **大华 NetSDK（Win64 C++）** | 仅编译 `tools/cam_probe` 探针（主流程不用） | <https://support.dahuatech.com/tools/sdkExploit>（或 <https://open.dahuatech.com>） | **`sdk/dahua_netsdk_v3.061/`** |

放置要点：

1. **Livox SDK2**：直接克隆指定版本到 `sdk/Livox-SDK2`：
   ```powershell
   git clone --branch v1.2.5 https://github.com/Livox-SDK/Livox-SDK2.git sdk/Livox-SDK2
   ```
2. **大华 NetSDK（重点：原目录已改名）**：官方下载包（实测版本 `V3.061.0000001.0`，Win64）解压后原文件夹名带中文或长版本号，CMake/MSVC 含中文路径会报错，**必须重命名为纯 ASCII 路径 `sdk/dahua_netsdk_v3.061/`**，并确保目录结构满足：
   ```text
   sdk/dahua_netsdk_v3.061/
   ├── Include/Common/dhnetsdk.h
   ├── Lib/Win64/dhnetsdk.lib
   └── Bin/
   ```

### 2. 编译命令（Windows / VS 2022 x64）

```powershell
# Livox SDK2 写了 cmake_minimum_required(VERSION 3.0)，不兼容 CMake >= 4.0，
# 必须使用 CMake 3.x（例如 Visual Studio 2022 / Build Tools 自带的 CMake 3.31）
$cm = 'cmake'   # 若系统 PATH 是 CMake 4.x，请改为 VS2022 自带 cmake.exe 的完整路径

# 1) 先编译 Livox SDK2（产出 livox_lidar_sdk_static.lib 与 livox_lidar_sdk_shared.dll）
& $cm -S sdk\Livox-SDK2 -B sdk\Livox-SDK2\build -G "Visual Studio 17 2022" -A x64
& $cm --build sdk\Livox-SDK2\build --config Release

# 2) 编译点云采集工具 livox_capture（主流程必需）
& $cm -S tools\livox_capture -B tools\livox_capture\build -G "Visual Studio 17 2022" -A x64
& $cm --build tools\livox_capture\build --config Release

# 3) 可选：编译大华 NetSDK 探针 cam_probe（主流程不依赖）
& $cm -S tools\cam_probe -B tools\cam_probe\build -G "Visual Studio 17 2022" -A x64
& $cm --build tools\cam_probe\build --config Release
```

> ⚠️ 本机终端是 **PowerShell 5.1**，`Get-Content`/`Set-Content` 默认 GBK + UTF-8 BOM，
> 回写含中文的文件会永久损坏字符。**源文件/配置请用编辑器工具改，不要经 PowerShell 中转。**
