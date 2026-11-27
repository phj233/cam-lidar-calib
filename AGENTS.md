# AGENTS.md · cam-lidar-calib 项目开发与协作指南

> 本文档面向接手本仓库的开发者与 AI 编程助手，汇总项目背景、架构、环境红线、算法约定与验证命令。

---

## 1. 项目概况与硬件基线

本项目为 **大华 DH-P20A1 相机 × Livox HAP TX 激光雷达** 离线内外参标定工具链，服务于工作室长期复用：

- **相机（大华 DH-P20A1）**：固定 IP `192.168.1.107`（端口 80 / 554 / 37777），200 万定焦枪机（1920×1080，实测 **3.6 mm 广角镜头**，无云台、无变焦、无硬件畸变校正 LDC，雷达竖直重叠区约在画面中间 55%）。标定抓图统一走 ISAPI `snapshot.cgi`（全分辨率 JPEG，勿从 H.265 RTSP 提帧）。注意：连续登录失败 5 次会锁定 5 分钟。
- **激光雷达（Livox HAP TX）**：固定 IP `192.168.1.99`（UDP 56000 / 57000），`dev_type=10`（Industrial HAP），FOV `120°(H) × 25°(V)`，452k 点/s（10 Hz），近处盲区 0.5 m（标定板必须放 ≥2 m），测距系统误差 `<±3 cm @20 m`。需 **≥12 V / 3 A（建议 4 A）** 电源与拧紧的 M12 航插。当前支架为**雷达在上、相机在下（高度差约 18 cm，`LIDAR_OFF_Y=-18`）**。
- **标定板**：现场板为 **6 列 × 8 行** 方格、格距 **100 mm**（内角点 5×7），配置在根目录 `.env`。全链路同时支持 `6×8` 与 `8×6` 横竖混摆。
- **标定方式**：相机 + 雷达刚性支架全程固定不动，只移动标定板；静态场景无需硬件时间同步。

---

## 2. 开发工具与环境红线（必须遵守）

1. **按需使用 PyCharm MCP**：仅在正式运行项目、做 IDE 静态检查（`get_file_problems`）或符号级重构时调用 PyCharm MCP；日常简单查询与单条 CLI 命令直接通过终端执行，避免额外开销。
2. **保护 `uv` 与 `.venv` 环境**：
   - Python 环境位于仓库 `.venv`（Python 3.14，由 `uv` 管理），仅依赖 `numpy` / `scipy` / `opencv-python-headless` / `PyYAML`（见 `pyproject.toml`）。
   - 执行 Python 一律使用 `.venv\Scripts\python.exe`（或 PyCharm 配置的同一 `.venv` 解释器）。
   - **禁止**随意切换/覆盖解释器、改动 `uv` 全局基底或私自安装破坏 `.venv` 的第三方包；确需增删依赖时必须先确认并通过 `uv` 管理。
3. **PowerShell 5.1 编码红线**：本机 Windows PowerShell 5.1 的 `Get-Content` / `Set-Content` 默认 GBK 且写 UTF-8 带 BOM，中转含中文文件会永久损毁字符。**所有代码、配置（含 `.env`）与文档必须用编辑器/文件工具按 UTF-8（无 BOM）直接读写。**
4. **敏感信息保护**：相机密码仅存根目录 `.env`（已被 `.gitignore` 排除），任何日志、报告、异常信息、文档与提交记录中严禁明文输出 `CAM_PASS`（RTSP URL 需先 `quote` 再脱敏）。
5. **C++ 编译约定**：
   - Livox SDK2（`sdk/Livox-SDK2`）写有 `cmake_minimum_required(VERSION 3.0)`，不兼容 CMake ≥4.0，编译必须使用 CMake 3.x（如 VS 2022 Build Tools 自带 CMake）。
   - `tools/cam_probe` 因大华头文件 `dhnetsdk.h` 为 GBK、源码为 UTF-8，保留 MSVC `/utf-8 /wd4819 /wd4828`。
6. **文档编写约定**：
   - `docs/00`–`04` 遵循**单一事实来源**，避免跨文档重复粘贴。
   - 中文 Markdown 中不要用成对英文波浪号 `~` 表示范围（GFM 会误解析为删除线），统一使用 `–` 表示区间、`约 ` 表示近似。
   - 不要在通用文档里写入个人本机 IP、个人盘符路径或特定电脑的残留路由。
7. **Git 提交规范（Conventional Commits）**：
   - 统一采用标准格式：`<type>(<scope>): <中文提交信息>`（冒号后保留一个英文空格，首行建议 ≤50 字、末尾不加句号）。
   - `type`（小写英文）：`feat`（新功能）、`fix`（修缺陷）、`docs`（文档）、`style`（格式）、`refactor`（重构）、`perf`（性能）、`test`（测试）、`build`（构建/依赖）、`chore`（杂项/配置）、`revert`（回滚）。
   - `scope`（小写英文，注明改动模块）：常用 `cli`、`common`、`camera`、`capture`、`extrinsic`、`tests`、`livox`、`cam-probe`、`docs`、`data`、`repo`。
   - `subject`（中文）：简洁说明改动内容，如 `feat(capture): 支持静稳自动触发与方向锐度防拖影`、`docs(sdk): 补充大华 NetSDK 改名与编译说明`。
   - 仓库根目录提供 `.gitmessage` 提交模板，本地可通过 `git config --local commit.template .gitmessage` 启用。

---

## 3. 代码结构与核心模块

统一 CLI 入口为 `python -m calib <命令>`（`calib/cli.py`），所有默认路径均基于 `calib.common.config.ROOT` 解析，可在任意目录执行：

```text
calib/
  cli.py                 统一命令行入口
  common/
    config.py            .env 配置加载（环境变量优先且尊重空串、GBK 容错、RTSP 凭证转义）
    pcd.py               PCD（ascii / binary 未压缩）读写
    geometry.py          RANSAC 平面、Kabsch 法向配准、可观测性 SVD 秩检查
    artifacts.py         extrinsic.yaml 统一读写（Extrinsic dataclass）
  camera/
    client.py            大华 ISAPI Digest + RTSP 访问层（零第三方依赖）
    intrinsics.py        双朝向棋盘检测（常规 flags 优先 + EXHAUSTIVE 降级）、递归扫图、离群图剔除
    board.py             1:1 可打印棋盘生成（带 100 mm 校验尺）
    measure.py           单图反推板规格 / 格距 / 焦距
    rectify.py           图像去畸变并导出 intrinsics_rectified.yaml（K_new + D=0）
    compare.py           畸变矫正前后对比图（支持 --simulate 预览）
  capture/
    auto.py              全自动连续采集（静稳自动触发/定时、方向锐度防拖影、采后防晃、空画面/重复去重、5 区覆盖）+ 一键解算
    preview.py           零依赖本地 HTTP/MJPEG 实时预览服务（`calib auto --preview`，叠加雷达重叠带与角点状态）
    collect.py           单次位姿相机+雷达并发采集 + 现场棋盘快检 + 失败自动清理
    grab.py              相机信息 / ISAPI 快照 / RTSP 抓帧
    import_raw.py        外部图像 + PCD 配对与头部校验导入
  extrinsic/
    extract.py           迭代前缓存点云与 PnP 位姿（PreparedSession）+ 向量化凸包圈点 + 降级路径
    solve.py             Kabsch 旋转初值 + 线性平移 + 秩闸门 + Huber 鲁棒精修
    export.py            汇总 npz + intrinsics + report 打包 extrinsic.yaml
    overlay.py           向量化按距离染色点云叠图（远到近遮挡）
    lookup.py            KD 树像素反查 3D 与框选统计
    synth.py             合成数据生成器
  viz/                   多维点云可视化（colorize/mesh/overlay2d/video/viewer_html/cli + web/ 静态前端）
  tests/
    test_unit.py         单元测试套件（unittest，兼容 pytest）
    test_solver.py       外参求解器 5 用例（标称 / 噪声 / 留出 / 退化 / 位姿数）
    test_intrinsics.py   内参流水线合成自测（12 / 25 图，含 90° 混摆）
    test_pipeline.py     端到端会话流水线自测（合成会话 -> 3 轮迭代解算）
tools/
  livox_capture/         C++17 / Livox SDK2 点云采集工具（输出米制 binary PCD）
  cam_probe/             C++ 大华 NetSDK 探针（默认不登录）
docs/                    00 作业手册 / 01 硬件与 SDK / 02 技术方案 / 03 实现与自测 / 04 使用指南
```

---

## 4. 关键算法与工程避坑点

- **坐标系与固有旋转**：Camera 为 OpenCV 系（x 右 y 下 z 前），LiDAR 为 Livox 系（x 前 y 左 z 上）；变换方向为 `p_cam = R @ p_lid + t`，包含约 90° 固有轴系旋转 `R_axis`，绝不可把单位阵当作无旋转初值。
- **OpenCV 类型敏感接口**：
  - `cv2.solvePnP(..., flags=cv2.SOLVEPNP_IPPE)` 必须传入 `np.float64`，传 `float32` 会静默失败；
  - `cv2.convexHull` 必须传入 `np.float32` 或 `int32`，传 `float64` 会抛断言错误。
- **可观测性闸门**：法向矩阵秩 1（全平行）必须直接拒绝；秩 2 允许求解但强制输出弱约束方向与奇异值比并标注不可用。
- **性能热点约束**：
  - 严禁在 `extract.py` 迭代循环里重复读 PCD 或重跑角点检测，必须复用 `PreparedSession`；
  - 严禁对密点云做 Python 逐点循环（凸包判点与叠图绘制均保持 NumPy 向量化）；
  - `detect_corners` 保持常规 flags 优先、仅失败降级 `CALIB_CB_EXHAUSTIVE`。

---

## 5. 验证与回归命令

修改代码后，在 PyCharm MCP 终端或 `.venv` 中执行验证：

```powershell
$py = '.venv\Scripts\python.exe'

# 日常必跑：快速单元测试（含 config/extract/overlay/lookup/import/collect/auto/6x8&8x6）
& $py -m calib test-unit

# 预检采集与全自动流程（不依赖硬件）
& $py -m calib collect --dry-run
& $py -m calib auto --dry-run

# 改动标定算法或流水线时追加全量自测
& $py -m calib test-solver
& $py -m calib test-intrinsics
& $py -m calib test-pipeline
```
