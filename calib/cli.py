"""统一命令行入口：`python -m calib <命令> [参数...]`。

实现方式：把 sys.argv 改写成目标模块期望的形式后调用它的 main()，
这样每个模块仍然可以单独 `python -m calib.<包>.<模块>` 运行，不用改各模块的 argparse。
"""
from __future__ import annotations

import importlib
import sys

# 命令 -> (所属分组, 模块路径, 一句话说明)
COMMANDS: dict[str, tuple[str, str, str]] = {
    # 采集
    "auto":        ("采集", "calib.capture.auto", "全自动连续定时采集并一键完成内外参标定"),
    "grab":        ("采集", "calib.capture.grab", "相机抓图 / 读设备信息"),
    "collect":     ("采集", "calib.capture.collect", "一键同步采集单个位姿（相机+雷达+棋盘快检）"),
    "import":      ("采集", "calib.capture.import_raw", "把外部图像+PCD 导入成会话目录"),
    # 相机
    "board":       ("相机", "calib.camera.board", "生成 1:1 可打印标定板"),
    "measure":     ("相机", "calib.camera.measure", "单张照片反算板规格/格距/焦距"),
    "intrinsics":  ("相机", "calib.camera.intrinsics", "棋盘内参标定"),
    "rectify":     ("相机", "calib.camera.rectify", "用内参矫正图像畸变"),
    "compare":     ("相机", "calib.camera.compare", "出畸变矫正前后对比图"),
    # 外参
    "extract":     ("外参", "calib.extrinsic.extract", "从会话目录解外参（含板面提取）"),
    "export":      ("外参", "calib.extrinsic.export", "打包成 extrinsic.yaml"),
    "overlay":     ("外参", "calib.extrinsic.overlay", "点云叠到图像上"),
    "lookup":      ("外参", "calib.extrinsic.lookup", "像素反查 3D"),
    "viz":         ("外参", "calib.viz.cli", "多维点云可视化（3D 真彩网格/PLY/2D 滑块对比/视频/多帧看板）"),
    # 自测
    "test-unit":       ("自测", "calib.tests.test_unit", "单元测试（config/extract/overlay/lookup/import/collect）"),
    "test-solver":     ("自测", "calib.tests.test_solver", "外参求解器 5 个用例"),
    "test-intrinsics": ("自测", "calib.tests.test_intrinsics", "内参流水线"),
    "test-pipeline":   ("自测", "calib.tests.test_pipeline", "端到端（合成会话 -> 解算）"),
    # 杂项
    "config":      ("杂项", "calib.common.config", "打印当前 .env 配置（密码脱敏）"),
    "undistort":   ("相机", "calib.camera.rectify", "（同 rectify，保留旧名）"),
}

_ORDER = ("采集", "相机", "外参", "自测", "杂项")


def print_help() -> None:
    print("相机-激光雷达标定工具集\n")
    print("用法: python -m calib <命令> [参数...]")
    print("      python -m calib <命令> --help       查看该命令的参数\n")
    for group in _ORDER:
        items = [(k, v) for k, v in COMMANDS.items() if v[0] == group]
        if not items:
            continue
        print(f"{group}:")
        for name, (_, _, desc) in items:
            print(f"  {name:<16} {desc}")
        print()
    print("示例:")
    print("  python -m calib grab info")
    print("  python -m calib collect --duration 2.0")
    print("  python -m calib intrinsics --images data/intrinsics")
    print("  python -m calib extract --sessions data/sessions --iter 3")
    print("  python -m calib overlay --image a.jpg --cloud a.pcd --out overlay.png")
    print("\n默认数据路径均基于仓库根目录解析，可在任意目录执行。")


def main(argv: list[str] | None = None) -> int:
    argv = list(sys.argv[1:] if argv is None else argv)

    if not argv or argv[0] in ("-h", "--help", "help"):
        print_help()
        return 0
    if argv[0] in ("-V", "--version"):
        from . import __version__
        print(f"calib {__version__}")
        return 0

    cmd, rest = argv[0], argv[1:]
    if cmd not in COMMANDS:
        print(f"未知命令: {cmd}\n")
        print_help()
        return 2

    module_path = COMMANDS[cmd][1]
    mod = importlib.import_module(module_path)
    if not hasattr(mod, "main"):
        print(f"{module_path} 没有 main()，无法作为命令运行")
        return 2

    sys.argv = [f"calib {cmd}"] + rest
    result = mod.main()
    return 0 if result is None else int(result)


if __name__ == "__main__":
    sys.exit(main())
