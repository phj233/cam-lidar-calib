"""一键同步采集单个标定位姿（相机抓图 + Livox 点云 + 现场棋盘角点快检）。

    # 采集下一个位姿（自动编号 pose_00, pose_01, ...）
    python -m calib collect

    # 指定积累时长与目录名
    python -m calib collect --duration 2.5 --name pose_05

    # 预检命令与输出路径（不连硬件）
    python -m calib collect --dry-run
"""
from __future__ import annotations

import argparse
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime, timedelta, timezone
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys

import cv2

from ..camera import client as cam
from ..camera.intrinsics import detect_board
from ..common import config, pcd

CST = timezone(timedelta(hours=8))

_LIVOX_EXIT_HINTS = {
    1: "命令行参数错误",
    2: "Livox SDK 初始化失败（检查网口 IP 或防火墙）",
    3: "连接超时未发现雷达（检查雷达供电 >=12V/3A 与网线）",
    4: "已连上雷达但未收到点云数据（检查 HOST_IP 是否与本机网口一致）",
    5: "PCD 文件写入失败",
}


def default_livox_exe() -> Path:
    """定位编译好的 livox_capture 可执行文件。"""
    candidates = [
        config.ROOT / "tools" / "livox_capture" / "build" / "Release" / "livox_capture.exe",
        config.ROOT / "tools" / "livox_capture" / "build" / "livox_capture.exe",
        config.ROOT / "tools" / "livox_capture" / "build" / "livox_capture",
    ]
    for c in candidates:
        if c.exists():
            return c
    found = shutil.which("livox_capture")
    if found:
        return Path(found)
    return candidates[0]


def next_pose_name(sessions_dir: str | Path, prefix: str = "pose_") -> str:
    """在 sessions_dir 下分配下一个未占用的 pose_XX 目录名。"""
    base = Path(sessions_dir)
    if not base.exists():
        return f"{prefix}00"
    pat = re.compile(rf"^{re.escape(prefix)}(\d+)$")
    max_idx = -1
    for entry in base.iterdir():
        if entry.is_dir():
            m = pat.match(entry.name)
            if m:
                max_idx = max(max_idx, int(m.group(1)))
    return f"{prefix}{max_idx + 1:02d}"


def build_livox_cmd(
    exe: str | Path,
    out_pcd: str | Path,
    host_ip: str,
    lidar_ip: str = "",
    duration: float | None = 2.0,
    frames: int | None = None,
    min_range: float = 0.5,
    max_range: float = 0.0,
    connect_timeout: float = 10.0,
    idle_timeout: float = 5.0,
) -> list[str]:
    cmd = [str(exe), "--host-ip", host_ip]
    if lidar_ip:
        cmd += ["--lidar-ip", lidar_ip]
    if frames is not None and frames > 0:
        cmd += ["--frames", str(frames)]
    else:
        dur = 2.0 if duration is None else duration
        cmd += ["--duration", f"{dur:g}"]
    cmd += ["--out", str(out_pcd)]
    if min_range > 0:
        cmd += ["--min-range", f"{min_range:g}"]
    if max_range > 0:
        cmd += ["--max-range", f"{max_range:g}"]
    if connect_timeout > 0:
        cmd += ["--connect-timeout", f"{connect_timeout:g}"]
    if idle_timeout > 0:
        cmd += ["--idle-timeout", f"{idle_timeout:g}"]
    return cmd


def _run_lidar(cmd: list[str], timeout_s: float) -> tuple[int, str, str]:
    proc = subprocess.run(
        cmd,
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        timeout=timeout_s,
    )
    return proc.returncode, proc.stdout, proc.stderr


def collect_session(
    s: config.Settings,
    sessions_dir: str | Path,
    name: str | None = None,
    duration: float | None = 2.0,
    frames: int | None = None,
    min_range: float = 0.5,
    max_range: float = 0.0,
    connect_timeout: float = 10.0,
    idle_timeout: float = 5.0,
    livox_exe: str | Path | None = None,
    host_ip: str | None = None,
    lidar_ip: str | None = None,
    check_board: bool = True,
    keep_failed: bool = False,
    dry_run: bool = False,
) -> dict:
    """执行一次相机+雷达同步采集，返回采集结果字典。"""
    exe = Path(livox_exe) if livox_exe else default_livox_exe()
    pose_name = name or next_pose_name(sessions_dir)
    pose_dir = Path(sessions_dir) / pose_name
    img_path = pose_dir / "image.jpg"
    pcd_path = pose_dir / "cloud.pcd"

    h_ip = host_ip if host_ip is not None else s.host_ip
    l_ip = lidar_ip if lidar_ip is not None else s.lidar_ip

    cmd = build_livox_cmd(
        exe=exe,
        out_pcd=pcd_path,
        host_ip=h_ip,
        lidar_ip=l_ip,
        duration=duration,
        frames=frames,
        min_range=min_range,
        max_range=max_range,
        connect_timeout=connect_timeout,
        idle_timeout=idle_timeout,
    )

    if dry_run:
        return {
            "ok": True,
            "dry_run": True,
            "pose_dir": str(pose_dir),
            "image_path": str(img_path),
            "cloud_path": str(pcd_path),
            "livox_cmd": cmd,
            "cam_ip": s.cam_ip,
        }

    if not exe.exists():
        raise SystemExit(
            f"找不到 livox_capture 可执行文件: {exe}\n"
            "请先构建 tools/livox_capture，或用 --livox-exe 指定路径。"
        )
    if pose_dir.exists() and any(pose_dir.iterdir()):
        raise SystemExit(f"目标位姿目录已存在且非空: {pose_dir}（换个 --name 或先清理）")

    pose_dir.mkdir(parents=True, exist_ok=True)
    # 估算子进程上限超时：连接超时 + 采集时长 + 写盘缓冲
    est_dur = (duration or 2.0) if not frames else max(frames * 0.2, 2.0)
    sub_timeout = connect_timeout + idle_timeout + est_dur + 15.0

    cam_err: str | None = None
    lidar_err: str | None = None
    lidar_rc = -1

    try:
        with ThreadPoolExecutor(max_workers=2) as pool:
            fut_lidar = pool.submit(_run_lidar, cmd, sub_timeout)
            fut_cam = pool.submit(cam.snapshot, s, str(img_path))

            try:
                fut_cam.result()
            except Exception as e:
                cam_err = str(e)

            try:
                lidar_rc, _out, err = fut_lidar.result()
                if lidar_rc != 0:
                    hint = _LIVOX_EXIT_HINTS.get(lidar_rc, "")
                    tail = (err or _out).strip().splitlines()[-3:]
                    detail = " | ".join(tail)
                    msg = f"退出码 {lidar_rc}" + (f"（{hint}）" if hint else "")
                    if detail:
                        msg += f": {detail}"
                    lidar_err = msg
            except subprocess.TimeoutExpired:
                lidar_err = f"执行超时（>{sub_timeout:.0f}s）"
            except Exception as e:
                lidar_err = str(e)
    finally:
        if (cam_err or lidar_err) and not keep_failed:
            shutil.rmtree(pose_dir, ignore_errors=True)

    if cam_err or lidar_err:
        return {
            "ok": False,
            "pose_dir": str(pose_dir),
            "cam_error": cam_err,
            "lidar_error": lidar_err,
            "lidar_rc": lidar_rc,
        }

    # 校验落盘结果
    gray = cv2.imread(str(img_path), cv2.IMREAD_GRAYSCALE)
    if gray is None:
        return {"ok": False, "pose_dir": str(pose_dir), "cam_error": "保存的图像无法读取"}
    h, w = gray.shape[:2]

    cloud_data = pcd.read_pcd(str(pcd_path))
    n_points = len(pcd.xyz(cloud_data))

    board_ok: bool | None = None
    board_orient: tuple[int, int] | None = None
    board_center: tuple[float, float] | None = None
    board_corners = None
    if check_board:
        ok, corners, c_eff, r_eff = detect_board(gray, s.board_cols, s.board_rows)
        board_ok = bool(ok)
        if ok and corners is not None:
            board_orient = (c_eff, r_eff)
            board_corners = corners
            mean_xy = corners.mean(axis=0)
            board_center = (round(float(mean_xy[0]), 1), round(float(mean_xy[1]), 1))

    meta = {
        "captured_at": datetime.now(CST).isoformat(timespec="seconds"),
        "image_size": [w, h],
        "n_points": n_points,
        "duration_s": None if frames else duration,
        "frames": frames,
        "board_config": [s.board_cols, s.board_rows],
        "board_detected": board_ok,
        "board_orient": list(board_orient) if board_orient else None,
        "board_center_px": list(board_center) if board_center else None,
    }
    (pose_dir / "meta.json").write_text(
        json.dumps(meta, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
    )

    return {
        "ok": True,
        "pose_dir": str(pose_dir),
        "image_path": str(img_path),
        "cloud_path": str(pcd_path),
        "image_size": (w, h),
        "n_points": n_points,
        "board_detected": board_ok,
        "board_orient": board_orient,
        "board_center": board_center,
        "board_corners": board_corners,
    }


def add_livox_args(ap: argparse.ArgumentParser) -> None:
    """为 collect / auto 等 CLI 注册通用的 Livox 采集参数。"""
    ap.add_argument("--min-range", type=float, default=0.5, help="最小距离过滤（米）")
    ap.add_argument("--max-range", type=float, default=0.0, help="最大距离过滤（米，0=不限）")
    ap.add_argument("--connect-timeout", type=float, default=10.0, help="雷达连接超时（秒）")
    ap.add_argument("--idle-timeout", type=float, default=5.0, help="雷达无数据超时（秒）")
    ap.add_argument("--livox-exe", default=None, help="指定 livox_capture 可执行文件路径")
    ap.add_argument("--host-ip", default=None, help="覆盖 .env 的 HOST_IP")
    ap.add_argument("--lidar-ip", default=None, help="覆盖 .env 的 LIDAR_IP")


def main() -> int:
    ap = argparse.ArgumentParser(description="同步采集单个位姿（相机抓图 + 雷达点云 + 棋盘快检）")
    ap.add_argument("--out", default=str(config.ROOT / "data" / "sessions"),
                    help="会话根目录（默认 data/sessions）")
    ap.add_argument("--name", default=None, help="位姿目录名（默认自动递增 pose_XX）")
    g = ap.add_mutually_exclusive_group()
    g.add_argument("--duration", type=float, default=2.0, help="雷达积累时长（秒，默认 2.0）")
    g.add_argument("--frames", type=int, default=None, help="雷达积累帧数（与 --duration 二选一）")
    add_livox_args(ap)
    ap.add_argument("--no-check", action="store_true", help="跳过现场棋盘角点快检")
    ap.add_argument("--keep-failed", action="store_true", help="失败时保留已写入的半成品目录")
    ap.add_argument("--dry-run", action="store_true", help="只打印将要执行的命令与目录，不采集")
    args = ap.parse_args()

    s = config.get_settings()
    duration = None if args.frames is not None else args.duration

    res = collect_session(
        s=s,
        sessions_dir=args.out,
        name=args.name,
        duration=duration,
        frames=args.frames,
        min_range=args.min_range,
        max_range=args.max_range,
        connect_timeout=args.connect_timeout,
        idle_timeout=args.idle_timeout,
        livox_exe=args.livox_exe,
        host_ip=args.host_ip,
        lidar_ip=args.lidar_ip,
        check_board=not args.no_check,
        keep_failed=args.keep_failed,
        dry_run=args.dry_run,
    )

    if res.get("dry_run"):
        print(f"[dry-run] 目标目录 : {res['pose_dir']}")
        print(f"[dry-run] 相机地址 : http://{res['cam_ip']}:{s.cam_http_port}")
        print(f"[dry-run] 雷达命令 : {' '.join(res['livox_cmd'])}")
        return 0

    if not res["ok"]:
        if res.get("cam_error"):
            print(f"❌ 相机抓图失败: {res['cam_error']}")
        if res.get("lidar_error"):
            print(f"❌ 雷达采集失败: {res['lidar_error']}")
        if not args.keep_failed:
            print("（已自动清理未完成的位姿目录）")
        return 2

    w, h = res["image_size"]
    print(f"已采集位姿: {res['pose_dir']}")
    print(f"  图像 : {w}x{h} ({os.path.getsize(res['image_path'])/1024:.0f} KB)")
    print(f"  点云 : {res['n_points']} 点 ({os.path.getsize(res['cloud_path'])/1024:.0f} KB)")
    if res["board_detected"] is True:
        c_eff, r_eff = res["board_orient"]
        print(f"  棋盘 : ✅ 当前位姿可用（检出 {c_eff}x{r_eff} 格，内角点 {c_eff-1}x{r_eff-1}）")
    elif res["board_detected"] is False:
        print(f"  棋盘 : ⚠ 角点未检出（配置 {s.board_cols}x{s.board_rows} 格），"
              "建议调整角度/光照重拍或删除该目录")
    return 0


if __name__ == "__main__":
    sys.exit(main())
