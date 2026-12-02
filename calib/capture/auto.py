"""全自动连续采集 + 一键完成内外参标定、叠图验证与产物打包。

两种采集模式：
  1) 静稳自动触发（默认 --mode still）：人按自己节奏挪板，停稳后自动触发采集，
     自带棋盘区域方向性清晰度检测（防照片拖影/虚焦）与采后二次抓图防晃校验。
  2) 固定间隔定时（--mode timer）：按 --interval 倒计时定时采集，同样带清晰度与防晃校验。

    # 默认静稳模式：满 24 个有效位姿自动停并算完内外参 + 叠图 + 打包
    python -m calib auto

    # 手持标定板推荐：缩短单次累积到 0.5 s，按需微调静稳/防晃阈值
    python -m calib auto --duration 0.5 --still-px 12 --max-drift-px 15

    # 定时模式（每隔 3 秒自动采一次）
    python -m calib auto --mode timer --interval 3.0 --duration 1.0

    # 预检 / 只采集 / 断点续采
    python -m calib auto --dry-run
    python -m calib auto --no-solve
    python -m calib auto --resume
"""
from __future__ import annotations

import argparse
import json
import math
import shutil
import sys
import time
from datetime import datetime, timedelta, timezone
from pathlib import Path
from typing import Callable

import cv2
import numpy as np

from . import collect
from .preview import PreviewServer, parse_band
from ..camera import client as cam
from ..camera import intrinsics
from ..common import config, pcd
from ..common.artifacts import Extrinsic, save as save_extrinsic
from ..extrinsic import export as ex_export
from ..extrinsic import extract, overlay

CST = timezone(timedelta(hours=8))
ZONES = ("左上", "右上", "中心", "左下", "右下")


def zone_of(center: tuple[float, float], image_size: tuple[int, int]) -> str:
    """将棋盘中心像素位置归类到 5 个画面区域，用于现场覆盖率提示。

    中心区收紧到 [0.38, 0.62]，避免左右两侧在雷达竖直重叠带内被误归到「中心」。
    """
    cx, cy = center
    w, h = max(image_size[0], 1), max(image_size[1], 1)
    nx, ny = cx / w, cy / h
    if 0.38 <= nx <= 0.62 and 0.38 <= ny <= 0.62:
        return "中心"
    if ny < 0.5:
        return "左上" if nx < 0.5 else "右上"
    return "左下" if nx < 0.5 else "右下"


def format_coverage(counts: dict[str, int]) -> str:
    parts = [f"{z}{'✓' if counts.get(z, 0) > 0 else '·'}({counts.get(z, 0)})" for z in ZONES]
    return " ".join(parts)


def board_sharpness(gray: np.ndarray, corners: np.ndarray) -> float:
    """评估棋盘区域的方向性锐度（专门拦住照片拖影/运动模糊与虚焦）。

    普通拉普拉斯方差会被水平/垂直单向拖影骗过（与运动垂直的边缘依然锐利）。
    棋盘在两个正交方向均有强边缘，因此计算对比度归一化后的结构张量主轴，
    取较弱主方向上的 99 分位梯度能量：
      - 清晰 1080p 棋盘通常在 5–12；
      - 轻微虚焦约 2–3；
      - 明显拖影（任意水平/垂直/斜向运动模糊）会骤降到 < 1.5。
    """
    pts = np.asarray(corners, dtype=np.float32).reshape(-1, 2)
    if len(pts) < 4:
        return 0.0
    h, w = gray.shape[:2]
    x0 = max(0, int(np.floor(pts[:, 0].min())))
    y0 = max(0, int(np.floor(pts[:, 1].min())))
    x1 = min(w, int(np.ceil(pts[:, 0].max())) + 1)
    y1 = min(h, int(np.ceil(pts[:, 1].max())) + 1)
    if x1 - x0 < 16 or y1 - y0 < 16:
        return 0.0

    roi = gray[y0:y1, x0:x1].astype(np.float32)
    p5, p95 = np.percentile(roi, [5, 95])
    span = float(p95 - p5)
    if span < 15.0:
        return 0.0
    norm = np.clip((roi - float(p5)) / span, 0.0, 1.0).astype(np.float32)

    gx = cv2.Sobel(norm, cv2.CV_32F, 1, 0, ksize=3)
    gy = cv2.Sobel(norm, cv2.CV_32F, 0, 1, ksize=3)
    sxx = float(np.mean(gx * gx))
    syy = float(np.mean(gy * gy))
    sxy = float(np.mean(gx * gy))
    ang = 0.5 * math.atan2(2.0 * sxy, sxx - syy)
    ca, sa = math.cos(ang), math.sin(ang)
    u1 = gx * ca + gy * sa
    u2 = -gx * sa + gy * ca
    e1 = float(np.percentile(u1 * u1, 99))
    e2 = float(np.percentile(u2 * u2, 99))
    return min(e1, e2)


def corners_shift_px(corners_a: np.ndarray, corners_b: np.ndarray) -> float:
    """计算两帧棋盘角点集合间的最大偏移（px），对角点编号顺序与横竖朝向切换免疫。

    直接在全部内角点之间计算对称 Hausdorff 距离（通常 35×35 矩阵，耗时 <0.1 ms）：
    既能反映平移与旋转/倾斜晃动，又不受编号翻转（5x7 <-> 7x5）和凸包共线点抖动影响。
    """
    a = np.asarray(corners_a, dtype=np.float64).reshape(-1, 2)
    b = np.asarray(corners_b, dtype=np.float64).reshape(-1, 2)
    if len(a) == 0 or len(b) == 0:
        return float("inf")
    diff = a[:, None, :] - b[None, :, :]
    dmat = np.hypot(diff[:, :, 0], diff[:, :, 1])
    d_ab = float(np.max(np.min(dmat, axis=1)))
    d_ba = float(np.max(np.min(dmat, axis=0)))
    return max(d_ab, d_ba)


def _grab_gray_memory(cfg: config.Settings) -> np.ndarray:
    data = cam.snapshot_bytes(cfg, timeout=10.0)
    arr = np.frombuffer(data, dtype=np.uint8)
    gray = cv2.imdecode(arr, cv2.IMREAD_GRAYSCALE)
    if gray is None:
        raise cam.CameraError("JPEG 解码失败")
    return gray


def _count_existing_poses(sessions_dir: Path) -> tuple[list[Path], dict[str, int]]:
    """扫描已存在的有效位姿目录（用于 --resume 续采）。"""
    dirs: list[Path] = []
    zones: dict[str, int] = {z: 0 for z in ZONES}
    if not sessions_dir.exists():
        return dirs, zones
    for d in sorted(sessions_dir.iterdir()):
        if not d.is_dir():
            continue
        if not (d / "cloud.pcd").exists():
            continue
        has_img = any((d / n).exists() for n in ("image.jpg", "image.png"))
        if not has_img:
            continue
        dirs.append(d)
        meta_p = d / "meta.json"
        if meta_p.exists():
            try:
                m = json.loads(meta_p.read_text(encoding="utf-8"))
                bc = m.get("board_center_px")
                sz = m.get("image_size")
                if bc and sz:
                    z = zone_of((float(bc[0]), float(bc[1])), (int(sz[0]), int(sz[1])))
                    zones[z] = zones.get(z, 0) + 1
            except (OSError, ValueError, TypeError, KeyError, IndexError):
                pass
    return dirs, zones


def _fast_detect_board(
    gray: np.ndarray,
    cols: int,
    rows: int,
    max_width: int = 960,
    fallback: bool = False,
) -> tuple[bool, np.ndarray | None]:
    """监测/预览专用棋盘快检：默认 960px 宽常规 SB 快检；fallback=True 时降级 EXHAUSTIVE/经典自适应阈值。

    正式落盘与解算仍由 collect_session 对 1080p 原图跑完整高精度检测。
    """
    h, w = gray.shape[:2]
    scale = 1.0
    work = gray
    if 0 < max_width < w:
        scale = max_width / float(w)
        work = cv2.resize(gray, (max_width, int(round(h * scale))), interpolation=cv2.INTER_AREA)

    orientations = [(cols, rows)] if cols == rows else [(cols, rows), (rows, cols)]
    detectors: list[tuple[bool, int]] = [(True, cv2.CALIB_CB_NORMALIZE_IMAGE)]
    if fallback:
        detectors.append((True, cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_NORMALIZE_IMAGE))
        detectors.append((
            False,
            cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_FAST_CHECK,
        ))

    for use_sb, flags in detectors:
        for c, r in orientations:
            pat = (c - 1, r - 1)
            ok, corners = (
                cv2.findChessboardCornersSB(work, pat, flags=flags)
                if use_sb
                else cv2.findChessboardCorners(work, pat, flags=flags)
            )
            if ok and corners is not None and corners.shape[0] == pat[0] * pat[1]:
                pts = corners.reshape(-1, 2).astype(np.float32)
                return True, (pts / scale if scale != 1.0 else pts)
    return False, None


def _wait_for_still_pose(
    s: config.Settings,
    last_center: tuple[float, float] | None,
    min_move_px: float,
    still_px: float,
    still_sec: float,
    min_sharpness: float,
    poll_interval: float,
    deadline: float | None,
    grab_gray_fn: Callable[[config.Settings], np.ndarray],
    sleep_fn: Callable[[float], None],
    clock_fn: Callable[[], float],
    preview: PreviewServer | None = None,
    n_valid: int = 0,
    target: int = 24,
    zone_counts: dict[str, int] | None = None,
) -> str:
    """在 --mode still 下高速轮询相机，直到标定板移至新位姿且持续停稳 still_sec 秒无拖影。

    返回 "ready"、"timeout" 或 "error"。
    """
    anchor_corners: np.ndarray | None = None
    settled_since: float | None = None
    last_hint = ""
    poll_errors = 0
    miss_streak = 0

    def _hint(msg: str) -> None:
        nonlocal last_hint
        if msg != last_hint:
            print(msg, flush=True)
            last_hint = msg

    def _push(img: np.ndarray | None, corners: np.ndarray | None, text: str, level: str,
              sharp: float | None = None, center: tuple[float, float] | None = None) -> None:
        if preview is not None:
            preview.update(
                img=img,
                corners=corners,
                status_text=text,
                level=level,
                n_valid=n_valid,
                target=target,
                zone_counts=zone_counts,
                sharpness=sharp,
                center=center,
            )

    while deadline is None or clock_fn() < deadline:
        try:
            gray = grab_gray_fn(s)
            poll_errors = 0
        except StopIteration:
            return "timeout"
        except Exception as e:
            poll_errors += 1
            _hint(f"  ⚠ 监测抓图失败 ({poll_errors}/5)，稍后重试: {e}")
            _push(None, None, f"相机监测失败 ({poll_errors}/5): {e}", "error")
            anchor_corners = None
            settled_since = None
            if poll_errors >= 5:
                return "error"
            sleep_fn(poll_interval)
            continue

        # 连续未检出时每 3 帧触发一次降级快检（提升远距/大倾角/反光识别率，同时保持低延迟）
        use_fb = (miss_streak > 0) and (miss_streak % 3 == 0)
        ok, det_corners = _fast_detect_board(gray, s.board_cols, s.board_rows, fallback=use_fb)
        if not ok or det_corners is None:
            miss_streak += 1
            anchor_corners = None
            settled_since = None
            _hint("  ⏳ 等待标定板进入画面...")
            _push(gray, None, "等待标定板进入画面...", "idle")
            if poll_interval > 0:
                sleep_fn(poll_interval)
            continue
        miss_streak = 0

        mean_xy = det_corners.mean(axis=0)
        board_center = (float(mean_xy[0]), float(mean_xy[1]))
        if min_move_px > 0 and last_center is not None:
            move = math.hypot(board_center[0] - last_center[0], board_center[1] - last_center[1])
            if move < min_move_px:
                anchor_corners = None
                settled_since = None
                _hint("  👉 请把标定板挪到下一个位置/倾角...")
                _push(gray, det_corners, "请把标定板挪到下一个位置/倾角...", "warn", center=board_center)
                if poll_interval > 0:
                    sleep_fn(poll_interval)
                continue

        sharp_val: float | None = None
        if min_sharpness > 0:
            s_val = board_sharpness(gray, det_corners)
            sharp_val = s_val
            if s_val < min_sharpness:
                anchor_corners = None
                settled_since = None
                _hint(f"  ⏳ 画面发虚/拖影（锐度 {s_val:.2f} < {min_sharpness:g}），请稳住标定板...")
                _push(gray, det_corners, f"画面拖影/发虚（锐度 {s_val:.1f} < {min_sharpness:g}），请稳住...",
                      "error", sharp=s_val, center=board_center)
                if poll_interval > 0:
                    sleep_fn(poll_interval)
                continue

        now = clock_fn()
        if anchor_corners is None:
            anchor_corners = det_corners
            settled_since = now
            _hint("  ⏳ 检测到新位姿，请保持静止...")
            _push(gray, det_corners, "检测到新位姿，请保持静止...", "warn", sharp=sharp_val, center=board_center)
            if poll_interval > 0:
                sleep_fn(poll_interval)
            continue

        shift = corners_shift_px(anchor_corners, det_corners)
        if shift <= still_px:
            if still_sec <= 0 or (settled_since is not None and (now - settled_since) >= still_sec):
                _push(gray, det_corners, "已停稳，开始采集！请保持静止约 2–3 秒直到变绿...",
                      "busy", sharp=sharp_val, center=board_center)
                return "ready"
            _push(gray, det_corners, "正在确认静止，请稳住...", "ok", sharp=sharp_val, center=board_center)
            if poll_interval > 0:
                sleep_fn(poll_interval)
            continue

        anchor_corners = det_corners
        settled_since = now
        _hint(f"  ⏳ 标定板仍在移动（位移 {shift:.1f} px > {still_px:g} px），请稳住...")
        _push(gray, det_corners, f"标定板移动中（{shift:.0f} px > {still_px:g} px），请稳住...",
              "warn", sharp=sharp_val, center=board_center)
        if poll_interval > 0:
            sleep_fn(poll_interval)
    return "timeout"


def _countdown(seconds: float, sleep_fn: Callable[[float], None]) -> None:
    """定时模式下的分段倒计时提示。"""
    if seconds <= 0:
        return
    whole = int(seconds)
    rem = seconds - whole
    if rem > 0.05:
        sleep_fn(rem)
    for sec in range(whole, 0, -1):
        print(f"  {sec}...", end=" ", flush=True)
        sleep_fn(1.0)
    print("静止!", flush=True)


def run_auto_capture(
    s: config.Settings,
    sessions_dir: str | Path,
    target: int = 24,
    mode: str = "still",
    interval: float = 3.0,
    poll_interval: float = 0.05,
    duration: float = 1.0,
    max_time: float = 0.0,
    min_move_px: float = 35.0,
    still_px: float = 12.0,
    still_sec: float = 0.45,
    max_drift_px: float = 15.0,
    min_sharpness: float = 2.0,
    resume: bool = False,
    beep: bool = True,
    max_consecutive_errors: int = 5,
    min_range: float = 0.5,
    max_range: float = 0.0,
    connect_timeout: float = 10.0,
    idle_timeout: float = 5.0,
    livox_exe: str | Path | None = None,
    host_ip: str | None = None,
    lidar_ip: str | None = None,
    preview: PreviewServer | None = None,
    grab_gray_fn: Callable[[config.Settings], np.ndarray] = _grab_gray_memory,
    sleep_fn: Callable[[float], None] = time.sleep,
    clock_fn: Callable[[], float] = time.monotonic,
) -> dict:
    """连续采集直到达到 target 个有效位姿、超时或用户 Ctrl+C。"""
    sdir = Path(sessions_dir)
    sdir.mkdir(parents=True, exist_ok=True)

    kept_dirs: list[str] = []
    zone_counts: dict[str, int] = {z: 0 for z in ZONES}
    if resume:
        existing, zone_counts = _count_existing_poses(sdir)
        kept_dirs = [str(d) for d in existing]
        if kept_dirs:
            print(f"[续采] 已有 {len(kept_dirs)} 个位姿 | 覆盖: {format_coverage(zone_counts)}")

    dropped_empty = 0
    dropped_duplicate = 0
    dropped_blur = 0
    dropped_drift = 0
    errors = 0
    consecutive_errors = 0
    attempts = 0
    last_center: tuple[float, float] | None = None
    stopped_by = "target"
    t_start = clock_fn()
    deadline = (t_start + max_time) if max_time > 0 else None

    mode_desc = (
        f"静稳自动触发（静稳≤{still_px:g}px）"
        if mode == "still"
        else f"定时模式（间隔 {interval:g} s）"
    )
    print(
        f"开始自动采集：{mode_desc} | 目标 {target} 位姿 | 雷达累积 {duration:g} s（单次总耗时约 2–3 s）"
        + (f" | 防拖影锐度≥{min_sharpness:g}" if min_sharpness > 0 else "")
        + (f" | 采后防晃≤{max_drift_px:g}px" if max_drift_px > 0 else "")
    )
    print("提示：听到第一声提示音/看到「采集中」后请稳住约 2–3 秒，听到第二声提示音或看到绿灯 ✅ 再挪板；随时 Ctrl+C 可结束。\n")

    try:
        while len(kept_dirs) < target:
            if deadline is not None and clock_fn() >= deadline:
                stopped_by = "timeout"
                print(f"\n⏱ 已达总时间上限 {max_time:g} s，停止采集。")
                break

            if mode == "still":
                print(f"[进度 {len(kept_dirs)}/{target}] 静稳监测中...", flush=True)
                status = _wait_for_still_pose(
                    s=s,
                    last_center=last_center,
                    min_move_px=min_move_px,
                    still_px=still_px,
                    still_sec=still_sec,
                    min_sharpness=min_sharpness,
                    poll_interval=poll_interval,
                    deadline=deadline,
                    grab_gray_fn=grab_gray_fn,
                    sleep_fn=sleep_fn,
                    clock_fn=clock_fn,
                    preview=preview,
                    n_valid=len(kept_dirs),
                    target=target,
                    zone_counts=zone_counts,
                )
                if status == "timeout":
                    stopped_by = "timeout"
                    print(f"\n⏱ 已达总时间上限 {max_time:g} s，停止采集。")
                    break
                if status == "error":
                    stopped_by = "errors"
                    print("\n❌ 连续监测抓图失败，已自动中止（请检查相机连接）。")
                    break
            else:
                if interval > 0:
                    label = "请挪动标定板" if attempts > 0 else "请摆好第一个位姿"
                    if preview is not None:
                        preview.update(
                            status_text=f"{label}（{interval:g} s 倒计时）...",
                            level="warn",
                            n_valid=len(kept_dirs),
                            target=target,
                            zone_counts=zone_counts,
                        )
                    print(f"[进度 {len(kept_dirs)}/{target}] {label}：", end="", flush=True)
                    _countdown(interval, sleep_fn)

            attempts += 1
            if beep:
                sys.stdout.write("\a")
                sys.stdout.flush()
            if preview is not None:
                preview.update(
                    status_text=f"📸 第 {attempts} 次采集中！请保持静止约 2–3 秒，变绿后再动...",
                    level="busy",
                    n_valid=len(kept_dirs),
                    target=target,
                    zone_counts=zone_counts,
                )
            print(f"📸 第 {attempts} 次采集（保持静止约 2–3 秒，看到 ✅ 再动）...", flush=True)

            res = collect.collect_session(
                s=s,
                sessions_dir=sdir,
                duration=duration,
                min_range=min_range,
                max_range=max_range,
                connect_timeout=connect_timeout,
                idle_timeout=idle_timeout,
                livox_exe=livox_exe,
                host_ip=host_ip,
                lidar_ip=lidar_ip,
                check_board=True,
                keep_failed=False,
            )

            if not res["ok"]:
                errors += 1
                consecutive_errors += 1
                err_msg = " ; ".join(
                    str(x) for x in (res.get("cam_error"), res.get("lidar_error")) if x
                )
                print(f"  ❌ 采集失败 ({consecutive_errors}/{max_consecutive_errors}): {err_msg}")
                if consecutive_errors >= max_consecutive_errors:
                    stopped_by = "errors"
                    print("  ❌ 连续采集失败次数过多，已自动中止（请检查相机/雷达供电与连接）。")
                    break
                continue

            consecutive_errors = 0
            pose_dir = Path(res["pose_dir"])

            # 1) 空画面（未检出棋盘角点）自动丢弃
            if not res.get("board_detected"):
                saved_gray = cv2.imread(res["image_path"], cv2.IMREAD_GRAYSCALE) if preview is not None else None
                shutil.rmtree(pose_dir, ignore_errors=True)
                dropped_empty += 1
                print(f"  🗑 未检出棋盘角点（空画面），已自动丢弃（累计 {dropped_empty}）")
                if preview is not None:
                    preview.update(
                        img=saved_gray, corners=None,
                        status_text=f"未检出棋盘角点，已丢弃（累计 {dropped_empty}）",
                        level="idle", n_valid=len(kept_dirs), target=target, zone_counts=zone_counts,
                    )
                continue

            # 2) 位姿未移动（重复帧）自动丢弃
            raw_center = res.get("board_center")
            center: tuple[float, float] | None = None
            if isinstance(raw_center, (tuple, list)) and len(raw_center) >= 2:
                center = (float(raw_center[0]), float(raw_center[1]))
            raw_corners = res.get("board_corners")
            corners_before: np.ndarray | None = (
                np.asarray(raw_corners) if raw_corners is not None else None
            )
            if min_move_px > 0 and center is not None and last_center is not None:
                dist = math.hypot(center[0] - last_center[0], center[1] - last_center[1])
                if dist < min_move_px:
                    shutil.rmtree(pose_dir, ignore_errors=True)
                    dropped_duplicate += 1
                    print(
                        f"  ⏭ 标定板几乎未移动（中心位移 {dist:.1f} px < {min_move_px:g} px），"
                        "已忽略，请换一个位置/倾角"
                    )
                    if preview is not None:
                        preview.update(
                            status_text=f"位姿未移动（{dist:.0f} px），请换下一个位置",
                            level="warn", n_valid=len(kept_dirs), target=target, zone_counts=zone_counts,
                        )
                    continue

            # 3) 照片拖影 / 虚焦检测（基于已保存的 image.jpg 棋盘区域方向锐度）
            sharp_val: float | None = None
            saved_gray = None
            if (min_sharpness > 0 and corners_before is not None) or preview is not None:
                saved_gray = cv2.imread(res["image_path"], cv2.IMREAD_GRAYSCALE)
            if min_sharpness > 0 and corners_before is not None and saved_gray is not None:
                sv = board_sharpness(saved_gray, corners_before)
                sharp_val = sv
                if sv < min_sharpness:
                    shutil.rmtree(pose_dir, ignore_errors=True)
                    dropped_blur += 1
                    print(
                        f"  🗑 照片拖影或虚焦（棋盘锐度 {sv:.2f} < {min_sharpness:g}），"
                        f"已自动丢弃（累计 {dropped_blur}）"
                    )
                    if preview is not None:
                        preview.update(
                            img=saved_gray, corners=corners_before,
                            status_text=f"照片拖影/发虚（锐度 {sv:.1f} < {min_sharpness:g}），已丢弃",
                            level="error", n_valid=len(kept_dirs), target=target,
                            zone_counts=zone_counts, sharpness=sv, center=center,
                        )
                    continue

            # 4) 采后二次抓图防晃校验（拦住 1 秒累积期间板大幅晃动或提前放板）
            drift_val: float | None = None
            if max_drift_px > 0 and corners_before is not None:
                try:
                    after_gray = grab_gray_fn(s)
                    ok_after, corners_after = _fast_detect_board(
                        after_gray, s.board_cols, s.board_rows
                    )
                    if not ok_after or corners_after is None:
                        shutil.rmtree(pose_dir, ignore_errors=True)
                        dropped_drift += 1
                        print(
                            "  🗑 采集结束时标定板已离开或大幅晃动（点云可能拉糊），"
                            f"已自动丢弃（累计 {dropped_drift}）"
                        )
                        if preview is not None:
                            preview.update(
                                img=after_gray, corners=None,
                                status_text="采集期间标定板离开画面，已丢弃",
                                level="error", n_valid=len(kept_dirs), target=target, zone_counts=zone_counts,
                            )
                        continue
                    dv = corners_shift_px(corners_before, corners_after)
                    drift_val = dv
                    if dv > max_drift_px:
                        shutil.rmtree(pose_dir, ignore_errors=True)
                        dropped_drift += 1
                        print(
                            f"  🗑 采集期间标定板晃动过大（前后位移 {dv:.1f} px > {max_drift_px:g} px），"
                            f"已自动丢弃（累计 {dropped_drift}）"
                        )
                        if preview is not None:
                            preview.update(
                                img=after_gray, corners=corners_after,
                                status_text=f"采集期间晃动过大（{dv:.1f} px > {max_drift_px:g} px），已丢弃",
                                level="error", n_valid=len(kept_dirs), target=target,
                                zone_counts=zone_counts, sharpness=sharp_val, drift_px=dv, center=center,
                            )
                        continue
                except Exception as e:
                    print(f"  ⚠ 采后防晃校验抓图失败（跳过本次校验）: {e}")

            kept_dirs.append(str(pose_dir))
            last_center = center
            if beep:
                sys.stdout.write("\a")
                sys.stdout.flush()
            zone_tag = ""
            if center is not None and res.get("image_size"):
                z = zone_of(center, res["image_size"])
                zone_counts[z] = zone_counts.get(z, 0) + 1
                zone_tag = f"区域:{z}"
            c_eff, r_eff = res["board_orient"]
            extra = []
            if sharp_val is not None:
                extra.append(f"锐度:{sharp_val:.1f}")
            if drift_val is not None:
                extra.append(f"晃动:{drift_val:.1f}px")
            extra_str = (" | " + " ".join(extra)) if extra else ""
            print(
                f"  ✅ [{len(kept_dirs)}/{target}] {pose_dir.name}  "
                f"{res['n_points']} 点 | 板 {c_eff}x{r_eff} | {zone_tag}{extra_str}"
            )
            print(f"     覆盖: {format_coverage(zone_counts)}")
            if preview is not None:
                done_all = len(kept_dirs) >= target
                done_msg = (
                    f"🎉 已采满 [{len(kept_dirs)}/{target}]，正在自动解算内外参，请稍候..."
                    if done_all
                    else f"✅ 已采集 [{len(kept_dirs)}/{target}] {pose_dir.name}（{zone_tag}），请换下一个位置"
                )
                preview.update(
                    img=saved_gray,
                    corners=corners_before,
                    status_text=done_msg,
                    level="busy" if done_all else "ok",
                    n_valid=len(kept_dirs),
                    target=target,
                    zone_counts=zone_counts,
                    sharpness=sharp_val,
                    drift_px=drift_val,
                    center=center,
                    image_size=res.get("image_size"),
                )

    except KeyboardInterrupt:
        stopped_by = "interrupt"
        print(f"\n⏹ 用户中断采集，已收集 {len(kept_dirs)} 个有效位姿。")

    return {
        "kept_dirs": kept_dirs,
        "n_valid": len(kept_dirs),
        "attempts": attempts,
        "dropped_empty": dropped_empty,
        "dropped_duplicate": dropped_duplicate,
        "dropped_blur": dropped_blur,
        "dropped_drift": dropped_drift,
        "errors": errors,
        "zone_counts": zone_counts,
        "stopped_by": stopped_by,
        "elapsed_s": round(clock_fn() - t_start, 2),
    }


def run_auto_solve(
    s: config.Settings,
    sessions_dir: str | Path,
    result_dir: str | Path,
    iters: int = 3,
    max_pnp_rms: float = 3.0,
    cam_sn: str = "",
    lidar_sn: str = "",
    notes: str = "自动连续采集标定",
) -> dict:
    """使用 sessions_dir 一键完成：内参标定 -> 外参解算 -> 打包 extrinsic.yaml -> 叠图验收。"""
    sdir = Path(sessions_dir)
    rdir = Path(result_dir)
    rdir.mkdir(parents=True, exist_ok=True)

    intr_path = rdir / "intrinsics.yaml"
    npz_path = rdir / "T_l2c.npz"
    yaml_path = rdir / "extrinsic.yaml"
    overlay_path = rdir / "overlay.png"

    print("\n" + "=" * 64)
    print("步骤 1/3 · 自动内参标定")
    print("=" * 64)
    img_paths = intrinsics.find_images(str(sdir))
    if len(img_paths) < 6:
        raise SystemExit(f"有效图像仅 {len(img_paths)} 张，至少需要 6 张才能标定内参")
    intr_res = intrinsics.calibrate(img_paths, s.board_cols, s.board_rows, s.square_m)
    intrinsics.save(intr_res, str(intr_path))

    print("\n" + "=" * 64)
    print("步骤 2/3 · 自动外参提取与解算")
    print("=" * 64)
    ext_res = extract.run_extract(
        sessions_dir=str(sdir),
        intrinsics_path=str(intr_path),
        out_npz=str(npz_path),
        iters=iters,
        max_pnp_rms=max_pnp_rms,
        s=s,
    )

    print("\n" + "=" * 64)
    print("步骤 3/3 · 打包 extrinsic.yaml 与生成叠图")
    print("=" * 64)
    w, h = intr_res["image_size"]
    quality = {
        "rms_m": float(ext_res["res"]["rms_m"]),
        "rms_point_plane_cm": round(float(ext_res["res"]["rms_m"]) * 100.0, 3),
        "n_poses": int(ext_res["n_poses"]),
    }
    quality.update(ex_export.parse_report(ext_res["report_path"]))

    board_str = f"{s.board_cols}x{s.board_rows}x{int(round(s.square_m * 1000))}mm"
    meta = {
        "board": board_str,
        "camera_sn": cam_sn or "(未记录)",
        "lidar_sn": lidar_sn or "(未记录)",
        "notes": notes,
        "source_files": [npz_path.name, intr_path.name, Path(ext_res["report_path"]).name],
    }
    ex = Extrinsic(
        T=ext_res["T"],
        K=ext_res["K"],
        D=ext_res["D"],
        width=w,
        height=h,
        quality=quality,
        meta=meta,
        generated=datetime.now(CST).isoformat(timespec="seconds"),
    )
    save_extrinsic(ex, str(yaml_path))
    print(f"已生成: {yaml_path}")

    pose_dirs = sorted(d for d in sdir.iterdir() if d.is_dir() and (d / "cloud.pcd").exists())
    overlay_written: str | None = None
    for pd in pose_dirs:
        try:
            im_path = extract.session_image(str(pd))
        except SystemExit:
            continue
        img = cv2.imread(im_path, cv2.IMREAD_COLOR)
        if img is None:
            continue
        pts = pcd.xyz(pcd.read_pcd(str(pd / "cloud.pcd")))
        if len(pts) == 0:
            continue
        proj = overlay.project_cloud(pts, ex)
        uv, rng = proj["uv"], proj["range"]
        sel = (rng >= 0.5) & (rng <= 30.0)
        sel &= (uv[:, 0] >= 0) & (uv[:, 0] < w) & (uv[:, 1] >= 0) & (uv[:, 1] < h)
        if np.any(sel):
            vis = overlay.render_points(img, uv[sel], rng[sel], radius=1, alpha=0.85)
            cv2.imwrite(str(overlay_path), vis)
            overlay_written = str(overlay_path)
            print(f"已生成叠图: {overlay_path}（基于 {pd.name}）")
            break

    return {
        "intrinsics_path": str(intr_path),
        "npz_path": str(npz_path),
        "report_path": ext_res["report_path"],
        "extrinsic_path": str(yaml_path),
        "overlay_path": overlay_written,
        "intrinsics": intr_res,
        "extrinsic": ext_res,
    }


def main() -> int:
    ap = argparse.ArgumentParser(
        description="全自动连续采集并一键完成内外参标定（支持静稳触发、防拖影、采后防晃校验）"
    )
    ap.add_argument("--out", default=str(config.ROOT / "data" / "sessions"),
                    help="会话根目录（默认 data/sessions）")
    ap.add_argument("--result-dir", default=str(config.ROOT / "data" / "result"),
                    help="标定结果输出目录（默认 data/result）")
    ap.add_argument("--mode", choices=("still", "timer"), default="still",
                    help="触发模式：still=静稳自动触发（默认，推荐手持），timer=固定间隔倒计时")
    ap.add_argument("--target", type=int, default=24,
                    help="目标有效位姿数（默认 24，满额自动停止）")
    ap.add_argument("--min-poses", type=int, default=12,
                    help="提前结束时触发自动解算的最少有效位姿数（默认 12）")
    ap.add_argument("--interval", type=float, default=3.0,
                    help="timer 模式下每次采集的倒计时秒数（默认 3.0）")
    ap.add_argument("--poll-interval", type=float, default=0.05,
                    help="still 模式下监测画面的轮询间隔秒数（默认 0.05，约 5–8 FPS 低延迟预览）")
    ap.add_argument("--still-sec", type=float, default=0.45,
                    help="still 模式确认停稳的最短持续秒数（默认 0.45 s）")
    ap.add_argument("--duration", type=float, default=1.0,
                    help="单次位姿雷达累积时长秒数（默认 1.0，手持推荐 0.5–0.8）")
    ap.add_argument("--max-time", type=float, default=0.0,
                    help="总采集超时上限秒数（默认 0 = 不限时，满额自动停或 Ctrl+C 结束）")
    ap.add_argument("--min-move-px", type=float, default=35.0,
                    help="去重阈值：相对上一位姿板心移动小于该像素则忽略（默认 35，0 关闭）")
    ap.add_argument("--still-px", type=float, default=12.0,
                    help="still 模式停稳阈值：连续两帧角点最大位移≤该值触发采集（默认 12，适配手持微晃）")
    ap.add_argument("--max-drift-px", type=float, default=15.0,
                    help="采后防晃阈值：采集前后角点位移超过该像素则丢弃（默认 15，0 关闭；支架固定可收紧到 5）")
    ap.add_argument("--min-sharpness", type=float, default=2.0,
                    help="防照片拖影/虚焦阈值：棋盘区域方向锐度低于该值则丢弃（默认 2.0，0 关闭）")
    ap.add_argument("--iter", type=int, default=3, help="外参迭代轮数（默认 3）")
    ap.add_argument("--max-pnp-rms", type=float, default=3.0, help="PnP 重投影上限（px）")
    ap.add_argument("--resume", action="store_true", help="续采：计入目标目录中已有位姿")
    ap.add_argument("--no-solve", action="store_true", help="只做自动采集，不执行后续内外参解算")
    ap.add_argument("--no-beep", action="store_true", help="关闭采集前终端蜂鸣提示")
    ap.add_argument("--preview", action="store_true", help="开启低延迟本地网页实时预览（电脑与同局域网手机均可看）")
    ap.add_argument("--preview-port", type=int, default=8765, help="网页预览端口（默认 8765）")
    ap.add_argument("--preview-band", default="0.20,0.75",
                    help="预览中雷达竖直重叠区比例 y_min,y_max（默认 0.20,0.75 适配 3.6mm 镜头，传 off 关闭）")
    collect.add_livox_args(ap)
    ap.add_argument("--cam-sn", default="", help="写入 extrinsic.yaml 的相机 SN（可选）")
    ap.add_argument("--lidar-sn", default="", help="写入 extrinsic.yaml 的雷达 SN（可选）")
    ap.add_argument("--notes", default="自动连续采集标定", help="写入 extrinsic.yaml 的备注")
    ap.add_argument("--dry-run", action="store_true", help="预检参数与采集命令，不连硬件")
    args = ap.parse_args()

    s = config.get_settings()
    config.assert_board_ready(s)

    if args.dry_run:
        sample = collect.collect_session(
            s=s,
            sessions_dir=args.out,
            duration=args.duration,
            min_range=args.min_range,
            max_range=args.max_range,
            connect_timeout=args.connect_timeout,
            idle_timeout=args.idle_timeout,
            livox_exe=args.livox_exe,
            host_ip=args.host_ip,
            lidar_ip=args.lidar_ip,
            dry_run=True,
        )
        print(f"[dry-run] 会话目录   : {args.out}")
        print(f"[dry-run] 结果目录   : {args.result_dir}")
        print(f"[dry-run] 触发模式   : {args.mode}（静稳≤{args.still_px:g}px / 定时间隔 {args.interval:g}s）")
        print(f"[dry-run] 质检闸门   : 防拖影锐度≥{args.min_sharpness:g} | 采后防晃≤{args.max_drift_px:g}px | 去重≥{args.min_move_px:g}px")
        print(f"[dry-run] 采集策略   : 目标 {args.target} 位姿 | 单次累积 {args.duration:g} s | 超时 {args.max_time:g} s")
        if args.preview:
            print(f"[dry-run] 网页预览   : http://127.0.0.1:{args.preview_port}（雷达带 {args.preview_band}）")
        print(f"[dry-run] 自动解算   : {'否 (--no-solve)' if args.no_solve else f'是 (内参 -> 外参 {args.iter} 轮 -> export + overlay)'}")
        print(f"[dry-run] 雷达命令   : {' '.join(sample['livox_cmd'])}")
        return 0

    preview_srv: PreviewServer | None = None
    if args.preview:
        band = parse_band(args.preview_band)
        srv = PreviewServer(port=args.preview_port, target=args.target, lidar_band=band)
        actual_port = srv.start()
        preview_srv = srv
        lan_ip = args.host_ip or s.host_ip
        print(f"📺 实时预览已启动：http://127.0.0.1:{actual_port}")
        if lan_ip:
            print(f"📱 同局域网手机/平板可访问：http://{lan_ip}:{actual_port}")
        print()

    try:
        cap = run_auto_capture(
            s=s,
            sessions_dir=args.out,
            target=args.target,
            mode=args.mode,
            interval=args.interval,
            poll_interval=args.poll_interval,
            duration=args.duration,
            max_time=args.max_time,
            min_move_px=args.min_move_px,
            still_px=args.still_px,
            still_sec=args.still_sec,
            max_drift_px=args.max_drift_px,
            min_sharpness=args.min_sharpness,
            resume=args.resume,
            beep=not args.no_beep,
            min_range=args.min_range,
            max_range=args.max_range,
            connect_timeout=args.connect_timeout,
            idle_timeout=args.idle_timeout,
            livox_exe=args.livox_exe,
            host_ip=args.host_ip,
            lidar_ip=args.lidar_ip,
            preview=preview_srv,
        )

        print(
            f"\n采集汇总：有效 {cap['n_valid']} 个 | 总尝试 {cap['attempts']} 次 | "
            f"空画面 {cap['dropped_empty']} | 重复 {cap['dropped_duplicate']} | "
            f"拖影/虚焦 {cap['dropped_blur']} | 晃动 {cap['dropped_drift']} | "
            f"失败 {cap['errors']} | 用时 {cap['elapsed_s']:.1f} s"
        )
        print(f"区域覆盖：{format_coverage(cap['zone_counts'])}")

        if args.no_solve:
            return 0 if cap["n_valid"] > 0 else 2

        if cap["n_valid"] < args.min_poses:
            print(
                f"有效位姿仅 {cap['n_valid']} 个（少于 --min-poses={args.min_poses}），"
                "已暂停自动解算；可加 --resume 补采后继续。"
            )
            return 2

        out = run_auto_solve(
            s=s,
            sessions_dir=args.out,
            result_dir=args.result_dir,
            iters=args.iter,
            max_pnp_rms=args.max_pnp_rms,
            cam_sn=args.cam_sn,
            lidar_sn=args.lidar_sn,
            notes=args.notes,
        )
        if preview_srv is not None:
            preview_srv.update(
                img=None,
                corners=None,
                status_text=(
                    f"✅ 标定全部完成 | 内参 RMS {out['intrinsics']['rms_px']:.3f} px | "
                    f"外参 RMS {out['extrinsic']['res']['rms_m']*100:.2f} cm"
                ),
                level="ok",
                n_valid=cap["n_valid"],
                target=args.target,
                zone_counts=cap["zone_counts"],
            )
            time.sleep(1.5)
    finally:
        if preview_srv is not None:
            preview_srv.stop()

    print("\n" + "=" * 64)
    print("✅ 全自动内外参标定完成")
    print("=" * 64)
    print(f"  内参文件 : {out['intrinsics_path']} (RMS {out['intrinsics']['rms_px']:.3f} px)")
    print(f"  外参产物 : {out['extrinsic_path']} (RMS {out['extrinsic']['res']['rms_m']*100:.2f} cm)")
    if out["overlay_path"]:
        print(f"  叠图验证 : {out['overlay_path']}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
