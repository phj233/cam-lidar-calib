"""离线视频导出模块（支持多帧序列与 3D 真彩点云旋转，自动检测画幅与浏览器兼容编码）。"""
from __future__ import annotations

import glob
import math
import os
from typing import Optional

import cv2
import numpy as np

from ..common import pcd
from ..common.artifacts import Extrinsic
from ..extrinsic.overlay import render_points
from .colorize import colorize_points
from .mesh import build_textured_mesh
from .overlay2d import project_in_frame, render_edge_alignment


def _put_banner(img: np.ndarray, text: str) -> np.ndarray:
    """在画面顶部拼接标题栏（不遮挡画面内容），并确保宽高均为偶数。"""
    bar_h = 44
    h, w = img.shape[:2]
    bar = np.full((bar_h, w, 3), (24, 18, 14), dtype=np.uint8)
    cv2.putText(bar, text, (16, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.72, (235, 242, 255), 2, cv2.LINE_AA)
    out = np.vstack([bar, img])
    oh, ow = out.shape[:2]
    if oh % 2 == 1:
        out = np.vstack([out, out[-1:]])
    if ow % 2 == 1:
        out = np.hstack([out, out[:, -1:]])
    return out


def _open_writer(out_path: str, fps: float, width: int, height: int) -> cv2.VideoWriter:
    """根据扩展名自动选择浏览器兼容编码器（.webm 用 VP80；.mp4 优先 avc1 回退 mp4v）。"""
    ext = os.path.splitext(out_path)[1].lower()
    if ext == ".webm":
        w = cv2.VideoWriter(out_path, cv2.VideoWriter.fourcc(*"VP80"), fps, (width, height))
        if w.isOpened():
            return w
    for cc in ("avc1", "mp4v"):
        w = cv2.VideoWriter(out_path, cv2.VideoWriter.fourcc(*cc), fps, (width, height))
        if w.isOpened():
            return w
    raise RuntimeError(f"无法打开视频编码器写入: {out_path}")


def _auto_video_size(img_w: int, img_h: int, long_edge: int = 1280) -> tuple[int, int]:
    """根据输入图像方向自动决定视频分辨率（横屏 16:9 / 竖屏 9:16，保证偶数尺寸）。"""
    if img_w >= img_h:
        w = long_edge
        h = int(round(long_edge * img_h / img_w))
    else:
        h = long_edge
        w = int(round(long_edge * img_w / img_h))
    return (w // 2) * 2, (h // 2) * 2


def export_sequence_video(
    sessions_dir: str,
    ex: Extrinsic,
    out_video: str,
    *,
    mode: str = "quad",
    fps: float = 4.0,
    width: int = 1280,
    min_range: float = 0.3,
    max_range: float = 30.0,
) -> int:
    """将 sessions 目录下全部 pose_XX 导出为演示视频（.webm 或 .mp4）。"""
    poses = sorted(p for p in glob.glob(os.path.join(sessions_dir, "pose_*")) if os.path.isdir(p))
    if not poses:
        raise SystemExit(f"未在 {sessions_dir} 下找到 pose_* 目录")

    os.makedirs(os.path.dirname(os.path.abspath(out_video)) or ".", exist_ok=True)
    writer: Optional[cv2.VideoWriter] = None
    count = 0

    for idx, pdir in enumerate(poses):
        name = os.path.basename(pdir)
        img_p = os.path.join(pdir, "image.jpg")
        pcd_p = os.path.join(pdir, "cloud.pcd")
        if not (os.path.exists(img_p) and os.path.exists(pcd_p)):
            continue

        img = cv2.imread(img_p, cv2.IMREAD_COLOR)
        if img is None:
            continue
        h, w = img.shape[:2]
        d = pcd.read_pcd(pcd_p)
        pts_l = pcd.xyz(d)
        inten = d["intensity"].astype(np.float32) if "intensity" in d else np.zeros(len(pts_l), dtype=np.float32)
        uv_in, pts_in, inten_in, rng_in = project_in_frame(
            pts_l, inten, (h, w), ex, min_range=min_range, max_range=max_range,
        )

        if mode == "quad":
            ov_i = render_points(img, uv_in, rng_in, radius=1, alpha=0.86, values=inten_in, colormap=cv2.COLORMAP_TURBO)
            ov_r = render_points(img, uv_in, rng_in, radius=1, alpha=0.82, colormap=cv2.COLORMAP_JET)
            mesh = build_textured_mesh(pts_l, img, ex, grid_w=320, grid_h=180, fill_passes=1, smooth_depth=False)
            ov_e = render_edge_alignment(img, mesh.depth_grid)
            vid_w, vid_h = _auto_video_size(w, h, long_edge=width)
            pw, ph = (vid_w // 2 // 2) * 2, (vid_h // 2 // 2) * 2

            def _tile(im, label):
                t = cv2.resize(im, (pw, ph), interpolation=cv2.INTER_AREA)
                cv2.rectangle(t, (0, 0), (195, 28), (16, 20, 28), -1)
                cv2.putText(t, label, (10, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (235, 245, 255), 1, cv2.LINE_AA)
                return t

            top = np.hstack([_tile(img, "RAW IMAGE"), _tile(ov_i, "INTENSITY OVERLAY")])
            bot = np.hstack([_tile(ov_r, "RANGE OVERLAY"), _tile(ov_e, "EDGE ALIGNMENT")])
            frame = _put_banner(np.vstack([top, bot]), f"{name}  [{idx + 1}/{len(poses)}]  |  pts={len(uv_in)}")
        else:
            if mode == "intensity":
                vis = render_points(img, uv_in, rng_in, radius=1, alpha=0.86, values=inten_in, colormap=cv2.COLORMAP_TURBO)
            elif mode == "range":
                vis = render_points(img, uv_in, rng_in, radius=1, alpha=0.82, colormap=cv2.COLORMAP_JET)
            elif mode == "height":
                vis = render_points(img, uv_in, rng_in, radius=1, alpha=0.82, values=pts_in[:, 2], colormap=cv2.COLORMAP_VIRIDIS)
            elif mode == "edge":
                mesh = build_textured_mesh(pts_l, img, ex, grid_w=320, grid_h=180, fill_passes=1, smooth_depth=False)
                vis = render_edge_alignment(img, mesh.depth_grid)
            else:
                raise ValueError(f"未知视频模式: {mode}")
            vid_w, vid_h = _auto_video_size(w, h, long_edge=width)
            vis = cv2.resize(vis, (vid_w, vid_h), interpolation=cv2.INTER_AREA)
            frame = _put_banner(vis, f"{name}  [{idx + 1}/{len(poses)}]  |  mode={mode}  |  pts={len(uv_in)}")

        if writer is None:
            fh_out, fw_out = frame.shape[:2]
            writer = _open_writer(out_video, fps, fw_out, fh_out)
        assert writer is not None
        writer.write(frame)
        count += 1

    if writer is not None:
        writer.release()
    print(f"[Video:sequence/{mode}] 已导出 {count} 帧 -> {out_video}")
    return count


def export_orbit_video(
    image_path: str,
    cloud_path: str,
    ex: Extrinsic,
    out_video: str,
    *,
    n_frames: int = 90,
    fps: float = 30.0,
    long_edge: int = 1280,
    yaw_span_deg: float = 70.0,
    min_range: float = 0.3,
    max_range: float = 30.0,
) -> int:
    """将单帧真彩 3D 点云绕场景中心平滑摆动渲染为视频（自动检测相机朝向与横竖画幅）。"""
    img = cv2.imread(image_path, cv2.IMREAD_COLOR)
    if img is None:
        raise SystemExit(f"读不出图像: {image_path}")
    img_h, img_w = img.shape[:2]
    width, height = _auto_video_size(img_w, img_h, long_edge=long_edge)

    d = pcd.read_pcd(cloud_path)
    xyz = pcd.xyz(d)
    inten = d["intensity"].astype(np.float32) if "intensity" in d else np.zeros(len(xyz), dtype=np.float32)

    cloud = colorize_points(xyz, inten, img, ex, min_range=min_range, max_range=max_range, coord="lidar")
    pts = cloud.xyz.astype(np.float64)
    bgr = cloud.rgb[:, ::-1].copy()

    fwd0 = ex.R.T @ np.array([0.0, 0.0, 1.0])
    up0 = ex.R.T @ np.array([0.0, -1.0, 0.0])
    right0 = ex.R.T @ np.array([1.0, 0.0, 0.0])
    fwd0 /= np.linalg.norm(fwd0)
    up0 /= np.linalg.norm(up0)
    right0 /= np.linalg.norm(right0)

    center = np.median(pts, axis=0)
    rng = np.linalg.norm(pts, axis=1)
    dist = float(max(np.percentile(rng, 85) * 0.88, 3.8))
    fx = fy = 0.85 * max(width, height)
    cx, cy = width / 2.0, height / 2.0

    os.makedirs(os.path.dirname(os.path.abspath(out_video)) or ".", exist_ok=True)
    writer: Optional[cv2.VideoWriter] = None

    for i in range(n_frames):
        phase = 2.0 * math.pi * i / n_frames
        dyaw = math.radians(yaw_span_deg / 2.0) * math.sin(phase)
        dpitch = 0.14 + 0.07 * math.cos(phase)

        back_dir = (
            (-math.cos(dyaw) * fwd0 + math.sin(dyaw) * right0) * math.cos(dpitch)
            + math.sin(dpitch) * up0
        )
        eye = center + dist * back_dir

        fwd = center - eye
        fwd /= np.linalg.norm(fwd)
        right = np.cross(fwd, up0)
        right /= np.linalg.norm(right)
        cam_up = np.cross(right, fwd)

        rel = pts - eye
        xc = rel @ right
        yc = -(rel @ cam_up)
        zc = rel @ fwd

        ok = zc > 0.2
        xc, yc, zc, c_ok = xc[ok], yc[ok], zc[ok], bgr[ok]
        u = np.asarray(np.round(fx * xc / zc + cx), dtype=np.int32)
        v = np.asarray(np.round(fy * yc / zc + cy), dtype=np.int32)
        inb = (u >= 0) & (u < width - 1) & (v >= 0) & (v < height - 1)
        u, v, zc, c_ok = u[inb], v[inb], zc[inb], c_ok[inb]

        order = np.argsort(-zc)
        u, v, c_ok = u[order], v[order], c_ok[order]

        frame = np.full((height, width, 3), (22, 16, 13), dtype=np.uint8)
        frame[v, u] = c_ok
        frame[v, u + 1] = c_ok
        frame[v + 1, u] = c_ok
        frame[v + 1, u + 1] = c_ok

        frame = _put_banner(frame, f"3D True-Color Point Cloud Orbit  |  frame {i + 1}/{n_frames}  |  pts={len(pts)}")
        if writer is None:
            fh_out, fw_out = frame.shape[:2]
            writer = _open_writer(out_video, fps, fw_out, fh_out)
        assert writer is not None
        writer.write(frame)

    if writer is not None:
        writer.release()
    print(f"[Video:orbit] 已导出 {n_frames} 帧 ({width}x{height}@{fps:.0f}fps) -> {out_video}")
    return n_frames
