"""轻量离线交互看板导出模块（HTML / CSS / JS 已彻底分离至 calib/viz/web/）。"""
from __future__ import annotations

import base64
import dataclasses
import glob
import json
import math
import os
import shutil
from typing import Any, Optional

import cv2
import numpy as np

from ..camera.intrinsics import detect_corners
from ..camera.rectify import fov_of
from ..common.artifacts import Extrinsic
from .colorize import ColoredCloud
from .mesh import TexturedMesh
from .overlay2d import Overlay2DData

_WEB_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "web")


@dataclasses.dataclass
class BoardPose3D:
    name: str
    corners_lidar: np.ndarray  # (4, 3) float32，标定板物理外框四角（雷达坐标系）
    is_current: bool = False


def extract_session_boards(
    sessions_dir: str,
    ex: Extrinsic,
    *,
    cols: int = 6,
    rows: int = 8,
    square_mm: float = 100.0,
    current_pose: Optional[str] = None,
) -> list[BoardPose3D]:
    """扫描会话目录下的 pose_XX/image.jpg，复用 detect_corners 解算 3D 线框。"""
    square_m = square_mm / 1000.0
    poses = sorted(p for p in glob.glob(os.path.join(sessions_dir, "pose_*")) if os.path.isdir(p))
    out: list[BoardPose3D] = []
    for pdir in poses:
        name = os.path.basename(pdir)
        img_p = os.path.join(pdir, "image.jpg")
        if not os.path.exists(img_p):
            continue
        gray = cv2.imread(img_p, cv2.IMREAD_GRAYSCALE)
        if gray is None:
            continue
        candidates = [(cols - 1, rows - 1)]
        if cols != rows:
            candidates.append((rows - 1, cols - 1))
        corners = None
        nc = nr = 0
        for pat in candidates:
            ok, pts = detect_corners(gray, pat)
            if ok and pts is not None:
                corners, (nc, nr) = pts, pat
                break
        if corners is None:
            continue
        obj = np.zeros((nc * nr, 3), dtype=np.float64)
        obj[:, :2] = np.mgrid[0:nc, 0:nr].T.reshape(-1, 2) * square_m
        img_pts = np.asarray(corners, dtype=np.float64).reshape(-1, 2)

        ok_pnp, rvec, tvec = cv2.solvePnP(obj, img_pts, ex.K, ex.D, flags=cv2.SOLVEPNP_IPPE)
        if not ok_pnp:
            continue
        R_b2c, _ = cv2.Rodrigues(rvec)
        t_b2c = tvec.reshape(3)

        w_m, h_m = (nc + 1) * square_m, (nr + 1) * square_m
        box_b = np.array([
            [-square_m, -square_m, 0.0],
            [w_m - square_m, -square_m, 0.0],
            [w_m - square_m, h_m - square_m, 0.0],
            [-square_m, h_m - square_m, 0.0],
        ], dtype=np.float64)
        box_l = ((box_b @ R_b2c.T + t_b2c) - ex.t) @ ex.R
        out.append(BoardPose3D(name=name, corners_lidar=box_l.astype(np.float32), is_current=(name == current_pose)))
    return out


def _build_frustum_lines(ex: Extrinsic, depth_m: float = 4.5, coord: str = "lidar") -> list[float]:
    hfov, vfov = fov_of(ex.K, (ex.width, ex.height))
    hw = depth_m * math.tan(math.radians(hfov) / 2.0)
    hh = depth_m * math.tan(math.radians(vfov) / 2.0)
    pts_c = np.array([
        [0.0, 0.0, 0.0],
        [-hw, -hh, depth_m],
        [hw, -hh, depth_m],
        [hw, hh, depth_m],
        [-hw, hh, depth_m],
    ], dtype=np.float64)
    pts = (pts_c - ex.t) @ ex.R if coord == "lidar" else pts_c
    edges = [(0, 1), (0, 2), (0, 3), (0, 4), (1, 2), (2, 3), (3, 4), (4, 1)]
    out: list[float] = []
    for a, b in edges:
        out.extend(round(float(v), 4) for v in pts[a])
        out.extend(round(float(v), 4) for v in pts[b])
    return out


def _build_bev_grid_lines(z_floor: float, max_x: float = 16.0, half_y: float = 8.0, step: float = 2.0) -> list[float]:
    out: list[float] = []
    zf = round(float(z_floor), 3)
    x = 0.0
    while x <= max_x + 1e-6:
        out.extend([round(x, 2), -half_y, zf, round(x, 2), half_y, zf])
        x += step
    y = -half_y
    while y <= half_y + 1e-6:
        out.extend([0.0, round(y, 2), zf, max_x, round(y, 2), zf])
        y += step
    return out


def pack_frame_payload(
    cloud: ColoredCloud,
    *,
    mesh: Optional[TexturedMesh] = None,
    overlay2d: Optional[Overlay2DData] = None,
    max_points: int = 250000,
) -> dict[str, Any]:
    """将单帧点云、高清贴图网格与 2D 叠图/查表数据打包为可序列化字典。"""
    n_total = len(cloud.xyz)
    if n_total == 0:
        raise ValueError("没有可导出的点云数据（点数为 0）")

    if n_total > max_points:
        step = np.linspace(0, n_total - 1, max_points, dtype=np.int64)
        xyz, rgb, inten = cloud.xyz[step], cloud.rgb[step], cloud.intensity[step]
    else:
        xyz, rgb, inten = cloud.xyz, cloud.rgb, cloud.intensity

    n = len(xyz)
    rng = np.linalg.norm(xyz, axis=1)
    r_lo, r_hi = float(np.percentile(rng, 2)), float(np.percentile(rng, 98))
    z_lo, z_hi = float(np.percentile(xyz[:, 2], 2)), float(np.percentile(xyz[:, 2], 98))
    i_lo, i_hi = float(np.percentile(inten, 2)), float(np.percentile(inten, 98))
    i_u8 = (np.clip((inten - i_lo) / max(i_hi - i_lo, 1e-6), 0.0, 1.0) * 255.0).astype(np.uint8)

    dt_pt = np.dtype([
        ("x", "<f4"), ("y", "<f4"), ("z", "<f4"),
        ("r", "u1"), ("g", "u1"), ("b", "u1"), ("i", "u1"),
    ], align=False)
    packed = np.empty(n, dtype=dt_pt)
    packed["x"], packed["y"], packed["z"] = xyz[:, 0], xyz[:, 1], xyz[:, 2]
    packed["r"], packed["g"], packed["b"], packed["i"] = rgb[:, 0], rgb[:, 1], rgb[:, 2], i_u8

    payload: dict[str, Any] = {
        "nPts": n,
        "nTotal": n_total,
        "rangeMin": round(r_lo, 2),
        "rangeMax": round(max(r_hi, r_lo + 0.1), 2),
        "zMin": round(z_lo, 3),
        "zMax": round(max(z_hi, z_lo + 0.1), 3),
        "center": [round(float(np.median(xyz[:, k])), 3) for k in range(3)],
        "span": round(float(max(np.percentile(rng, 85), 3.0)), 3),
        "ptsB64": base64.b64encode(packed.tobytes()).decode("ascii"),
        "nTris": 0,
        "mvB64": "",
        "miB64": "",
        "texB64": "",
        "o2d": None,
    }

    if mesh is not None and len(mesh.indices) > 0:
        dt_mv = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("u", "<u2"), ("v", "<u2")], align=False)
        mv = np.empty(len(mesh.xyz), dtype=dt_mv)
        mv["x"], mv["y"], mv["z"] = mesh.xyz[:, 0], mesh.xyz[:, 1], mesh.xyz[:, 2]
        mv["u"], mv["v"] = mesh.uv[:, 0], mesh.uv[:, 1]
        payload["nTris"] = len(mesh.indices)
        payload["mvB64"] = base64.b64encode(mv.tobytes()).decode("ascii")
        payload["miB64"] = base64.b64encode(mesh.indices.astype("<u4").tobytes()).decode("ascii")
        payload["texB64"] = base64.b64encode(mesh.jpeg_bytes).decode("ascii")

    if overlay2d is not None:
        payload["o2d"] = {
            "w": overlay2d.width,
            "h": overlay2d.height,
            "lw": overlay2d.lookup_grid_w,
            "lh": overlay2d.lookup_grid_h,
            "range": base64.b64encode(overlay2d.range_jpg).decode("ascii"),
            "intensity": base64.b64encode(overlay2d.intensity_jpg).decode("ascii"),
            "height": base64.b64encode(overlay2d.height_jpg).decode("ascii"),
            "edge": base64.b64encode(overlay2d.edge_jpg).decode("ascii"),
            "lxyz": base64.b64encode(overlay2d.lookup_xyz.astype("<f4").tobytes()).decode("ascii"),
            "lint": base64.b64encode(overlay2d.lookup_int.astype("<f4").tobytes()).decode("ascii"),
        }
    return payload


def write_frame_js(out_dir: str, frame_id: str, payload: dict[str, Any]) -> str:
    """将单帧数据写入 out_dir/frames/<frame_id>.js（无 CORS 限制的脚本模块）。"""
    frames_dir = os.path.join(out_dir, "frames")
    os.makedirs(frames_dir, exist_ok=True)
    js_path = os.path.join(frames_dir, f"{frame_id}.js")
    body = f"window.__CLOUD_VIZ_REGISTER_FRAME__({json.dumps(frame_id)}, {json.dumps(payload, separators=(',', ':'))});\n"
    with open(js_path, "w", encoding="utf-8", newline="\n") as f:
        f.write(body)
    return js_path


def write_viewer_site(
    out_dir: str,
    ex: Extrinsic,
    frame_entries: list[dict[str, str]],
    *,
    boards: Optional[list[BoardPose3D]] = None,
    videos: Optional[list[dict[str, str]]] = None,
    title: str = "真彩 3D 实景与标定看板",
    coord: str = "lidar",
    z_floor: float = -1.2,
    max_range_grid: float = 16.0,
) -> str:
    """部署分离的前端文件（index.html / style.css / app.js）并生成 frames/manifest.js。"""
    os.makedirs(out_dir, exist_ok=True)
    frames_dir = os.path.join(out_dir, "frames")
    os.makedirs(frames_dir, exist_ok=True)

    for fname in ("index.html", "style.css", "app.js"):
        shutil.copyfile(os.path.join(_WEB_DIR, fname), os.path.join(out_dir, fname))

    q = ex.quality or {}
    q_parts = []
    if "rms_point_plane_cm" in q:
        q_parts.append(f"外参 RMS {q['rms_point_plane_cm']} cm")
    if "p95_abs_cm" in q:
        q_parts.append(f"P95 {q['p95_abs_cm']} cm")
    if "n_poses" in q:
        q_parts.append(f"{q['n_poses']} 位姿")
    hfov, vfov = fov_of(ex.K, (ex.width, ex.height))
    quality_str = " · ".join(q_parts) if q_parts else f"FOV {hfov:.1f}°×{vfov:.1f}°"

    manifest = {
        "title": title,
        "quality": quality_str,
        "frames": frame_entries,
        "frustum": _build_frustum_lines(ex, depth_m=4.5, coord=coord),
        "bevGrid": _build_bev_grid_lines(z_floor=z_floor, max_x=max_range_grid),
        "boards": [
            {
                "name": b.name,
                "corners": [[round(float(v), 4) for v in pt] for pt in b.corners_lidar],
            }
            for b in (boards or [])
        ],
        "videos": videos or [],
    }
    manifest_path = os.path.join(frames_dir, "manifest.js")
    with open(manifest_path, "w", encoding="utf-8", newline="\n") as f:
        f.write(f"window.__CLOUD_VIZ_MANIFEST__ = {json.dumps(manifest, ensure_ascii=False, separators=(',', ':'))};\n")

    return os.path.join(out_dir, "index.html")
