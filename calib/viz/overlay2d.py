"""2D 多维叠图（距离 / 反射强度 / 高度）与边缘对齐验证图生成。"""
from __future__ import annotations

import dataclasses

import cv2
import numpy as np

from ..common.artifacts import Extrinsic
from ..extrinsic.overlay import render_points
from .colorize import filter_lidar_range


@dataclasses.dataclass
class Overlay2DData:
    width: int
    height: int
    range_jpg: bytes       # 按距离着色叠图
    intensity_jpg: bytes   # 按反射强度着色叠图（核对黑白格对齐）
    height_jpg: bytes      # 按高度 Z 着色叠图
    edge_jpg: bytes        # 图像 Canny 边缘（青）vs 点云深度跳变边缘（红橙）
    lookup_grid_w: int
    lookup_grid_h: int
    lookup_xyz: np.ndarray # (lookup_grid_h, lookup_grid_w, 3) float32 (NaN if missing)
    lookup_int: np.ndarray # (lookup_grid_h, lookup_grid_w) float32


def render_edge_alignment(img_bgr: np.ndarray, depth_grid: np.ndarray) -> np.ndarray:
    """生成图像 Canny 边缘（青色）与点云深度跳变边缘（红橙色）叠加验证图。"""
    h, w = img_bgr.shape[:2]
    gray = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2GRAY)
    img_edges = cv2.Canny(cv2.GaussianBlur(gray, (5, 5), 1.0), 60, 150)

    d = depth_grid.astype(np.float32)
    valid = np.isfinite(d)
    dx = np.zeros_like(d)
    dy = np.zeros_like(d)
    ok_x = valid[:, 1:] & valid[:, :-1]
    dx[:, :-1] = np.where(ok_x, np.abs(d[:, 1:] - d[:, :-1]) / np.maximum(np.minimum(d[:, 1:], d[:, :-1]), 0.5), 0.0)
    ok_y = valid[1:, :] & valid[:-1, :]
    dy[:-1, :] = np.where(ok_y, np.abs(d[1:, :] - d[:-1, :]) / np.maximum(np.minimum(d[1:, :], d[:-1, :]), 0.5), 0.0)
    grad = np.maximum(dx, dy)
    lidar_edge_small = (grad > 0.055).astype(np.uint8) * 255
    lidar_edges = cv2.resize(lidar_edge_small, (w, h), interpolation=cv2.INTER_NEAREST)
    lidar_edges = cv2.dilate(lidar_edges, np.ones((3, 3), np.uint8), iterations=1)

    canvas = (img_bgr.astype(np.float32) * 0.42).astype(np.uint8)
    canvas[img_edges > 0] = (255, 220, 40)
    canvas[lidar_edges > 0] = (40, 110, 255)
    overlap = (img_edges > 0) & (lidar_edges > 0)
    canvas[overlap] = (90, 255, 110)
    return canvas


def _encode_jpg(img_bgr: np.ndarray, quality: int = 86) -> bytes:
    ok, buf = cv2.imencode(".jpg", img_bgr, [int(cv2.IMWRITE_JPEG_QUALITY), int(quality)])
    if not ok:
        raise RuntimeError("JPEG 编码失败")
    return buf.tobytes()


def project_in_frame(
    xyz_lidar: np.ndarray,
    intensity: np.ndarray,
    img_shape: tuple[int, int],
    ex: Extrinsic,
    *,
    min_range: float = 0.3,
    max_range: float = 30.0,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """过滤有效距离与视场内点云，返回 (uv_in, pts_lidar_in, inten_in, rng_in)。"""
    h, w = img_shape[:2]
    pts_l, inten, rng_all = filter_lidar_range(xyz_lidar, intensity, min_range, max_range)
    pts_c = pts_l @ ex.R.T + ex.t
    front = pts_c[:, 2] > max(0.1, min_range * 0.5)
    pts_l, pts_c, inten, rng_all = pts_l[front], pts_c[front], inten[front], rng_all[front]

    uv, _ = cv2.projectPoints(pts_c, np.zeros(3), np.zeros(3), ex.K, ex.D)
    uv = uv.reshape(-1, 2)
    u = np.round(uv[:, 0]).astype(np.int32)
    v = np.round(uv[:, 1]).astype(np.int32)
    inside = (u >= 0) & (u < w) & (v >= 0) & (v < h)
    uv_in = np.column_stack([u[inside], v[inside]])
    return uv_in, pts_l[inside], inten[inside], rng_all[inside]


def build_overlay2d_data(
    xyz_lidar: np.ndarray,
    intensity: np.ndarray,
    img_bgr: np.ndarray,
    ex: Extrinsic,
    depth_grid: np.ndarray,
    *,
    min_range: float = 0.3,
    max_range: float = 30.0,
    lookup_w: int = 240,
    lookup_h: int = 135,
    jpg_quality: int = 86,
) -> Overlay2DData:
    """构建 2D 滑块对比所需的四类叠加图层与点击反查 3D 栅格（直接复用 extrinsic.overlay.render_points）。"""
    h, w = img_bgr.shape[:2]
    uv_in, pts_l, inten, rng_all = project_in_frame(
        xyz_lidar, intensity, (h, w), ex, min_range=min_range, max_range=max_range,
    )

    img_range = render_points(img_bgr, uv_in, rng_all, radius=1, alpha=0.82, colormap=cv2.COLORMAP_JET)
    img_inten = render_points(img_bgr, uv_in, rng_all, radius=1, alpha=0.86, values=inten, colormap=cv2.COLORMAP_TURBO)
    img_height = render_points(img_bgr, uv_in, rng_all, radius=1, alpha=0.82, values=pts_l[:, 2], colormap=cv2.COLORMAP_VIRIDIS)
    img_edge = render_edge_alignment(img_bgr, depth_grid)

    gx = np.clip((uv_in[:, 0] * lookup_w // w), 0, lookup_w - 1)
    gy = np.clip((uv_in[:, 1] * lookup_h // h), 0, lookup_h - 1)
    order = np.argsort(-rng_all)
    l_xyz = np.full((lookup_h, lookup_w, 3), np.nan, dtype=np.float32)
    l_int = np.full((lookup_h, lookup_w), np.nan, dtype=np.float32)
    l_xyz[gy[order], gx[order]] = pts_l[order].astype(np.float32)
    l_int[gy[order], gx[order]] = inten[order]

    return Overlay2DData(
        width=w,
        height=h,
        range_jpg=_encode_jpg(img_range, jpg_quality),
        intensity_jpg=_encode_jpg(img_inten, jpg_quality),
        height_jpg=_encode_jpg(img_height, jpg_quality),
        edge_jpg=_encode_jpg(img_edge, jpg_quality),
        lookup_grid_w=lookup_w,
        lookup_grid_h=lookup_h,
        lookup_xyz=l_xyz,
        lookup_int=l_int,
    )
