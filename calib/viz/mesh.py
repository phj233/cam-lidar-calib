"""基于雷达深度的高清 3D 贴图三角网格构建（边缘保持平滑 + 防拉丝切割）。"""
from __future__ import annotations

import dataclasses

import cv2
import numpy as np

from ..common.artifacts import Extrinsic
from .colorize import filter_lidar_range


@dataclasses.dataclass
class TexturedMesh:
    xyz: np.ndarray         # (V, 3) float32
    uv: np.ndarray          # (V, 2) uint16, normalized [0, 65535]
    indices: np.ndarray     # (T, 3) uint32
    jpeg_bytes: bytes       # full-res JPEG texture
    depth_grid: np.ndarray  # (grid_h, grid_w) float32, camera-frame Z (NaN if missing)


def build_textured_mesh(
    xyz_lidar: np.ndarray,
    img_bgr: np.ndarray,
    ex: Extrinsic,
    *,
    grid_w: int = 640,
    grid_h: int = 360,
    min_range: float = 0.3,
    max_range: float = 30.0,
    fill_passes: int = 2,
    smooth_depth: bool = True,
    jump_min_m: float = 0.12,
    jump_rel: float = 0.045,
    coord: str = "lidar",
    jpeg_quality: int = 96,
) -> TexturedMesh:
    """用雷达深度构建高精细度、像素精确对齐的 3D 网格，并贴上 1080p 原图纹理。"""
    h, w = img_bgr.shape[:2]
    pts_l, _, _ = filter_lidar_range(xyz_lidar, None, min_range, max_range)

    pts_c = pts_l @ ex.R.T + ex.t
    pts_c = pts_c[pts_c[:, 2] > max(0.1, min_range * 0.5)]

    uv, _ = cv2.projectPoints(pts_c, np.zeros(3), np.zeros(3), ex.K, ex.D)
    uv = uv.reshape(-1, 2)
    inside = (uv[:, 0] >= 0) & (uv[:, 0] < w) & (uv[:, 1] >= 0) & (uv[:, 1] < h)
    uv = uv[inside]
    z = pts_c[inside, 2]

    gx = np.clip((uv[:, 0] * grid_w / w).astype(np.int32), 0, grid_w - 1)
    gy = np.clip((uv[:, 1] * grid_h / h).astype(np.int32), 0, grid_h - 1)

    z_min = np.full((grid_h, grid_w), np.inf, dtype=np.float64)
    np.minimum.at(z_min, (gy, gx), z)
    fg = z <= (z_min[gy, gx] + 0.10)
    z_sum = np.zeros((grid_h, grid_w), dtype=np.float64)
    z_cnt = np.zeros((grid_h, grid_w), dtype=np.int32)
    np.add.at(z_sum, (gy[fg], gx[fg]), z[fg])
    np.add.at(z_cnt, (gy[fg], gx[fg]), 1)

    depth = np.full((grid_h, grid_w), np.nan, dtype=np.float64)
    has = z_cnt > 0
    depth[has] = z_sum[has] / z_cnt[has]

    shifts = [(-1, 0), (1, 0), (0, -1), (0, 1), (-1, -1), (-1, 1), (1, -1), (1, 1)]

    def _shift_stack(arr: np.ndarray) -> np.ndarray:
        stack = []
        for dy, dx in shifts:
            nb = np.full_like(arr, np.nan)
            y0s, y1s = max(0, -dy), grid_h - max(0, dy)
            x0s, x1s = max(0, -dx), grid_w - max(0, dx)
            y0d, y1d = max(0, dy), grid_h - max(0, -dy)
            x0d, x1d = max(0, dx), grid_w - max(0, -dx)
            nb[y0d:y1d, x0d:x1d] = arr[y0s:y1s, x0s:x1s]
            stack.append(nb)
        return np.stack(stack, axis=0)

    for _ in range(fill_passes):
        miss = np.isnan(depth)
        if not np.any(miss):
            break
        nb_arr = _shift_stack(depth)
        cnt_nb = np.sum(~np.isnan(nb_arr), axis=0)
        cand = miss & (cnt_nb >= 3)
        if not np.any(cand):
            break
        vals = nb_arr[:, cand]
        z_lo = np.nanmin(vals, axis=0)
        z_hi = np.nanmax(vals, axis=0)
        z_med = np.nanmedian(vals, axis=0)
        smooth_ok = (z_hi - z_lo) < np.maximum(0.16, 0.06 * z_lo)
        cy, cx = np.nonzero(cand)
        depth[cy[smooth_ok], cx[smooth_ok]] = z_med[smooth_ok]

    if smooth_depth:
        valid_d = ~np.isnan(depth)
        nb_arr = _shift_stack(depth)
        diff = np.abs(nb_arr - depth[None, :, :])
        same_plane = (~np.isnan(nb_arr)) & (diff < 0.08)
        w_sum = np.where(valid_d, 2.0, 0.0) + np.sum(same_plane, axis=0)
        v_sum = np.where(valid_d, 2.0 * np.nan_to_num(depth), 0.0) + np.sum(
            np.where(same_plane, np.nan_to_num(nb_arr), 0.0), axis=0
        )
        depth = np.where(valid_d, v_sum / np.maximum(w_sum, 1.0), np.nan)

    valid = ~np.isnan(depth)
    vy, vx = np.nonzero(valid)
    u_px = (vx.astype(np.float64) + 0.5) * (w / grid_w)
    v_px = (vy.astype(np.float64) + 0.5) * (h / grid_h)
    pts_2d = np.stack([u_px, v_px], axis=1).reshape(-1, 1, 2)
    rays = cv2.undistortPoints(pts_2d, ex.K, ex.D).reshape(-1, 2)
    zv = depth[vy, vx]
    Pc_v = np.column_stack([rays[:, 0] * zv, rays[:, 1] * zv, zv])
    Pl_v = (Pc_v - ex.t) @ ex.R
    xyz_v = (Pl_v if coord == "lidar" else Pc_v).astype(np.float32)
    uv_norm = np.column_stack([u_px / w, v_px / h])
    uv_u16 = np.clip(np.round(uv_norm * 65535.0), 0, 65535).astype(np.uint16)

    vid = np.full((grid_h, grid_w), -1, dtype=np.int32)
    vid[vy, vx] = np.arange(len(vy), dtype=np.int32)

    i00, i10, i01, i11 = vid[:-1, :-1], vid[:-1, 1:], vid[1:, :-1], vid[1:, 1:]
    z00, z10, z01, z11 = depth[:-1, :-1], depth[:-1, 1:], depth[1:, :-1], depth[1:, 1:]

    def _tris(a, b, c, za, zb, zc):
        ok = (a >= 0) & (b >= 0) & (c >= 0)
        zmin = np.minimum(np.minimum(za, zb), zc)
        zmax = np.maximum(np.maximum(za, zb), zc)
        cont = ok & ((zmax - zmin) < np.maximum(jump_min_m, jump_rel * zmin))
        return np.column_stack([a[cont], b[cont], c[cont]])

    t1 = _tris(i00, i10, i01, z00, z10, z01)
    t2 = _tris(i10, i11, i01, z10, z11, z01)
    tris = np.vstack([t1, t2]).astype(np.uint32)

    ok_enc, buf = cv2.imencode(".jpg", img_bgr, [int(cv2.IMWRITE_JPEG_QUALITY), int(jpeg_quality)])
    if not ok_enc:
        raise RuntimeError("JPEG 纹理编码失败")

    return TexturedMesh(
        xyz=xyz_v,
        uv=uv_u16,
        indices=tris,
        jpeg_bytes=buf.tobytes(),
        depth_grid=depth.astype(np.float32),
    )
