"""合成数据生成器：在无硬件的情况下验证标定流水线与求解器。

生成内容严格模拟真实现场：
  1. 相机侧：把 9x7 棋盘投影到 1920x1080，加 0.2 px 像素噪声，再用 cv2.solvePnP 反解
     （这样相机侧平面误差就跟真实检测一致，而不是直接抄真值）。
  2. 雷达侧：在板面上均匀采样，用真值外参变到雷达系，加径向测距噪声（默认 1.5 cm，
     对应 HAP 的 <2 cm 随机误差），再掺 30% 背景离群点。
  3. 用正逆变换保证两块"证据"来自同一个真值，求解器不应看到真值。
"""
from __future__ import annotations

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from ..camera.intrinsics import board_object_points as _board_object_points
from .solve import BoardObs

IMG_W, IMG_H = 1920, 1080
BOARD_COLS, BOARD_ROWS = 9, 7          # 方格数
SQUARE_M = 0.10                        # 格子边长 100 mm
BOARD_W = (BOARD_COLS - 1) * SQUARE_M  # 内角点跨度 0.8 m
BOARD_H = (BOARD_ROWS - 1) * SQUARE_M  # 0.6 m
BOARD_PAD = 0.05                       # 板比角点外沿再大 5 cm


def make_K(fx: float = 2069.0) -> np.ndarray:
    """默认 2069 px ≈ 6 mm 镜头 @ 2.9 µm 像元（1080p）。"""
    return np.array([[fx, 0, (IMG_W - 1) / 2],
                     [0, fx, (IMG_H - 1) / 2],
                     [0, 0, 1]], dtype=float)


def board_object_points() -> np.ndarray:
    """内角点在板系下的坐标（板心为原点，z=0）。"""
    return _board_object_points(BOARD_COLS, BOARD_ROWS, SQUARE_M).astype(np.float64)


def make_checkerboard_image(cols: int = BOARD_COLS, rows: int = BOARD_ROWS,
                            cell_px: int = 100) -> np.ndarray:
    """生成黑白棋盘格灰度图（供内参/流水线合成自测复用）。"""
    img = np.full((rows * cell_px, cols * cell_px), 255, np.uint8)
    for r in range(rows):
        for c in range(cols):
            if (r + c) % 2 == 0:
                img[r * cell_px:(r + 1) * cell_px, c * cell_px:(c + 1) * cell_px] = 0
    return img


def look_direction(az_deg: float, el_deg: float) -> np.ndarray:
    """相机系（x右, y下, z前）下由方位角/俯仰角（度）给出的单位视线方向。"""
    az_r, el_r = np.radians(az_deg), np.radians(el_deg)
    return np.array([np.sin(az_r) * np.cos(el_r),
                     -np.sin(el_r),
                     np.cos(az_r) * np.cos(el_r)], dtype=float)


def _unit(v: np.ndarray) -> np.ndarray:
    return v / np.linalg.norm(v)


def board_basis(look_dir: np.ndarray) -> np.ndarray:
    """板法向朝相机（-look_dir）的初始正交基 [x_b, y_b, z_b]。"""
    z_b = _unit(-look_dir)
    up = np.array([0.0, -1.0, 0.0])
    x_b = _unit(np.cross(up, z_b))
    y_b = np.cross(z_b, x_b)
    return np.column_stack([x_b, y_b, z_b])


def _board_rotation(look_dir: np.ndarray, yaw_deg: float, pitch_deg: float) -> np.ndarray:
    """板法向朝相机（即指向 -look_dir 方向），再叠加板自身 yaw/pitch。"""
    R0 = board_basis(look_dir)
    ty = Rotation.from_euler("y", yaw_deg, degrees=True).as_matrix()
    tx = Rotation.from_euler("x", pitch_deg, degrees=True).as_matrix()
    return R0 @ ty @ tx


def lidar_spherical(P: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Livox 系 (x前, y左, z上) 下的方位角/俯仰角（度）。"""
    az = np.degrees(np.arctan2(P[:, 1], P[:, 0]))
    el = np.degrees(np.arctan2(P[:, 2], np.hypot(P[:, 0], P[:, 1])))
    return az, el


def make_dataset(T_gt: np.ndarray, n_poses: int = 12, seed: int = 0,
                 range_sigma: float = 0.015, pix_sigma: float = 0.2,
                 n_surface: int = 900, outlier_frac: float = 0.30,
                 parallel_normals: bool = False, one_axis: bool = False
                 ) -> tuple[list[BoardObs], np.ndarray, dict]:
    """返回 (观测列表, K, 元信息)。T_gt 为 LiDAR->Camera 真值。

    parallel_normals=True : 所有板法向完全相同（秩 1，真正不可观测）
    one_axis=True         : 只绕一个轴摆动（秩 2，弱约束但可算）
    """
    rng = np.random.default_rng(seed)
    K = make_K()
    obj = board_object_points()
    obs: list[BoardObs] = []
    used = []

    # 方位角必须落在相机水平半视场(≈25°)内，否则板压根不在画面里
    az_rng, el_rng, dist_rng = (-15.0, 15.0), (-3.0, 3.0), (3.5, 7.0)
    tries = 0
    while len(obs) < n_poses and tries < 4000:
        tries += 1
        if parallel_normals:
            # 真正平行：所有位姿的板姿态与朝向都相同，只有距离变。
            # （只把 yaw/pitch 归零是不够的——az/el 变化仍会让法向绕成一圈，那是秩 2 不是秩 1。）
            az = el = 0.0
        elif one_axis:
            # 只绕板自身 y 轴摆动 -> 法向在相机系里张成一个平面（秩 2）
            az = el = 0.0
        else:
            az = float(rng.uniform(*az_rng))
            el = float(rng.uniform(*el_rng))
        dist = float(rng.uniform(*dist_rng))
        yaw = 0.0 if parallel_normals else float(rng.uniform(-25, 25))
        pitch = 0.0 if (parallel_normals or one_axis) else float(rng.uniform(-20, 20))

        # 相机系下的板心方向（x 右, y 下, z 前）
        d = look_direction(az, el)
        R_bc = _board_rotation(d, yaw, pitch)
        t_bc = d * dist

        # --- 相机：投影 + 像素噪声 + PnP 反解
        rvec, _ = cv2.Rodrigues(R_bc)
        img_pts, _ = cv2.projectPoints(obj, rvec, t_bc, K, None)
        img_pts = img_pts.reshape(-1, 2) + rng.normal(0, pix_sigma, (obj.shape[0], 2))
        if not (np.all(img_pts[:, 0] > 40) and np.all(img_pts[:, 0] < IMG_W - 40)
                and np.all(img_pts[:, 1] > 40) and np.all(img_pts[:, 1] < IMG_H - 40)):
            continue
        ok, rvec_pnp, tvec_pnp = cv2.solvePnP(obj, img_pts, K, None,
                                              flags=cv2.SOLVEPNP_IPPE)
        if not ok:
            continue
        R_pnp, _ = cv2.Rodrigues(rvec_pnp)

        # --- 雷达：板面采样 + 径向噪声 + 背景离群
        nu = max(int(np.ceil(np.sqrt(n_surface * BOARD_W / BOARD_H))), 4)
        nv = max(int(np.ceil(n_surface / nu)), 4)
        u = rng.uniform(-BOARD_W / 2 - BOARD_PAD, BOARD_W / 2 + BOARD_PAD, nu * nv)
        v = rng.uniform(-BOARD_H / 2 - BOARD_PAD, BOARD_H / 2 + BOARD_PAD, nu * nv)
        keep = (np.abs(u) <= BOARD_W / 2 + BOARD_PAD) & (np.abs(v) <= BOARD_H / 2 + BOARD_PAD)
        board_pts = np.stack([u[keep], v[keep], np.zeros(keep.sum())], axis=-1)
        pts_cam = board_pts @ R_bc.T + t_bc

        R_gt, t_gt = T_gt[:3, :3], T_gt[:3, 3]
        pts_lid = (pts_cam - t_gt) @ R_gt          # = R^T (p - t)
        rng_norm = np.linalg.norm(pts_lid, axis=1, keepdims=True)
        pts_lid = pts_lid + pts_lid / rng_norm * rng.normal(0, range_sigma, rng_norm.shape)

        # 视场校验（HAP: 120°x25°）
        az_l, el_l = lidar_spherical(pts_lid)
        if np.abs(az_l).max() > 55 or np.abs(el_l).max() > 11.5:
            continue

        # 背景离群点：板后 0.5~1.5 m 的一面更大"墙"
        n_out = int(len(pts_lid) * outlier_frac / (1 - outlier_frac))
        idx = rng.integers(0, len(board_pts), n_out)
        back = ((board_pts[idx] * 1.8) @ R_bc.T + t_bc
                + d * rng.uniform(0.5, 1.5, (n_out, 1)))
        out_lid = (back - t_gt) @ R_gt
        pts_all = np.vstack([pts_lid, out_lid])

        obs.append(BoardObs(R_bc=R_pnp, t_bc=tvec_pnp.ravel(), lid_pts=pts_all,
                            name=f"pose{len(obs):02d}"))
        used.append({"az": az, "el": el, "dist": dist, "yaw": yaw, "pitch": pitch,
                     "n_board": len(pts_lid), "n_total": len(pts_all)})

    if len(obs) < n_poses:
        raise RuntimeError(f"只生成出 {len(obs)}/{n_poses} 个合法位姿，放宽视场或板尺寸")

    meta = {"K": K, "T_gt": T_gt, "poses": used, "range_sigma": range_sigma,
            "pix_sigma": pix_sigma, "board": f"{BOARD_COLS}x{BOARD_ROWS}x{int(SQUARE_M*1000)}mm"}
    return obs, K, meta


# Livox 系(x前,y左,z上) -> 相机轴系(x右,y下,z前) 的固有旋转。
# 注意：真实外参的旋转部分**不是接近单位阵**，而是含这个约 90° 的分量，
# 这是坐标约定差异，不是安装误差。
R_AXIS_LIDAR_TO_CAMERA_AXES = np.array([
    [0.0, -1.0, 0.0],   # cam x = -lidar y
    [0.0, 0.0, -1.0],   # cam y = -lidar z
    [1.0, 0.0, 0.0],    # cam z = +lidar x
])


def gt_transform(rotvec_deg=(2.0, -1.5, 1.0), t_m=(0.12, -0.04, 0.06)) -> np.ndarray:
    """构造一个物理上成立的真值：轴系旋转 + 小安装偏差 + 10~20 cm 平移。"""
    T = np.eye(4)
    T[:3, :3] = (Rotation.from_rotvec(np.radians(rotvec_deg)).as_matrix()
                 @ R_AXIS_LIDAR_TO_CAMERA_AXES)
    T[:3, 3] = np.asarray(t_m, dtype=float)
    return T
