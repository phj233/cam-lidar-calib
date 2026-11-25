"""标定用几何工具：平面拟合、Kabsch、坐标系变换、误差度量。

坐标约定
--------
相机（OpenCV）: x 右, y 下, z 沿光轴向前
雷达（Livox） : x 前, y 左, z 上
外参 T_l2c    : p_cam = R @ p_lid + t
"""
from __future__ import annotations

import numpy as np

# ---------------------------------------------------------------- 基础


def make_T(R: np.ndarray, t: np.ndarray) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = np.asarray(t, dtype=float).reshape(3)
    return T


def inv_T(T: np.ndarray) -> np.ndarray:
    R, t = T[:3, :3], T[:3, 3]
    return make_T(R.T, -R.T @ t)


def apply_T(T: np.ndarray, P: np.ndarray) -> np.ndarray:
    return P @ T[:3, :3].T + T[:3, 3]


def rotation_angle_deg(R: np.ndarray) -> float:
    """两个旋转之差的角度（度）。"""
    from scipy.spatial.transform import Rotation
    return float(np.degrees(np.linalg.norm(Rotation.from_matrix(R).as_rotvec())))


def T_delta_stats(T_a: np.ndarray, T_b: np.ndarray) -> tuple[float, float]:
    """返回 (旋转差 deg, 平移差 cm)。"""
    R_d = T_b[:3, :3] @ T_a[:3, :3].T
    return rotation_angle_deg(R_d), float(np.linalg.norm(T_b[:3, 3] - T_a[:3, 3]) * 100.0)


# ---------------------------------------------------------------- 平面


def plane_from_points(P: np.ndarray, thresh: float = 0.02, iters: int = 500,
                      seed: int = 0) -> tuple[np.ndarray, float, np.ndarray]:
    """RANSAC 平面拟合。

    返回 (法向 n(单位, 朝向点云质心一侧), 偏移 d, 内点掩码)，满足 n·p + d ≈ 0。
    """
    P = np.asarray(P, dtype=float)
    if len(P) < 3:
        raise ValueError(f"平面拟合至少需要 3 个点，收到 {len(P)}")
    rng = np.random.default_rng(seed)
    best_mask, best_count = None, -1
    for _ in range(iters):
        idx = rng.choice(len(P), 3, replace=False)
        p0, p1, p2 = P[idx]
        n = np.cross(p1 - p0, p2 - p0)
        norm = np.linalg.norm(n)
        if norm < 1e-9:
            continue
        n = n / norm
        d = -n @ p0
        mask = np.abs(P @ n + d) < thresh
        count = int(mask.sum())
        if count > best_count:
            best_mask, best_count = mask, count
    if best_mask is None or best_count < 3:
        raise ValueError("RANSAC 未找到有效平面，请增大 thresh 或检查点云")

    # 用内点做最小二乘精修（SVD）
    Q = P[best_mask]
    centroid = Q.mean(axis=0)
    _, _, vt = np.linalg.svd(Q - centroid, full_matrices=False)
    n = vt[2]
    n /= np.linalg.norm(n)
    n *= 1.0 if n @ centroid > 0 else -1.0   # 法向朝向质心（即远离传感器原点）
    d = -n @ centroid
    mask = np.abs(P @ n + d) < thresh
    return n, float(d), mask


def camera_plane_from_board(R_bc: np.ndarray, t_bc: np.ndarray
                            ) -> tuple[np.ndarray, float, np.ndarray]:
    """由 solvePnP 得到的板位姿（板系 -> 相机系）给出相机系下的板平面。

    板平面是板系 z=0，所以法向 = R_bc 第三列，板心 = t_bc（板系原点在板心）。
    返回 (n, d, 板心)，满足 n·p + d = 0。
    """
    n = R_bc[:, 2].astype(float)
    n = n / np.linalg.norm(n)
    centroid = np.asarray(t_bc, dtype=float).reshape(3)
    if n @ centroid < 0:      # 统一成"朝向板心"一侧
        n = -n
    d = -n @ centroid
    return n, float(d), centroid


# ---------------------------------------------------------------- 旋转平均


def kabsch_rotation(src: np.ndarray, dst: np.ndarray) -> np.ndarray:
    """求 R 使 R @ src_i ≈ dst_i（最小二乘，纯旋转）。

    用法：src = 雷达系平面法向集合，dst = 相机系平面法向集合。
    """
    src = np.asarray(src, dtype=float)
    dst = np.asarray(dst, dtype=float)
    H = src.T @ dst                      # Σ src_i dst_iᵀ
    U, _, Vt = np.linalg.svd(H)
    D = np.diag([1.0, 1.0, np.sign(np.linalg.det(Vt.T @ U.T))])
    return Vt.T @ D @ U.T


def solve_translation_from_planes(normals_cam: np.ndarray, offsets_cam: np.ndarray,
                                  normals_lid: np.ndarray, offsets_lid: np.ndarray,
                                  R: np.ndarray) -> np.ndarray:
    """由平面约束解平移：n_i·t = ρ_i' ，其中 ρ_i = -d_lid。

    推导：平面写作 m·p + d_lid = 0，即 m·p = -d_lid ≡ ρ。
    若 n_i = R m_i，则残差 n·(R p + t) + d_cam = ρ + n·t + d_cam = 0
    ⇒ n·t = -(ρ + d_cam) = d_lid - d_cam。
    """
    A = np.asarray(normals_cam, dtype=float)          # (N,3)
    b = np.asarray(offsets_lid, dtype=float) - np.asarray(offsets_cam, dtype=float)
    t, *_ = np.linalg.lstsq(A, b, rcond=None)
    return t


def plane_normal_rank(normals: np.ndarray) -> float:
    """法向集合的秩，用于判断可观测性（<3 说明绕某轴不可观）。"""
    n = np.asarray(normals, dtype=float)
    s = np.linalg.svd(n, compute_uv=False)
    s = s / s[0] if s[0] > 0 else s
    return float(np.sum(s > 0.1))
