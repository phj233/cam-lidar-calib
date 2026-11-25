"""LiDAR → Camera 外参求解：平面法向定旋转 + 线性定平移取初值，再做鲁棒非线性精修。

用法（真实数据）
--------------
    from calib.extrinsic.solve import BoardObs, solve
    obs = [BoardObs(...), ...]      # 每个摆板位姿一个
    res = solve(obs)
    print(res["report"])
    np.save("data/result/T_l2c.npy", res["T"])
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from ..common.geometry import (camera_plane_from_board, kabsch_rotation, make_T,
                      plane_from_points, plane_normal_rank,
                      solve_translation_from_planes, T_delta_stats)


@dataclass
class BoardObs:
    """一个标定板位姿的观测。"""
    R_bc: np.ndarray                 # 板系 -> 相机系 (3x3)
    t_bc: np.ndarray                 # 板心在相机系 (3,)
    lid_pts: np.ndarray              # (M,3) 雷达系下的板面内点
    name: str = ""

    # 由 __post_init__ 填充
    n_cam: np.ndarray = field(init=False, repr=False)
    d_cam: float = field(init=False, repr=False)
    c_cam: np.ndarray = field(init=False, repr=False)
    n_lid: np.ndarray = field(init=False, repr=False)
    d_lid: float = field(init=False, repr=False)
    inlier_ratio: float = field(init=False, repr=False)

    def __post_init__(self):
        self.n_cam, self.d_cam, self.c_cam = camera_plane_from_board(self.R_bc, self.t_bc)
        pts = np.asarray(self.lid_pts, dtype=float)
        n_lid, d_lid, mask = plane_from_points(pts, thresh=0.02)
        self.n_lid, self.d_lid = n_lid, d_lid
        self.inlier_ratio = float(mask.mean())
        # 只保留板面内点：真实流程里 RANSAC 之外的点属于背景，必须剔除，
        # 否则几十万点里夹着的墙面会把外参拉偏。
        self.lid_pts = pts[mask].copy()


# ------------------------------------------------------------------ 残差


def _residuals_flat(obs: list[BoardObs], T: np.ndarray) -> np.ndarray:
    R, t = T[:3, :3], T[:3, 3]
    out = []
    for o in obs:
        p_cam = o.lid_pts @ R.T + t
        out.append(p_cam @ o.n_cam + o.d_cam)
    return np.concatenate(out)


def _pose_rotvec(R_init: np.ndarray) -> np.ndarray:
    return Rotation.from_matrix(R_init).as_rotvec()


def _T_from_params(x: np.ndarray) -> np.ndarray:
    return make_T(Rotation.from_rotvec(x[:3]).as_matrix(), x[3:6])


# ------------------------------------------------------------------ 初值


def initial_guess(obs: list[BoardObs]) -> tuple[np.ndarray, dict]:
    """平面法向 Kabsch 定旋转 + 平面约束线性定平移。"""
    m_lid = np.array([o.n_lid for o in obs])
    n_cam = np.array([o.n_cam for o in obs])
    rank = plane_normal_rank(m_lid)

    # 秩 1 = 所有板法向平行，绕该法向的旋转**真正**不可观测，直接拒绝。
    # 秩 2 = 条件数差但并非奇异，允许算，但必须把不确定性如实报出来（见 uncertainty()）。
    if rank < 2:
        raise ValueError(
            f"平面法向秩只有 {rank}/3：所有标定板朝向几乎平行，绕法向的旋转不可观测。"
            "请让板有 ±20° 以上的姿态变化后重新采集。")
    warn = ""
    if rank < 3:
        warn = (f"法向秩仅 {rank}/3：位姿姿态变化不足，旋转/平移的某个方向约束偏弱。"
                "结果会用，但必须看下方的精度估计（标准差可能很大）。")
    R0 = kabsch_rotation(m_lid, n_cam)
    t0 = solve_translation_from_planes(n_cam, np.array([o.d_cam for o in obs]),
                                       m_lid, np.array([o.d_lid for o in obs]), R0)
    T0 = make_T(R0, t0)

    # 法向符号若整体取反，Kabsch 会给出错误旋转；用中位残差挑一个
    alt = make_T(kabsch_rotation(-m_lid, n_cam),
                 solve_translation_from_planes(n_cam, np.array([o.d_cam for o in obs]),
                                               -m_lid, np.array([o.d_lid for o in obs]),
                                               kabsch_rotation(-m_lid, n_cam)))
    med0 = float(np.median(np.abs(_residuals_flat(obs, T0))))
    med1 = float(np.median(np.abs(_residuals_flat(obs, alt))))
    if med1 < med0:
        T0, med0 = alt, med1
    return T0, {"normal_rank": rank, "init_median_abs_residual_m": med0, "warning": warn}


# ------------------------------------------------------------------ 精修


def refine(obs: list[BoardObs], T0: np.ndarray, f_scale: float = 0.02,
           max_nfev: int = 400) -> least_squares:
    x0 = np.concatenate([_pose_rotvec(T0[:3, :3]), T0[:3, 3]])
    sol = least_squares(
        lambda x: _residuals_flat(obs, _T_from_params(x)),
        x0, loss="huber", f_scale=f_scale, method="trf",
        max_nfev=max_nfev, xtol=1e-12, ftol=1e-12, gtol=1e-12,
    )
    return sol


def uncertainty(sol: least_squares, dof: int) -> dict:
    """近似参数标准差（鲁棒损失下为粗估）。"""
    J = sol.jac
    m, n = J.shape
    r = sol.fun
    sigma2 = float(r @ r) / max(m - n, 1)
    try:
        cov = np.linalg.inv(J.T @ J) * sigma2
        std = np.sqrt(np.clip(np.diag(cov), 0, None))
    except np.linalg.LinAlgError:
        std = np.full(n, np.nan)
    return {
        "rot_std_deg": float(np.degrees(np.linalg.norm(std[:3]))),
        "trans_std_cm": float(np.linalg.norm(std[3:6]) * 100),
    }


# ------------------------------------------------------------------ 主流程


def weakest_direction(obs: list[BoardObs]) -> dict:
    """找出法向张成空间的最弱方向，并给出该方向上的平移不确定度。

    法向秩 < 3 时，沿"法向张成平面的法线"方向平移 t 会让所有残差保持不变——
    也就是说这个方向的平移**无法从数据里定出来**，优化器会停在一个任意的值上。
    把方向和量级报出来，比只给一个总数有用。
    """
    M = np.array([o.n_cam for o in obs])          # 相机系法向
    _, s, vh = np.linalg.svd(M, full_matrices=True)
    u = vh[-1]                                    # 最弱方向（相机系）
    ratio = float(s[-1] / s[0]) if s[0] > 0 else 0.0
    return {"weak_dir_cam": [round(float(x), 4) for x in u],
            "sigma_ratio": round(ratio, 4),
            "degenerate": bool(ratio < 0.1)}


def solve(obs: list[BoardObs], f_scale: float = 0.02) -> dict:
    if len(obs) < 3:
        raise ValueError(f"至少需要 3 个位姿，当前 {len(obs)}")
    T0, init_info = initial_guess(obs)
    sol = refine(obs, T0, f_scale=f_scale)
    T = _T_from_params(sol.x)

    r = _residuals_flat(obs, T)
    per_pose = []
    i = 0
    for o in obs:
        k = len(o.lid_pts)
        seg = r[i:i + k]
        per_pose.append({"name": o.name, "n_points": k,
                         "rms_m": float(np.sqrt(np.mean(seg ** 2))),
                         "mean_m": float(np.mean(seg)),
                         "p95_abs_m": float(np.percentile(np.abs(seg), 95))})
        i += k

    stats = {
        "T": T,
        "T_init": T0,
        "init": init_info,
        "rms_m": float(np.sqrt(np.mean(r ** 2))),
        "mean_abs_m": float(np.mean(np.abs(r))),
        "p95_abs_m": float(np.percentile(np.abs(r), 95)),
        "poses": per_pose,
        "n_points": int(len(r)),
        "success": bool(sol.success),
        "nfev": int(sol.nfev),
        **uncertainty(sol, 6),
        "init_vs_final": T_delta_stats(T0, T),
        "weak": weakest_direction(obs),
    }
    stats["report"] = _format_report(stats)
    return stats


def _format_report(s: dict) -> str:
    T = s["T"]
    lines = [
        "== 外参求解结果 (LiDAR -> Camera) ==",
    ]
    if s["init"].get("warning"):
        lines += ["⚠ " + s["init"]["warning"]]
        w = s.get("weak", {})
        if w.get("degenerate"):
            d = w["weak_dir_cam"]
            lines += [f"⚠ 弱约束方向（相机系）: ({d[0]:+.2f}, {d[1]:+.2f}, {d[2]:+.2f})，"
                      f"奇异值比 {w['sigma_ratio']:.3f}"]
            lines += ["   沿该方向的平移无法由本批数据确定，结果只在该方向上'任取'了一个值。"]
            lines += ["   判定：这份结果不能用于实际投影，需要补采姿态更多样的位姿。", ""]
        else:
            lines += [""]
    lines += [
        f"位姿数 {len(s['poses'])}，点总数 {s['n_points']}，优化成功 {s['success']}（{s['nfev']} 次迭代）",
        f"初值: 法向秩 {s['init']['normal_rank']}/3，初值中位残差 {s['init']['init_median_abs_residual_m']*100:.2f} cm",
        f"精修: RMS {s['rms_m']*100:.2f} cm | 均值 {s['mean_abs_m']*100:.2f} cm | P95 {s['p95_abs_m']*100:.2f} cm",
        f"精度粗估: 旋转 ±{s['rot_std_deg']:.3f}° | 平移 ±{s['trans_std_cm']:.2f} cm",
        f"初值到精修的修正量: {s['init_vs_final'][0]:.2f}° / {s['init_vs_final'][1]:.2f} cm",
        "",
        "T_l2c =",
    ]
    for row in T:
        lines.append("  [" + "  ".join(f"{v:+.6f}" for v in row) + "]")
    t = T[:3, 3]
    lines += [
        "",
        f"平移: x={t[0]*100:+.2f} cm  y={t[1]*100:+.2f} cm  z={t[2]*100:+.2f} cm",
        "",
        "各位姿残差:",
    ]
    for p in s["poses"]:
        lines.append(f"  {p['name']:<12} points={p['n_points']:>5}  "
                     f"rms={p['rms_m']*100:5.2f} cm  p95={p['p95_abs_m']*100:5.2f} cm")
    return "\n".join(lines)
