"""从真实数据里提取标定板观测（相机角点 + 雷达板面点）。

思路：**用相机侧检测结果去"圈"雷达点**，而不是反过来。
相机能精确给出板在图像中的四边形 → 反投影成相机系视锥 + 板平面 →
用当前外参把点云变到相机系，落在四边形内且深度合理的点才算候选 →
回到雷达系做 RANSAC 平面 → 得到 BoardObs。

因为依赖当前外参，所以做 2~3 轮迭代：粗外参 -> 提取 -> 求解 -> 再提取。

    python -m calib extract --sessions data/sessions
    python -m calib extract --sessions data/sessions --iter 3
"""
from __future__ import annotations

import argparse
from dataclasses import dataclass
import glob
import os

import cv2
import numpy as np
import yaml

from ..common import pcd
from ..common.config import ROOT, assert_board_ready, get_settings
from ..common.geometry import apply_T, make_T
from ..camera.intrinsics import board_object_points, canonicalize, detect_corners
from .solve import BoardObs
from .synth import R_AXIS_LIDAR_TO_CAMERA_AXES


def load_intrinsics(path: str) -> tuple[np.ndarray, np.ndarray]:
    """读内参文件。用 YAML 解析而不是逐行手拆——手拆遇到跨行数组会崩。"""
    if not os.path.exists(path):
        raise SystemExit(f"找不到内参 {path}，先跑 python -m calib intrinsics")
    with open(path, encoding="utf-8") as f:
        d = yaml.safe_load(f)
    if not isinstance(d, dict) or "K" not in d or "D" not in d:
        raise SystemExit(f"{path} 里缺 K 或 D")
    K = np.array(d["K"], dtype=float).reshape(3, 3)
    D = np.array(d["D"], dtype=float).ravel()
    return K, D


def session_image(session: str) -> str:
    """找位姿目录里的图像。优先 image.png / image.jpg，其次任意 image*.png|jpg。

    放宽是因为 grab.py snap 默认写成 `image000.jpg`，不该逼着用户改名。
    """
    for name in ("image.png", "image.jpg"):
        p = os.path.join(session, name)
        if os.path.exists(p):
            return p
    for pat in ("image*.png", "image*.jpg"):
        hits = sorted(glob.glob(os.path.join(session, pat)))
        if hits:
            return hits[0]
    raise SystemExit(f"{session} 下没有 image*.png / image*.jpg")


def load_session(session: str) -> tuple[np.ndarray, dict]:
    im_path = session_image(session)
    img = cv2.imread(im_path, cv2.IMREAD_GRAYSCALE)
    if img is None:
        raise SystemExit(f"读不出图像: {im_path}")
    cloud = pcd.read_pcd(os.path.join(session, "cloud.pcd"))
    return img, cloud


def _relaxed_hull(corners: np.ndarray, scale: float = 1.30) -> np.ndarray:
    """把板四边形按质心放大一圈，容忍粗外参带来的投影偏移。

    注意 convexHull 只接受 CV_32F/CV_32S，传入 float64 会直接抛断言失败。
    """
    pts = np.asarray(corners, dtype=np.float32).reshape(-1, 1, 2)
    hull = cv2.convexHull(pts).reshape(-1, 2).astype(np.float64)
    c = hull.mean(axis=0)
    return (c + (hull - c) * scale).astype(np.float32)


def _points_in_convex_polygon(pts: np.ndarray, hull: np.ndarray, eps: float = 1e-6) -> np.ndarray:
    """向量化判断 2D 点是否位于凸多边形内（含边界），兼容顺/逆时针顶点序。"""
    n = len(pts)
    if n == 0 or len(hull) < 3:
        return np.zeros(n, dtype=bool)
    p = np.asarray(pts, dtype=np.float64)
    h = np.asarray(hull, dtype=np.float64).reshape(-1, 2)
    edges = np.roll(h, -1, axis=0) - h
    # (N, M) 叉积: (p - h_i) x edge_i
    dx = p[:, None, 0] - h[None, :, 0]
    dy = p[:, None, 1] - h[None, :, 1]
    cross = dx * edges[None, :, 1] - dy * edges[None, :, 0]
    return np.all(cross >= -eps, axis=1) | np.all(cross <= eps, axis=1)


def _board_pose(img: np.ndarray, K: np.ndarray, D: np.ndarray,
                cols: int, rows: int, square_m: float, max_rms_px: float = 3.0):
    """横竖两种朝向都试，用 **PnP 重投影残差** 裁决。

    外参阶段 K、D 已知，所以这个判据是决定性的（内参阶段没有 K，只能靠单应残差兜底）。
    返回 (rms_px, 规范化角点, cols_eff, rows_eff, R_bc, t_bc) 或 None。
    """
    best: tuple[float, np.ndarray, int, int, np.ndarray, np.ndarray] | None = None
    orientations = [(cols, rows)] if cols == rows else [(cols, rows), (rows, cols)]
    for c, r in orientations:
        ok, corner = detect_corners(img, (c - 1, r - 1))
        if not ok or corner is None or len(corner) != (c - 1) * (r - 1):
            continue
        canon = canonicalize(corner, c, r).astype(np.float64)
        objp = board_object_points(c, r, square_m).reshape(-1, 3).astype(np.float64)
        # 注意必须 float64：SOLVEPNP_IPPE 对 float32 会直接返回失败（不报原因）
        okp, rvec, tvec = cv2.solvePnP(objp, canon, K, D, flags=cv2.SOLVEPNP_IPPE)
        if not okp:
            continue
        proj, _ = cv2.projectPoints(objp, rvec, tvec, K, D)
        rms = float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - canon) ** 2, axis=1))))
        if best is None or rms < best[0]:
            R, _ = cv2.Rodrigues(rvec)
            best = (rms, canon, c, r, R, tvec.ravel())
            # PnP 残差已极小说明几何与朝向已锁定，不必再跑另一朝向
            if rms <= 0.5:
                break
    if best is None or best[0] > max_rms_px:
        return None
    return best


@dataclass
class PreparedSession:
    """单次位姿的预加载缓存：多轮外参迭代中图像、点云、角点与 PnP 位姿不变，只需计算一次。"""
    session: str
    name: str
    P_lid: np.ndarray
    hull: np.ndarray
    pnp_rms: float
    c_eff: int
    r_eff: int
    R_bc: np.ndarray
    t_bc: np.ndarray
    board_r: float


def prepare_session(session: str, K: np.ndarray, D: np.ndarray,
                    cols: int, rows: int, square_m: float,
                    max_pnp_rms: float = 3.0) -> PreparedSession:
    img, cloud = load_session(session)
    pose = _board_pose(img, K, D, cols, rows, square_m, max_rms_px=max_pnp_rms)
    if pose is None:
        raise SystemExit(f"{session}: 棋盘检测或 PnP 失败"
                         f"（{cols-1}x{rows-1} 与 {rows-1}x{cols-1} 都试过了）")
    pnp_rms, corners, c_eff, r_eff, R_bc, t_bc = pose
    return PreparedSession(
        session=session,
        name=os.path.basename(session),
        P_lid=pcd.xyz(cloud),
        hull=_relaxed_hull(corners),
        pnp_rms=pnp_rms,
        c_eff=c_eff,
        r_eff=r_eff,
        R_bc=R_bc,
        t_bc=t_bc,
        board_r=float(np.linalg.norm(t_bc)),
    )


def extract_from_prepared(prep: PreparedSession, T_l2c: np.ndarray, K: np.ndarray, D: np.ndarray,
                          depth_margin: float = 0.8, normal_tol_deg: float = 20.0) -> BoardObs:
    P_lid = prep.P_lid
    P_cam = apply_T(T_l2c, P_lid)

    # ---- 第一道筛：深度带，砍掉远处背景（容忍粗外参，给足余量）
    band = np.abs(np.linalg.norm(P_cam, axis=1) - prep.board_r) < depth_margin * prep.board_r
    if band.sum() < 50:
        raise SystemExit(f"{prep.session}: 深度筛选后只剩 {int(band.sum())} 点，初值偏差可能超过 ±40%")

    # ---- 第二道筛：投影落在放宽后的板四边形内（纯 NumPy 向量化半平面判定）
    sel = np.zeros(len(P_lid), bool)
    idx_band = np.where(band)[0]
    img_pts, _ = cv2.projectPoints(P_cam[idx_band].reshape(-1, 1, 3),
                                   np.zeros(3), np.zeros(3), K, D)
    img_pts = img_pts.reshape(-1, 2)
    sel[idx_band] = _points_in_convex_polygon(img_pts, prep.hull)

    if sel.sum() >= 30:
        pts = P_lid[sel]
        how = f"四边形内 {int(sel.sum())} 点"
    else:
        # ---- 降级：只用深度带 + 法向一致性校验（粗外参偏得较多时走这里）
        from ..common.geometry import camera_plane_from_board, plane_from_points
        n0, d0, inl0 = plane_from_points(P_lid[idx_band], thresh=0.03)
        n_cam, _, _ = camera_plane_from_board(prep.R_bc, prep.t_bc)
        # 关键：n0 在雷达系，n_cam 在相机系，必须先转到同一坐标系再比。
        # 之前漏了这一步，导致法向差总是 ~90°（Livox↔OpenCV 的轴系旋转），
        # 降级路径几乎必然被误判为"初值不可信"。
        n0_cam = T_l2c[:3, :3] @ n0
        ang = float(np.degrees(np.arccos(np.clip(abs(n0_cam @ n_cam), -1, 1))))
        if ang > normal_tol_deg:
            raise SystemExit(
                f"{prep.session}: 降级路径的平面法向与相机板平面差 {ang:.1f}° > {normal_tol_deg}°，"
                f"初值不可信（先把 T_init 调好，或放宽 --normal-tol）")
        pts = P_lid[idx_band][inl0]
        how = f"降级(深度带+法向 {ang:.1f}°) {len(pts)} 点"

    if len(pts) < 30:
        raise SystemExit(f"{prep.session}: 可用于拟合板面的点只有 {len(pts)} 个")
    obs = BoardObs(R_bc=prep.R_bc, t_bc=prep.t_bc, lid_pts=pts, name=prep.name)
    obs.how = f"{how} | 板 {prep.c_eff}x{prep.r_eff} 格, PnP {prep.pnp_rms:.2f}px"  # type: ignore[attr-defined]
    return obs


def extract_one(session: str, T_l2c: np.ndarray, K: np.ndarray, D: np.ndarray,
                cols: int, rows: int, square_m: float,
                depth_margin: float = 0.8, normal_tol_deg: float = 20.0,
                max_pnp_rms: float = 3.0) -> BoardObs:
    prep = prepare_session(session, K, D, cols, rows, square_m, max_pnp_rms=max_pnp_rms)
    return extract_from_prepared(prep, T_l2c, K, D,
                                 depth_margin=depth_margin, normal_tol_deg=normal_tol_deg)


def initial_T(cfg) -> np.ndarray:
    """优先用人工量的近似值；只用于第一轮"圈点"，精度要求不高（±20 cm / ±10° 都行）。"""
    p = ROOT / "data" / "result" / "T_init.npy"
    if p.exists():
        return np.load(p)
    off = np.array([cfg.lidar_off_x, cfg.lidar_off_y, cfg.lidar_off_z], dtype=float) / 100.0
    print(f"未找到 T_init.npy，用 R_axis + 卷尺偏移 {np.round(off*100, 1)} cm 作为初值")
    return make_T(R_AXIS_LIDAR_TO_CAMERA_AXES, off)


def run_extract(
    sessions_dir: str,
    intrinsics_path: str,
    out_npz: str,
    iters: int = 2,
    T0_path: str | None = None,
    max_pnp_rms: float = 3.0,
    s=None,
) -> dict:
    """运行多轮外参提取与求解，落盘 npz/npy/report 并返回结果字典。"""
    s = s or get_settings()
    assert_board_ready(s)
    K, D = load_intrinsics(intrinsics_path)
    dirs = sorted(d for d in glob.glob(os.path.join(sessions_dir, "*")) if os.path.isdir(d))
    if not dirs:
        raise SystemExit(f"{sessions_dir} 下没有位姿目录（每个目录要有 image.png + cloud.pcd）")
    print(f"位姿目录 {len(dirs)} 个")

    # 迭代前预加载点云与棋盘 PnP 位姿，后续每轮仅重算投影圈点与求解
    prepared: list[PreparedSession] = []
    for d in dirs:
        try:
            prepared.append(prepare_session(d, K, D, s.board_cols, s.board_rows, s.square_m,
                                            max_pnp_rms=max_pnp_rms))
        except SystemExit as e:
            print(f"  跳过 {os.path.basename(d)}: {e}")
    if len(prepared) < 3:
        raise SystemExit(f"仅 {len(prepared)} 个位姿通过棋盘检测与 PnP，无法求解")

    T = np.load(T0_path) if T0_path else initial_T(s)
    obs: list[BoardObs] = []
    res = None
    for rnd in range(iters):
        obs = []
        for prep in prepared:
            try:
                obs.append(extract_from_prepared(prep, T, K, D))
            except SystemExit as e:
                print(f"  跳过 {prep.name}: {e}")
        if len(obs) < 3:
            raise SystemExit(f"第 {rnd+1} 轮只提出 {len(obs)} 个有效位姿，无法求解")
        from .solve import solve
        res = solve(obs)
        T = res["T"]
        print(f"\n[第 {rnd+1} 轮] 位姿 {len(obs)}，RMS {res['rms_m']*100:.2f} cm，"
              f"旋转±{res['rot_std_deg']:.3f}° 平移±{res['trans_std_cm']:.2f} cm")

    if res is None:
        raise SystemExit("外参迭代轮数 iters 必须 >= 1")
    print()
    print(res["report"])
    os.makedirs(os.path.dirname(out_npz) or ".", exist_ok=True)
    np.savez(out_npz, T=T, K=K, D=D, rms_m=res["rms_m"], n_poses=len(obs))
    np.save(str(out_npz).replace(".npz", ".npy"), T)
    print(f"\n已保存: {out_npz}")

    report_path = os.path.splitext(out_npz)[0] + "_report.md"
    with open(report_path, "w", encoding="utf-8") as f:
        f.write("# 外参标定报告\n\n```\n" + res["report"] + "\n```\n")
    print(f"报告: {report_path}")
    return {
        "T": T,
        "K": K,
        "D": D,
        "res": res,
        "n_poses": len(obs),
        "out_npz": out_npz,
        "report_path": report_path,
    }


def main() -> int:
    ap = argparse.ArgumentParser(description="从真实数据提取标定板观测")
    ap.add_argument("--sessions", default=str(ROOT / "data" / "sessions"))
    ap.add_argument("--intrinsics", default=str(ROOT / "data" / "result" / "intrinsics.yaml"))
    ap.add_argument("--iter", type=int, default=2, help="外参迭代轮数")
    ap.add_argument("--T0", default=None, help="指定初值 npy（可选）")
    ap.add_argument("--out", default=str(ROOT / "data" / "result" / "T_l2c.npz"))
    ap.add_argument("--max-pnp-rms", type=float, default=3.0,
                    help="棋盘 PnP 重投影残差上限（px）。图像模糊/压缩重时可放宽到 4~5")
    args = ap.parse_args()

    run_extract(
        sessions_dir=args.sessions,
        intrinsics_path=args.intrinsics,
        out_npz=args.out,
        iters=args.iter,
        T0_path=args.T0,
        max_pnp_rms=args.max_pnp_rms,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
