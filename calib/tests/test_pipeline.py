"""端到端自测：合成"会话目录"(image.png + cloud.pcd) -> extract_board 全流程 -> 比对真值。

这一层验证的是真实数据路径：PCD 读写、会话布局、相机检测、多边形圈点、迭代收敛。
故意把初值扰动成 8°/15 cm 级别，模拟"卷尺量出来"的粗外参。

    python -m calib test-pipeline
"""
from __future__ import annotations

import os
import shutil
import sys

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from ..common import pcd
from ..extrinsic import synth
from ..extrinsic.extract import extract_from_prepared, load_intrinsics, prepare_session
from ..common.geometry import T_delta_stats, apply_T, inv_T
from ..camera.intrinsics import save as save_intrinsics
from ..extrinsic.solve import solve

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "data", "sessions_synth")
COLS, ROWS, SQ = 9, 7, 0.10
W, H = 1920, 1080


def make_board_image() -> np.ndarray:
    img = np.full((ROWS * 100, COLS * 100), 255, np.uint8)
    for r in range(ROWS):
        for c in range(COLS):
            if (r + c) % 2 == 0:
                img[r * 100:(r + 1) * 100, c * 100:(c + 1) * 100] = 0
    return img


def render_board_image(K, R_bc, t_bc) -> np.ndarray:
    """把棋盘按给定位姿渲染到 1080p 画布（背景灰）。"""
    half_w, half_h = COLS * SQ / 2, ROWS * SQ / 2
    board_m = np.array([[-half_w, -half_h, 0], [half_w, -half_h, 0],
                        [half_w, half_h, 0], [-half_w, half_h, 0]], np.float32)
    board_px = np.array([[0, 0], [COLS * 100, 0],
                         [COLS * 100, ROWS * 100], [0, ROWS * 100]], np.float32)
    rvec, _ = cv2.Rodrigues(R_bc)
    pts, _ = cv2.projectPoints(board_m.reshape(-1, 1, 3), rvec, t_bc, K, None)
    Hm = cv2.getPerspectiveTransform(board_px, pts.reshape(-1, 2).astype(np.float32))
    canvas = cv2.warpPerspective(make_board_image(), Hm, (W, H),
                                 borderValue=(110, 110, 110))
    return cv2.GaussianBlur(canvas, (3, 3), 0.8)


def build_sessions(T_gt: np.ndarray, K: np.ndarray, n: int = 10, seed: int = 7) -> list[str]:
    rng = np.random.default_rng(seed)
    if os.path.isdir(OUT):
        shutil.rmtree(OUT)
    os.makedirs(OUT, exist_ok=True)
    dirs = []
    tries = 0
    while len(dirs) < n and tries < 3000:
        tries += 1
        az, el = rng.uniform(-15, 15), rng.uniform(-3, 3)
        dist = rng.uniform(3.5, 6.5)
        d = np.array([np.sin(np.radians(az)) * np.cos(np.radians(el)),
                      -np.sin(np.radians(el)),
                      np.cos(np.radians(az)) * np.cos(np.radians(el))])
        z_b = -d / np.linalg.norm(d)
        up = np.array([0.0, -1.0, 0.0])
        x_b = np.cross(up, z_b); x_b /= np.linalg.norm(x_b)
        y_b = np.cross(z_b, x_b)
        # 每三个位姿里有一个把板转 90°，验证提取链路对横竖朝向都成立
        z_rot = 90.0 if len(dirs) % 3 == 1 else 0.0
        R_bc = (np.column_stack([x_b, y_b, z_b])
                @ Rotation.from_euler("xy", [rng.uniform(-25, 25), rng.uniform(-20, 20)],
                                      degrees=True).as_matrix()
                @ Rotation.from_euler("z", z_rot, degrees=True).as_matrix())
        t_bc = d * dist

        img = render_board_image(K, R_bc, t_bc)

        # 板面点 + 背景
        nu, nv = 32, 26
        u = rng.uniform(-0.5, 0.5, nu * nv)
        v = rng.uniform(-0.4, 0.4, nu * nv)
        bp = np.stack([u, v, np.zeros(u.size)], axis=-1)
        pc = bp @ R_bc.T + t_bc
        pl = apply_T(inv_T(T_gt), pc)
        pl += pl / np.linalg.norm(pl, axis=1, keepdims=True) * rng.normal(0, 0.015, (len(pl), 1))

        nb = len(pl) // 2
        back = ((bp[rng.integers(0, len(bp), nb)] * 2.0) @ R_bc.T + t_bc
                + d * rng.uniform(0.6, 1.6, (nb, 1)))
        pl = np.vstack([pl, apply_T(inv_T(T_gt), back)])

        az_l, el_l = synth.lidar_spherical(pl[:len(bp)])
        if np.abs(az_l).max() > 55 or np.abs(el_l).max() > 11.5:
            continue

        d_i = os.path.join(OUT, f"pose_{len(dirs):02d}")
        os.makedirs(d_i, exist_ok=True)
        cv2.imwrite(os.path.join(d_i, "image.png"), img)
        pcd.write_pcd(
            os.path.join(d_i, "cloud.pcd"),
            {"x": pl[:, 0].astype(np.float32), "y": pl[:, 1].astype(np.float32),
             "z": pl[:, 2].astype(np.float32),
             "intensity": np.full(len(pl), 100, np.float32),
             "tag": np.zeros(len(pl), np.uint16),
             "t": np.arange(len(pl)) * 1e-4},
            sizes={"x": 4, "y": 4, "z": 4, "intensity": 4, "tag": 2, "t": 8},
            types={"x": "F", "y": "F", "z": "F", "intensity": "F", "tag": "U", "t": "F"},
        )
        dirs.append(d_i)
    if len(dirs) < n:
        raise RuntimeError(f"只生成 {len(dirs)}/{n} 个会话")
    return dirs


def main() -> int:
    K = synth.make_K()
    T_gt = synth.gt_transform()

    # 写到自测自己的目录，别污染 data/result（否则会留下假的 intrinsics.yaml 误导下游）
    intr_path = os.path.join(OUT, "intrinsics.yaml")
    save_intrinsics({"K": K, "D": np.zeros(5), "rms_px": 0.0, "image_size": (W, H),
                     "hfov_deg": 0.0, "vfov_deg": 0.0}, intr_path)
    K_l, D_l = load_intrinsics(intr_path)

    print("生成合成会话...")
    dirs = build_sessions(T_gt, K, n=10)
    print(f"  共 {len(dirs)} 个位姿目录: {os.path.relpath(OUT)}")

    # 粗初值：绕随机轴偏 8°，平移偏 15 cm 量级（相当于卷尺量的结果）
    rng = np.random.default_rng(3)
    axis = rng.normal(0, 1, 3)
    axis /= np.linalg.norm(axis)
    R_pert = Rotation.from_rotvec(axis * np.radians(8.0)).as_matrix()
    T0 = T_gt.copy()
    T0[:3, :3] = R_pert @ T_gt[:3, :3]
    T0[:3, 3] = T_gt[:3, 3] + np.array([0.15, -0.10, 0.12])
    print(f"粗初值偏差: {T_delta_stats(T_gt, T0)[0]:.2f}° / {T_delta_stats(T_gt, T0)[1]:.2f} cm")

    prepared = []
    for d in dirs:
        try:
            prepared.append(prepare_session(d, K_l, D_l, COLS, ROWS, SQ))
        except SystemExit as e:
            print(f"  跳过 {os.path.basename(d)}: {e}")

    T = T0
    for rnd in range(3):
        obs = []
        for prep in prepared:
            try:
                obs.append(extract_from_prepared(prep, T, K_l, D_l))
            except SystemExit as e:
                print(f"  跳过 {prep.name}: {e}")
        res = solve(obs)
        T = res["T"]
        rot, trans = T_delta_stats(T_gt, T)
        print(f"[第 {rnd+1} 轮] 位姿 {len(obs)}  RMS {res['rms_m']*100:5.2f} cm  "
              f"误差 {rot:.3f}° / {trans:5.2f} cm")

    rot, trans = T_delta_stats(T_gt, T)
    ok = rot < 0.60 and trans < 5.0
    print()
    print("== 端到端结果 ==")
    print(f"旋转误差 {rot:.3f}°   平移误差 {trans:.2f} cm")
    print("通过" if ok else "❌ 不通过（判据 0.60° / 5.0 cm）")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
