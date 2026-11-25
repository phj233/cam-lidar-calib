"""内参流水线自测：合成棋盘图 -> 跑 intrinsics.calibrate -> 和已知 K 比对。

    python -m calib test-intrinsics
"""
from __future__ import annotations

import os
import sys
import tempfile

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from ..camera.intrinsics import calibrate

COLS, ROWS, SQ = 9, 7, 0.10
W, H = 1920, 1080


def make_board_image() -> np.ndarray:
    img = np.full((ROWS * 100, COLS * 100), 255, np.uint8)
    for r in range(ROWS):
        for c in range(COLS):
            if (r + c) % 2 == 0:
                img[r * 100:(r + 1) * 100, c * 100:(c + 1) * 100] = 0
    return img


def render(K: np.ndarray, n: int, seed: int, out_dir: str) -> list[str]:
    rng = np.random.default_rng(seed)
    board = make_board_image()
    half_w, half_h = COLS * SQ / 2, ROWS * SQ / 2
    board_m = np.array([[-half_w, -half_h], [half_w, -half_h],
                        [half_w, half_h], [-half_w, half_h]], np.float32)
    board_px = np.array([[0, 0], [COLS * 100, 0],
                         [COLS * 100, ROWS * 100], [0, ROWS * 100]], np.float32)
    paths = []
    tries = 0
    while len(paths) < n and tries < 2000:
        tries += 1
        az, el = rng.uniform(-18, 18), rng.uniform(-12, 12)
        dist = rng.uniform(2.0, 5.0)
        d = np.array([np.sin(np.radians(az)) * np.cos(np.radians(el)),
                      -np.sin(np.radians(el)),
                      np.cos(np.radians(az)) * np.cos(np.radians(el))])
        z_b = -d / np.linalg.norm(d)
        up = np.array([0.0, -1.0, 0.0])
        x_b = np.cross(up, z_b); x_b /= np.linalg.norm(x_b)
        y_b = np.cross(z_b, x_b)
        # 一半的图故意把板转 90°：内角点从 9x7 变成 7x9，用来验证双向识别
        z_rot = 90.0 if len(paths) % 2 else 0.0
        R = (np.column_stack([x_b, y_b, z_b])
             @ Rotation.from_euler("xy", [rng.uniform(-30, 30), rng.uniform(-30, 30)],
                                   degrees=True).as_matrix()
             @ Rotation.from_euler("z", z_rot, degrees=True).as_matrix())
        t = d * dist
        rvec, _ = cv2.Rodrigues(R)
        board_m3 = np.hstack([board_m, np.zeros((4, 1), np.float32)]).reshape(-1, 1, 3)
        img_pts, _ = cv2.projectPoints(board_m3, rvec, t, K, None)
        img_pts = img_pts.reshape(-1, 2).astype(np.float32)
        if (img_pts.min(0) < 40).any() or (img_pts[:, 0].max() > W - 40) \
           or (img_pts[:, 1].max() > H - 40):
            continue
        Hm = cv2.getPerspectiveTransform(board_px, img_pts)
        canvas = cv2.warpPerspective(board, Hm, (W, H), flags=cv2.INTER_LINEAR,
                                     borderValue=(127, 127, 127))
        canvas = cv2.GaussianBlur(canvas, (3, 3), 0.8)
        canvas = np.clip(canvas.astype(np.int16) +
                         rng.normal(0, 2.0, canvas.shape), 0, 255).astype(np.uint8)
        p = os.path.join(out_dir, f"board_{len(paths):03d}.png")
        cv2.imwrite(p, canvas)
        paths.append(p)
    return paths


def main() -> int:
    fx_true = 2069.0
    K_true = np.array([[fx_true, 0, (W - 1) / 2], [0, fx_true, (H - 1) / 2], [0, 0, 1]])
    with tempfile.TemporaryDirectory() as td:
        for n in (12, 25):
            paths = render(K_true, n, seed=n, out_dir=td)
            print(f"\n===== {len(paths)} 张合成图 =====")
            res = calibrate(paths, COLS, ROWS, SQ)
            fx = res["K"][0, 0]
            print(f"fx 真值 {fx_true:.1f} → 估计 {fx:.1f}  (误差 {abs(fx-fx_true)/fx_true*100:.3f}%)")
            print(f"RMS {res['rms_px']:.3f} px")
            ok = abs(fx - fx_true) / fx_true < 0.01 and res["rms_px"] < 0.6
            print("通过" if ok else "❌ 不通过")
            if not ok:
                return 1
    print("\n内参流水线自测通过")
    return 0


if __name__ == "__main__":
    sys.exit(main())
