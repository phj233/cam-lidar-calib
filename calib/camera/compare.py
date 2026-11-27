"""生成"畸变矫正前后"对比图。

两条路径
--------
A. 有实测内参（正常流程）：把真实图像当作相机输出，用实测 K/D 矫正。

    python -m calib compare --src data/frames/scene.jpg --out data/result/cmp.png

B. 暂无实测内参（当前阶段）：**先按假定畸变模型合成一张"畸变图"，再矫正回来看是否复原**。
   这样"矫正前"确实弯、"矫正后"确实直，对比才有意义；反过来把矫正应用到本来没畸变的
   图上，只会凭空把图像弄弯。

    python -m calib compare --src data/frames/scene.jpg --out data/result/cmp.png \
        --simulate -0.18,0.05,0,0,0

   图上会打 SIMULATED 标记，并给出"矫正后与原始图"的平均绝对差作为保真度指标。
"""
from __future__ import annotations

import argparse
import os
import sys

import cv2
import numpy as np

from .rectify import build_maps, default_param_path, fov_of, is_identity_distortion, load_intrinsics

GAP = 10
HEADER = 76
FOOTER = 34


def put(img: np.ndarray, text: str, org: tuple[int, int], scale: float = 0.5,
        color: tuple[int, int, int] = (255, 255, 255), thick: int = 1) -> None:
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, color, thick, cv2.LINE_AA)


def draw_grid(img: np.ndarray, n: int = 8, color: tuple[int, int, int] = (0, 210, 255),
              alpha: float = 0.6) -> np.ndarray:
    """叠等距直线网格。网格先画在"无畸变"的图上，之后随图像一起被畸变/矫正。"""
    overlay = img.copy()
    h, w = img.shape[:2]
    for i in range(1, n):
        x = int(round(w * i / n))
        cv2.line(overlay, (x, 0), (x, h - 1), color, 1, cv2.LINE_AA)
        y = int(round(h * i / n))
        cv2.line(overlay, (0, y), (w - 1, y), color, 1, cv2.LINE_AA)
    return cv2.addWeighted(overlay, alpha, img, 1 - alpha, 0)


def synthesize_distortion(img: np.ndarray, K: np.ndarray, D: np.ndarray) -> np.ndarray:
    """按 OpenCV 畸变模型，从"无畸变"图像合成"相机实际会拍到"的畸变图。

    对每个畸变像素 p_d，用 undistortPoints 求出它来自哪个理想像素 p_u，
    再取该处的内容 —— 这正是相机成像的逆过程。
    """
    h, w = img.shape[:2]
    gx, gy = np.meshgrid(np.arange(w, dtype=np.float32), np.arange(h, dtype=np.float32))
    grid = np.stack([gx.ravel(), gy.ravel()], 1).reshape(-1, 1, 2)
    src = cv2.undistortPoints(grid, K, D, P=K).reshape(-1, 2)
    return cv2.remap(img, src[:, 0].reshape(h, w), src[:, 1].reshape(h, w),
                     interpolation=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)


def panel(img: np.ndarray, w: int) -> np.ndarray:
    h = int(round(img.shape[0] * w / img.shape[1]))
    return cv2.resize(img, (w, h), interpolation=cv2.INTER_AREA)


def main() -> int:
    ap = argparse.ArgumentParser(description="畸变矫正前后对比图")
    ap.add_argument("--src", required=True, help="原图路径")
    ap.add_argument("--out", required=True, help="输出 PNG")
    ap.add_argument("--intrinsics", default=None,
                    help="intrinsics.yaml 或 extrinsic.yaml（默认优先 data/result/extrinsic.yaml）")
    ap.add_argument("--simulate", default=None,
                    help="假定畸变系数 k1,k2,p1,p2,k3：先合成畸变图再矫正（无实测内参时用）")
    ap.add_argument("--keep-k", action="store_true", help="矫正时保持 K 不变")
    ap.add_argument("--grid", action="store_true", default=True, help="叠加参考网格（默认开）")
    ap.add_argument("--no-grid", dest="grid", action="store_false")
    ap.add_argument("--diff", action="store_true", help="额外加一栏差异热力图")
    ap.add_argument("--width", type=int, default=760, help="每栏宽度（像素）")
    args = ap.parse_args()

    U = cv2.imread(args.src, cv2.IMREAD_COLOR)
    if U is None:
        raise SystemExit(f"读不出图像: {args.src}")
    H, W = U.shape[:2]

    intr_path = args.intrinsics or default_param_path()
    simulated = args.simulate is not None
    if intr_path and os.path.exists(intr_path):
        K, D_meas, _, _, _ = load_intrinsics(intr_path)
        if K[0, 0] <= 0:
            K = np.array([[0.62 * W, 0, (W - 1) / 2], [0, 0.62 * W, (H - 1) / 2], [0, 0, 1]])
    else:
        K = np.array([[0.62 * W, 0, (W - 1) / 2], [0, 0.62 * W, (H - 1) / 2], [0, 0, 1]])
        D_meas = np.zeros(5)

    if simulated:
        D = np.array([float(v) for v in args.simulate.split(",")], dtype=float)
        D = np.pad(D, (0, max(0, 5 - D.size)))[:5]
    else:
        D = D_meas
        if is_identity_distortion(D):
            raise SystemExit(
                f"{intr_path} 的畸变系数全是 0，矫正前后不会有任何区别。\n"
                "  先跑 python -m calib intrinsics 标出真实内参；\n"
                "  或用 --simulate -0.18,0.05,0,0,0 先看效果（会合成畸变图再矫正）。")

    # 参考网格画在"无畸变"的源图上，随图像一起经历畸变与矫正
    base = draw_grid(U) if args.grid else U

    if simulated:
        before = synthesize_distortion(base, K, D)      # 合成出来的"相机实拍"畸变图
    else:
        before = base                                    # 真实图就是相机输出

    Knew, roi, mapx, mapy = build_maps(K, D, (W, H), alpha=0.0, keep_k=args.keep_k)
    after = cv2.remap(before, mapx, mapy, interpolation=cv2.INTER_LINEAR,
                      borderMode=cv2.BORDER_CONSTANT, borderValue=(0, 0, 0))

    panels = [(panel(before, args.width), "BEFORE  (distorted)", (235, 235, 235)),
              (panel(after, args.width), "AFTER  (rectified)", (0, 255, 130))]
    if args.diff:
        d = cv2.absdiff(cv2.cvtColor(before, cv2.COLOR_BGR2GRAY),
                        cv2.cvtColor(after, cv2.COLOR_BGR2GRAY))
        dm = cv2.applyColorMap(np.clip(d.astype(np.float32) * 3, 0, 255).astype(np.uint8),
                               cv2.COLORMAP_INFERNO)
        panels.append((panel(dm, args.width), "DIFF (x3)", (255, 190, 120)))

    pw = args.width
    ph = panels[0][0].shape[0]
    total_w = pw * len(panels) + GAP * (len(panels) + 1)
    canvas = np.full((HEADER + ph + FOOTER, total_w, 3), 22, np.uint8)

    x = GAP
    for p, label, color in panels:
        canvas[HEADER:HEADER + ph, x:x + pw] = p
        put(canvas, label, (x + 4, HEADER - 8), 0.62, color, 2)
        x += pw + GAP

    grid_desc = "grid = 8x8 reference lines" if args.grid else "grid = off"
    put(canvas, f"{os.path.basename(args.src)}   {W}x{H}   {grid_desc}",
        (GAP, 22), 0.52, (250, 250, 250))
    tag = ("SIMULATED distortion (NOT a calibration result)" if simulated
           else "measured intrinsics")
    put(canvas, tag, (GAP, 44), 0.52, (0, 170, 255) if simulated else (0, 220, 130))

    hf0, vf0 = fov_of(K, (W, H))
    hf1, vf1 = fov_of(Knew, (W, H))
    foot = (f"D=[{', '.join(f'{float(v):+.4f}' for v in D)}]   "
            f"HFOV {hf0:.1f}->{hf1:.1f}deg   VFOV {vf0:.1f}->{vf1:.1f}deg   "
            f"K_new fx={Knew[0,0]:.1f}")
    put(canvas, foot, (GAP, HEADER + ph + 22), 0.45, (195, 195, 195))

    os.makedirs(os.path.dirname(os.path.abspath(args.out)) or ".", exist_ok=True)
    cv2.imwrite(args.out, canvas)

    # 保真度：模拟模式下，矫正结果应当接近原始（无畸变）图
    print(f"已生成: {args.out}  ({canvas.shape[1]}x{canvas.shape[0]})")
    print(f"  D = {np.round(D, 5)}  {'（假定值）' if simulated else '（实测）'}")
    print(f"  视野 水平 {hf0:.1f}° -> {hf1:.1f}°   垂直 {vf0:.1f}° -> {vf1:.1f}°")
    if simulated:
        # 保真度要用 --keep-k 的映射来量：alpha=0 会换一个新内参、视野也变了，
        # 逐像素对比原图没有意义。
        _, _, kx, ky = build_maps(K, D, (W, H), alpha=0.0, keep_k=True)
        same_view = cv2.remap(before, kx, ky, interpolation=cv2.INTER_LINEAR,
                              borderMode=cv2.BORDER_CONSTANT, borderValue=(0, 0, 0))
        m = (slice(H // 5, 4 * H // 5), slice(W // 5, 4 * W // 5))
        mae = float(np.mean(np.abs(same_view[m].astype(int) - U[m].astype(int))))
        print(f"  保真度：矫正结果(keep-k 同一视野) vs 原图 中心区平均绝对差 "
              f"{mae:.2f} 灰度级 —— 越小说明复原越好")
    return 0


if __name__ == "__main__":
    sys.exit(main())
