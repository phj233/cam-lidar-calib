"""棋盘照片 -> 反算 板规格 + 格距 + 焦距/视场角。

为什么能"猜"出格距：
    焦距只有两种可能（3.6 mm ≈ 1241 px  或  6 mm ≈ 2069 px @1080p）。
    而  f = 每格像素边长 s · 距离 Z / 格距 d。
    所以对每个候选格距 d 算出的 f，只有正好落在 1241 或 2069 附近的那个 d 才是真的。
    一次拍照同时定出：板是几乘几、格距多少、镜头焦段。

用法：
    # 全自动：板规格和格距都不用告诉它
    python -m calib measure data/lens/snap_000.jpg --distance 2.0 --auto

    # 已知规格时（更快更准）
    python -m calib measure img.jpg --distance 2.0 --cols 6 --rows 8 --square-mm 40
"""
from __future__ import annotations

import argparse
import itertools

import cv2
import numpy as np

from .intrinsics import detect_board, detect_corners

# 1/2.8" 2.9µm 像元下的理论焦距（像素）
LENS_HYPOTHESES = [("3.6 mm", 1241.0, 75.4, 47.0), ("6 mm", 2069.0, 49.8, 29.2)]
SQUARE_CANDIDATES_MM = [10, 15, 20, 25, 30, 35, 40, 45, 50, 60, 65, 70, 80, 100]


def scan_patterns(img: np.ndarray, cols_range=range(5, 11), rows_range=range(4, 10),
                  verbose: bool = True) -> list[tuple[int, int, np.ndarray]]:
    """穷举候选 (cols, rows) 方格数，返回被检出的那些。"""
    found = []
    for cols, rows in itertools.product(cols_range, rows_range):
        ok, corners = detect_corners(img, (cols - 1, rows - 1))
        if ok:
            found.append((cols, rows, corners))
            if verbose:
                print(f"  检出候选: {cols}列 x {rows}行 格（内角点 {cols-1}x{rows-1}）")
    return found


def square_spacing(corners: np.ndarray, cols: int, rows: int) -> tuple[float, float]:
    """返回 (每格像素边长中位数, 离散度%)。"""
    g = corners.reshape(rows - 1, cols - 1, 2)
    dh = np.linalg.norm(np.diff(g, axis=1), axis=-1).ravel()
    dv = np.linalg.norm(np.diff(g, axis=0), axis=-1).ravel()
    allv = np.concatenate([dh, dv])
    s = float(np.median(allv))
    return s, float(np.std(allv) / s * 100)


def fov_from_focal(f: float, w: int, h: int) -> tuple[float, float]:
    return (float(np.degrees(2 * np.arctan(w / (2 * f)))),
            float(np.degrees(2 * np.arctan(h / (2 * f)))))


def solve_square_size(s: float, Z: float) -> list[dict]:
    """对每个候选格距算 f，并给出它离哪个镜头假设最近。"""
    rows = []
    for d_mm in SQUARE_CANDIDATES_MM:
        f = s * Z / (d_mm / 1000.0)
        name, fe, _, _ = min(LENS_HYPOTHESES, key=lambda h: abs(f - h[1]))
        err = abs(f - fe) / fe * 100
        rows.append({"square_mm": d_mm, "f": f, "lens": name, "err_pct": err})
    return rows


def main() -> None:
    ap = argparse.ArgumentParser(description="棋盘照片反算板规格/格距/焦距")
    ap.add_argument("image")
    ap.add_argument("--distance", type=float, required=True, help="镜头到板面距离（米）")
    ap.add_argument("--cols", type=int, default=None, help="列方向方格数（不填则自动扫）")
    ap.add_argument("--rows", type=int, default=None, help="行方向方格数（不填则自动扫）")
    ap.add_argument("--square-mm", type=float, default=None, help="格距 mm（不填则反推）")
    ap.add_argument("--auto", action="store_true", help="自动扫描板规格（等价于不填 cols/rows）")
    args = ap.parse_args()

    img = cv2.imread(args.image, cv2.IMREAD_GRAYSCALE)
    if img is None:
        raise SystemExit(f"读不出图像: {args.image}")
    H, W = img.shape[:2]
    print(f"图像 {W}x{H}   距离 {args.distance:.3f} m")

    # --- 1. 定板规格
    if args.cols and args.rows:
        ok, corners, c_eff, r_eff = detect_board(img, args.cols, args.rows)
        if not ok:
            raise SystemExit(f"没检出 {args.cols-1}x{args.rows-1} 或其转置的角点。"
                             f"去掉 --cols/--rows 用 --auto 让它自己扫。")
        cols, rows = c_eff, r_eff
        if (c_eff, r_eff) != (args.cols, args.rows):
            print(f"注意: 该图是横竖对调的朝向，按 {c_eff} 列 x {r_eff} 行 处理")
    else:
        print("自动扫描板规格 ...")
        found = scan_patterns(img)
        if not found:
            raise SystemExit("一个规格都没检出。检查：板是否完整入画、是否对焦、"
                             "光照是否过曝/过暗")
        if len(found) > 1:
            print(f"  ⚠ 检出 {len(found)} 个候选，取角点最多的那个")
            found.sort(key=lambda t: -(t[0] * t[1]))
        cols, rows, corners = found[0]
        print(f"→ 判定板规格: {cols} 列 x {rows} 行 格（内角点 {cols-1}x{rows-1}）")
        if any((c, r) == (rows, cols) for c, r, _ in found[:2]) or len(found) > 1:
            print(f"   若 {rows}列 x {cols}行 也被检出，那是同一块板转了 90°，两种朝向等价")

    # --- 2. 每格像素边长
    s, spread = square_spacing(corners, cols, rows)
    print(f"\n每格像素边长 中位数 {s:.2f} px（离散度 {spread:.1f}%）")
    if spread > 8:
        print("  ⚠ 离散度偏大：板没正对镜头，会让焦距估计偏小。尽量垂直光轴拍。")

    board_frac = s * cols / W
    print(f"板占画面宽度 {board_frac*100:.1f}%（{s*cols:.0f} px）")

    # --- 3. 格距 / 焦距
    if args.square_mm:
        f = float(s * args.distance / (args.square_mm / 1000.0))
        hf, vf = fov_from_focal(f, W, H)
        print(f"\n按格距 {args.square_mm:g} mm 计算：")
        print(f"  → 焦距 f ≈ {f:.1f} px")
        print(f"  → 视场角 水平 {hf:.1f}°  垂直 {vf:.1f}°")
        name, fe, he, ve = min(LENS_HYPOTHESES, key=lambda h: abs(f - h[1]))
        print(f"  → 最接近 {name}（理论 f≈{fe:.0f} px, {he:.1f}°x{ve:.1f}°），"
              f"偏差 {abs(f-fe)/fe*100:.1f}%")
        if board_frac < 0.15:
            print("  ⚠ 板偏小：内参标定建议占画面宽度 ≥15%")
        return

    print("\n格距未知，反推中（只有让 f 落到镜头假设上的格距才是真的）：")
    print(f"{'格距(mm)':>9} | {'f(px)':>8} | {'最接近镜头':>10} | {'偏差':>7}")
    print("-" * 46)
    rows_out = solve_square_size(s, args.distance)
    best = sorted(rows_out, key=lambda r: r["err_pct"])[:3]
    for r in rows_out:
        tag = "  ←" if r in best else ""
        print(f"{r['square_mm']:9d} | {r['f']:8.0f} | {r['lens']:>10} | "
              f"{r['err_pct']:6.2f}%{tag}")
    print()
    b = best[0]
    print(f"最可能的答案：格距 {b['square_mm']} mm，镜头 {b['lens']}，"
          f"偏差仅 {b['err_pct']:.2f}%")
    if len(best) > 1 and best[1]["err_pct"] < 5.0:
        c = best[1]
        print(f"\n⚠ 注意固有歧义：格距 {b['square_mm']}mm（{b['lens']}）与 "
              f"格距 {c['square_mm']}mm（{c['lens']}）在单张图上几乎等价"
              f"（后者偏差 {c['err_pct']:.2f}%）。")
        print("   原因：两个镜头焦段之比 1.67，恰好与这两个格距之比接近。")
        print("   要百分百确定，只需量一个数：4 个格子的总长，除以 4 就是格距。")
    else:
        print("把你的板子量一下格距确认即可（量 4 格总长再除以 4 更准）。")


if __name__ == "__main__":
    main()
