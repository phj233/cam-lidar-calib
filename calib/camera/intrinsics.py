"""棋盘格内参标定（并用结果反推真实焦段/FOV，回答"型号后缀不明"的问题）。

    python -m calib intrinsics --images data/intrinsics --out data/result/intrinsics.yaml
"""
from __future__ import annotations

import argparse
import glob
import os

import cv2
import numpy as np

from ..common.config import ROOT, assert_board_ready, get_settings

# 常见像元尺寸下的理论 FOV，用于判断镜头是 3.6 mm 还是 6 mm
_FOV_TABLE = [
    ("3.6 mm @2.9um(1/2.8\")", 75.4, 47.0),
    ("6 mm   @2.9um(1/2.8\")", 49.8, 29.2),
]


def board_object_points(cols: int, rows: int, square_m: float) -> np.ndarray:
    """内角点坐标，板心为原点（与 synth.py 保持一致）。"""
    xs = (np.arange(cols - 1) - (cols - 2) / 2) * square_m
    ys = (np.arange(rows - 1) - (rows - 2) / 2) * square_m
    gx, gy = np.meshgrid(xs, ys)
    return np.stack([gx.ravel(), gy.ravel(), np.zeros(gx.size)], axis=-1).astype(np.float32)


def detect_corners(gray: np.ndarray, pattern: tuple[int, int]):
    # 先用常规 flags 快检，失败再降级到 EXHAUSTIVE，最后退化到经典检测 + 亚像素
    fast_flags = cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_ACCURACY
    ok, corners = cv2.findChessboardCornersSB(gray, pattern, flags=fast_flags)
    if ok:
        return True, corners.reshape(-1, 2).astype(np.float32)
    exh_flags = cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_ACCURACY
    ok, corners = cv2.findChessboardCornersSB(gray, pattern, flags=exh_flags)
    if ok:
        return True, corners.reshape(-1, 2).astype(np.float32)
    # 退化到经典检测 + 亚像素
    ok, corners = cv2.findChessboardCorners(
        gray, pattern, flags=cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE)
    if ok:
        term = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 40, 1e-3)
        corners = cv2.cornerSubPix(gray, corners.reshape(-1, 1, 2), (11, 11), (-1, -1), term)
        return True, corners.reshape(-1, 2).astype(np.float32)
    return False, None


def canonicalize(corners: np.ndarray, cols: int, rows: int) -> np.ndarray:
    """把角点顺序规范成"图像上自上而下、自左而右"。

    检测器对对称棋盘没有"哪端朝上"的先验，同一块板在不同姿态下可能返回相差 180° 的顺序。
    规范化后，同一块板在所有图像里的编号方式一致，内参与 PnP 都不会被翻转带偏。
    """
    g = corners.reshape(rows - 1, cols - 1, 2)
    if g[0, :, 1].mean() > g[-1, :, 1].mean():
        g = g[::-1, :, :]
    if g[:, 0, 0].mean() > g[:, -1, 0].mean():
        g = g[:, ::-1, :]
    return np.ascontiguousarray(g.reshape(-1, 2), dtype=np.float32)


def _grid_xy(cols: int, rows: int, square_m: float) -> np.ndarray:
    """平面格点坐标 (N,2)，行优先，y 随行号增大。"""
    xs = (np.arange(cols - 1) - (cols - 2) / 2) * square_m
    ys = (np.arange(rows - 1) - (rows - 2) / 2) * square_m
    gx, gy = np.meshgrid(xs, ys)
    return np.stack([gx.ravel(), gy.ravel()], axis=-1).astype(np.float32)


def detect_board(gray: np.ndarray, cols: int, rows: int, max_rms_px: float = 1.5):
    """检测标定板，**横竖两种朝向都支持**。

    同一块板转 90° 后内角点从 (cols-1)×(rows-1) 变成 (rows-1)×(cols-1)，
    固定模式会让这一类图直接检测失败。这里两种都试。

    实测结论（OpenCV 5.1 + 正方格）：
      - `findChessboardCornersSB` 对 (c-1, r-1) 与 (r-1, c-1) 往往**都返回 True**，
        所以"先试直向、失败再试转置"这种写法会让转置分支永远走不到；
      - 但两种标注给出的位姿**都正确**（PnP 重投影 0.09 px、距离误差 <1 mm），
        因为正方形格子下，转置等价于板自身绕法向转 90°，被板位姿吸收了。
    因此这里的目标只是"保证不因朝向而失败"，并用单应残差做兜底过滤。

    返回 (ok, 规范化角点, cols_eff, rows_eff)。
    """
    best = None
    orientations = [(cols, rows)] if cols == rows else [(cols, rows), (rows, cols)]
    for c, r in orientations:
        ok, corners = detect_corners(gray, (c - 1, r - 1))
        if not ok or corners is None:
            continue
        if len(corners) != (c - 1) * (r - 1):
            continue
        canon = canonicalize(corners, c, r)
        obj = _grid_xy(c, r, 1.0)                      # 尺度取 1，只判几何自洽
        H, _ = cv2.findHomography(obj, canon)
        if H is None:
            continue
        proj = cv2.perspectiveTransform(obj.reshape(-1, 1, 2), H).reshape(-1, 2)
        rms = float(np.sqrt(np.mean(np.sum((proj - canon) ** 2, axis=1))))
        # 只有明显更优才换候选，避免两个候选残差相近时来回跳
        if best is None or rms < best[0] - 0.5:
            best = (rms, canon, c, r)
            # 若首朝向残差已 <=0.5 px，另一朝向不可能比它再低 0.5 px，直接提前结束
            if rms <= 0.5:
                break

    if best is None or best[0] > max_rms_px:
        return False, None, cols, rows
    return True, best[1], best[2], best[3]


_IMG_EXT = {".jpg", ".jpeg", ".png", ".bmp"}


def find_images(root: str) -> list[str]:
    """递归收集目录下的图像文件（同时兼容平铺目录 data/intrinsics 与会话目录 data/sessions）。"""
    out = []
    for dirpath, _, names in os.walk(root):
        for n in names:
            if os.path.splitext(n)[1].lower() in _IMG_EXT:
                out.append(os.path.join(dirpath, n))
    return sorted(out)


def _display_name(path: str, use_parent: bool) -> str:
    base = os.path.basename(path)
    if not use_parent:
        return base
    parent = os.path.basename(os.path.dirname(path))
    return f"{parent}/{base}" if parent else base


def calibrate(image_paths: list[str], cols: int, rows: int, square_m: float,
              verbose: bool = True) -> dict:
    obj_points, img_points, used, rejected, orient = [], [], [], [], []
    basenames = [os.path.basename(p) for p in image_paths]
    use_parent = len(set(basenames)) < len(basenames)

    for p in image_paths:
        img = cv2.imread(p, cv2.IMREAD_GRAYSCALE)
        if img is None:
            rejected.append((_display_name(p, use_parent), "读不出图"))
            continue
        ok, corners, c_eff, r_eff = detect_board(img, cols, rows)
        if not ok:
            rejected.append((_display_name(p, use_parent),
                             f"未检出 {cols-1}x{rows-1} 或 {rows-1}x{cols-1} 角点"))
            continue
        obj_points.append(board_object_points(c_eff, r_eff, square_m))
        img_points.append(corners)
        used.append(p)
        orient.append((c_eff, r_eff))

    if len(used) < 6:
        raise SystemExit(f"可用图像只有 {len(used)} 张，至少 6 张（建议 20+）。"
                         f"\n被拒: {rejected[:5]}")

    h, w = cv2.imread(used[0], cv2.IMREAD_GRAYSCALE).shape[:2]

    def _fit(op, ip):
        rms_, K_, D_, rvecs_, tvecs_ = cv2.calibrateCamera(
            op, ip, (w, h), None, None, flags=cv2.CALIB_FIX_K3)
        errs_ = []
        for i, rv in enumerate(rvecs_):
            proj, _ = cv2.projectPoints(op[i], rv, tvecs_[i], K_, D_)
            errs_.append(float(np.linalg.norm(proj.reshape(-1, 2) - ip[i], axis=1).mean()))
        return rms_, K_, D_, errs_

    rms, K, D, errs = _fit(obj_points, img_points)

    # 剔除明显离群再拟合一次。朝向误判、运动模糊、局部遮挡都会表现为大残差；
    # 留着它们会把 K、D 一起带偏，而单看总 RMS 未必能发现。
    med = float(np.median(errs))
    thresh = max(1.0, 5.0 * med)
    drop_idx = [i for i, e in enumerate(errs) if e > thresh]
    dropped = []
    if drop_idx and len(errs) - len(drop_idx) >= 6:
        dropped = [_display_name(used[i], use_parent) for i in drop_idx]
        keep = [i for i in range(len(errs)) if i not in set(drop_idx)]
        obj_points = [obj_points[i] for i in keep]
        img_points = [img_points[i] for i in keep]
        used = [used[i] for i in keep]
        orient = [orient[i] for i in keep]
        rms, K, D, errs = _fit(obj_points, img_points)

    per_image = [(_display_name(u, use_parent), e) for u, e in zip(used, errs)]

    fx, fy = float(K[0, 0]), float(K[1, 1])
    hfov = float(np.degrees(2 * np.arctan(w / (2 * fx))))
    vfov = float(np.degrees(2 * np.arctan(h / (2 * fy))))

    res = {
        "image_size": (w, h), "K": K, "D": D.ravel(), "rms_px": float(rms),
        "n_images": len(used), "hfov_deg": hfov, "vfov_deg": vfov,
        "per_image": per_image, "rejected": rejected, "orientations": orient,
        "n_transposed": sum(1 for c, r in orient if (c, r) == (rows, cols)),
        "dropped_outliers": dropped,
    }
    if verbose:
        print(f"图 {len(used)} 张，重投影 RMS {rms:.3f} px  ({w}x{h})")
        if dropped:
            print(f"已剔除 {len(dropped)} 张离群图（残差超过中位数 5 倍）: {dropped[:5]}")
        if res["n_transposed"]:
            print(f"其中 {res['n_transposed']} 张按横竖对调的朝向处理")
        print(f"fx={fx:.2f}  fy={fy:.2f}  cx={K[0,2]:.2f}  cy={K[1,2]:.2f}")
        print(f"畸变 k1..k3,p1,p2 = {np.round(D.ravel(), 6)}")
        print(f"反推视场: 水平 {hfov:.1f}°  垂直 {vfov:.1f}°")
        print("\n对照（1/2.8\" 2.9µm 像元）:")
        for name, th, tv in _FOV_TABLE:
            dh, dv = abs(hfov - th), abs(vfov - tv)
            mark = "  <- 最接近" if dh < 4 and dv < 4 else ""
            print(f"  {name}: 理论 {th:.1f}°x{tv:.1f}°  差 {dh:+.1f}°/{dv:+.1f}°{mark}")
        worst = sorted(per_image, key=lambda t: -t[1])[:5]
        print("\n误差最大的 5 张:")
        for name, e in worst:
            print(f"  {name:<24} {e:.3f} px")
        if rejected:
            print(f"\n未使用 {len(rejected)} 张，原因示例: {rejected[:3]}")
    return res


def save(res: dict, path: str) -> None:
    os.makedirs(os.path.dirname(path), exist_ok=True)
    K, D = res["K"], res["D"]
    with open(path, "w", encoding="utf-8") as f:
        f.write("# 相机内参（python -m calib intrinsics 生成）\n")
        f.write(f"image_width: {res['image_size'][0]}\nimage_height: {res['image_size'][1]}\n")
        f.write(f"rms_px: {res['rms_px']:.6f}\n")
        f.write(f"hfov_deg: {res['hfov_deg']:.3f}\nvfov_deg: {res['vfov_deg']:.3f}\n")
        f.write("K: [" + ", ".join(f"{v:.8f}" for v in K.ravel()) + "]\n")
        f.write("D: [" + ", ".join(f"{v:.10f}" for v in D) + "]\n")
    np.savez(path.replace(".yaml", ".npz"), K=K, D=D)
    print(f"\n已保存: {path}")


def main() -> None:
    ap = argparse.ArgumentParser(description="棋盘格内参标定")
    ap.add_argument("--images", default=str(ROOT / "data" / "intrinsics"),
                    help="图像目录（支持递归扫描，可直接传 data/sessions）")
    ap.add_argument("--out", default=str(ROOT / "data" / "result" / "intrinsics.yaml"))
    ap.add_argument("--cols", type=int, default=None, help="方格列数（不是内角点数）")
    ap.add_argument("--rows", type=int, default=None)
    ap.add_argument("--square-mm", type=float, default=None)
    args = ap.parse_args()

    s = get_settings()
    assert_board_ready(s)
    cols = args.cols or s.board_cols
    rows = args.rows or s.board_rows
    square_m = (args.square_mm / 1000.0) if args.square_mm else s.square_m

    paths = find_images(args.images)
    if not paths:
        raise SystemExit(f"{args.images} 下没有 jpg/png/bmp 图像")
    res = calibrate(paths, cols, rows, square_m)
    save(res, args.out)


if __name__ == "__main__":
    main()
