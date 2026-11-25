"""把雷达点云按距离染色投到相机图像上 —— 外参对不对，一眼就能看出来。

    python -m calib overlay --image data/frames/scene.jpg \
                            --cloud data/clouds/xxx.pcd \
                            --out data/result/overlay.png

判定标准：建筑轮廓、墙角、杆状物、车身边缘应当被点云"贴住"；
如果整片点云相对图像有一个固定方向的偏移，多半是外参的平移错了；
如果越往画面边缘偏得越多，多半是内参/畸变错了。
"""
from __future__ import annotations

import argparse
import os

import cv2
import numpy as np

from ..common import pcd
from ..common.artifacts import load
from ..common.config import ROOT


def project_cloud(P: np.ndarray, ex) -> dict:
    """雷达点 -> 相机系 -> 像素。返回带掩码的各阶段结果。"""
    Pc = P @ ex.R.T + ex.t
    keep = Pc[:, 2] > 0.2                     # 去掉相机身后/贴脸的点
    Pc, Pl = Pc[keep], P[keep]
    uv, _ = cv2.projectPoints(Pc, np.zeros(3), np.zeros(3), ex.K, ex.D)
    uv = uv.reshape(-1, 2)
    rng = np.linalg.norm(Pc, axis=1)
    return {"uv": uv, "Pc": Pc, "Pl": Pl, "range": rng}


def render_points(img: np.ndarray, uv: np.ndarray, rng: np.ndarray,
                  radius: int = 1, alpha: float = 0.85) -> np.ndarray:
    """按距离染色（近红远蓝）并将点云向量化叠到图像上，近点覆盖远点。"""
    out = img.copy()
    if len(uv) == 0:
        return out
    h, w = out.shape[:2]

    # 远点先画、近点后画，确保前景不被背景盖掉
    order = np.argsort(-rng)
    uv_s = uv[order]
    rng_s = rng[order]

    lo, hi = np.percentile(rng_s, [2, 98])
    t = np.clip((rng_s - lo) / max(hi - lo, 1e-6), 0, 1)
    colors = cv2.applyColorMap((t * 255).astype(np.uint8).reshape(-1, 1),
                               cv2.COLORMAP_JET).reshape(-1, 3)

    u = uv_s[:, 0].astype(np.int32)
    v = uv_s[:, 1].astype(np.int32)
    r = max(0, int(radius))

    layer = np.zeros_like(out)
    mask = np.zeros((h, w), dtype=bool)

    if r == 0:
        valid = (u >= 0) & (u < w) & (v >= 0) & (v < h)
        layer[v[valid], u[valid]] = colors[valid]
        mask[v[valid], u[valid]] = True
    else:
        offsets = [
            (du, dv)
            for dv in range(-r, r + 1)
            for du in range(-r, r + 1)
            if du * du + dv * dv <= r * r
        ]
        for du, dv in offsets:
            uu = u + du
            vv = v + dv
            valid = (uu >= 0) & (uu < w) & (vv >= 0) & (vv < h)
            layer[vv[valid], uu[valid]] = colors[valid]
            mask[vv[valid], uu[valid]] = True

    if mask.any():
        blended = (
            out[mask].astype(np.float32) * (1.0 - alpha)
            + layer[mask].astype(np.float32) * alpha
        )
        out[mask] = np.clip(np.rint(blended), 0, 255).astype(np.uint8)
    return out


def main() -> int:
    ap = argparse.ArgumentParser(description="点云投到图像上做叠加")
    ap.add_argument("--image", required=True)
    ap.add_argument("--cloud", required=True)
    ap.add_argument("--extrinsic", default=str(ROOT / "data" / "result" / "extrinsic.yaml"))
    ap.add_argument("--out", default=str(ROOT / "data" / "result" / "overlay.png"))
    ap.add_argument("--min-range", type=float, default=0.5)
    ap.add_argument("--max-range", type=float, default=30.0)
    ap.add_argument("--radius", type=int, default=1, help="每个点的绘制半径（像素）")
    ap.add_argument("--alpha", type=float, default=0.85, help="点云不透明度 0~1")
    args = ap.parse_args()

    ex = load(args.extrinsic)
    img = cv2.imread(args.image, cv2.IMREAD_COLOR)
    if img is None:
        raise SystemExit(f"读不出图像: {args.image}")
    h, w = img.shape[:2]
    if (w, h) != (ex.width, ex.height):
        print(f"注意: 图像 {w}x{h} 与标定时的 {ex.width}x{ex.height} 不一致，"
              f"若做过缩放，K 需要同步缩放，否则投影会系统性偏移")

    P = pcd.xyz(pcd.read_pcd(args.cloud))
    if len(P) == 0:
        raise SystemExit("点云是空的")

    r = project_cloud(P, ex)
    uv, rng = r["uv"], r["range"]
    sel = (rng >= args.min_range) & (rng <= args.max_range)
    sel &= (uv[:, 0] >= 0) & (uv[:, 0] < w) & (uv[:, 1] >= 0) & (uv[:, 1] < h)

    n_total = len(P)
    n_kept = int(sel.sum())
    print(f"点云 {n_total} 点 -> 画面上 {n_kept} 点（{n_kept / max(n_total,1) * 100:.1f}%）")
    if n_kept:
        print(f"  画面内距离范围: {rng[sel].min():.2f} ~ {rng[sel].max():.2f} m")

    # 按距离染色（近红远蓝），叠到图像上
    if n_kept:
        img = render_points(img, uv[sel], rng[sel], radius=args.radius, alpha=args.alpha)

    os.makedirs(os.path.dirname(args.out) or ".", exist_ok=True)
    cv2.imwrite(args.out, img)
    print(f"已保存: {args.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
