"""像素 → 3D 查询：相机看到的东西，雷达给出它的三维位置和距离。

    # 单点
    python -m calib lookup --cloud data/clouds/xxx.pcd --pixel 960 540

    # 多个点
    python -m calib lookup --cloud x.pcd --pixel 960 540 --pixel 400 700

    # 框选：统计该矩形内所有雷达点的分布
    python -m calib lookup --cloud x.pcd --box 800 400 1100 700

原理：把整帧点云按外参投到图像，用 KD 树找落在该像素附近的雷达点，
再在这些候选里挑方向最接近该像素视线的那一个。
这样不需要对场景做任何假设（不要求是平面）。
"""
from __future__ import annotations

import argparse
import json

import cv2
import numpy as np
from scipy.spatial import cKDTree

from ..common import pcd
from ..common.artifacts import load
from ..common.config import ROOT


def build_index(ex, P: np.ndarray) -> dict:
    Pc = P @ ex.R.T + ex.t
    keep = Pc[:, 2] > 0.2
    Pc, Pl = Pc[keep], P[keep]
    uv, _ = cv2.projectPoints(Pc, np.zeros(3), np.zeros(3), ex.K, ex.D)
    uv = uv.reshape(-1, 2)
    return {
        "uv": uv, "Pc": Pc, "Pl": Pl,
        "rng": np.linalg.norm(Pc, axis=1),
        "tree": cKDTree(uv),
    }


def pixel_ray(ex, u: float, v: float) -> np.ndarray:
    """像素 -> 相机系单位射线（已去畸变）。"""
    xy = cv2.undistortPoints(np.array([[[u, v]]], np.float32), ex.K, ex.D).reshape(-1, 2)[0]
    ray = np.array([xy[0], xy[1], 1.0])
    return ray / np.linalg.norm(ray)


def lookup_pixel(idx: dict, ex, u: float, v: float, radius_px: float = 4.0) -> dict:
    ray = pixel_ray(ex, u, v)
    hit, used_r = None, None
    for r in (radius_px, radius_px * 3, radius_px * 10):
        cand = idx["tree"].query_ball_point([u, v], r)
        if cand:
            Pc = idx["Pc"][cand]
            cos = (Pc / np.linalg.norm(Pc, axis=1, keepdims=True)) @ ray
            hit, used_r = cand[int(np.argmax(cos))], r
            break
    if hit is None:
        return {"pixel": [u, v], "found": False,
                "reason": f"{radius_px*10:.0f} px 内没有任何雷达点"}

    p_cam = idx["Pc"][hit]
    p_lid = idx["Pl"][hit]
    ang = float(np.degrees(np.arccos(
        np.clip(float(p_cam / np.linalg.norm(p_cam) @ ray), -1, 1))))
    n_support = len(idx["tree"].query_ball_point([u, v], used_r))
    return {
        "pixel": [u, v],
        "found": True,
        "p_cam_m": [round(float(x), 4) for x in p_cam],
        "p_lidar_m": [round(float(x), 4) for x in p_lid],
        "range_m": round(float(np.linalg.norm(p_cam)), 3),
        "angle_to_ray_deg": round(ang, 3),
        "search_radius_px": used_r,
        "neighbors_within_radius": n_support,
    }


def lookup_box(idx: dict, box: tuple[float, float, float, float]) -> dict:
    x1, y1, x2, y2 = box
    uv = idx["uv"]
    sel = (uv[:, 0] >= x1) & (uv[:, 0] <= x2) & (uv[:, 1] >= y1) & (uv[:, 1] <= y2)
    n = int(sel.sum())
    if n == 0:
        return {"box": list(box), "found": False, "reason": "框内没有雷达点"}
    Pl = idx["Pl"][sel]
    rng = idx["rng"][sel]
    return {
        "box": list(box),
        "found": True,
        "n_points": n,
        "range_m": {"min": round(float(rng.min()), 3),
                    "median": round(float(np.median(rng)), 3),
                    "max": round(float(rng.max()), 3)},
        "centroid_lidar_m": [round(float(x), 4) for x in Pl.mean(axis=0)],
        "bbox_lidar_m": {"min": [round(float(x), 4) for x in Pl.min(axis=0)],
                         "max": [round(float(x), 4) for x in Pl.max(axis=0)]},
    }


def main() -> int:
    ap = argparse.ArgumentParser(description="像素 -> 3D 查询")
    ap.add_argument("--cloud", required=True)
    ap.add_argument("--extrinsic", default=str(ROOT / "data" / "result" / "extrinsic.yaml"))
    ap.add_argument("--pixel", nargs=2, type=float, action="append", metavar=("U", "V"))
    ap.add_argument("--box", nargs=4, type=float, metavar=("X1", "Y1", "X2", "Y2"))
    ap.add_argument("--radius-px", type=float, default=4.0)
    ap.add_argument("--json", action="store_true", help="只输出 JSON")
    args = ap.parse_args()

    if not args.pixel and not args.box:
        raise SystemExit("至少给一个 --pixel u v 或 --box x1 y1 x2 y2")

    ex = load(args.extrinsic)
    P = pcd.xyz(pcd.read_pcd(args.cloud))
    if len(P) == 0:
        raise SystemExit("点云是空的")
    idx = build_index(ex, P)

    results = []
    for u, v in (args.pixel or []):
        results.append(lookup_pixel(idx, ex, u, v, args.radius_px))
    if args.box:
        results.append(lookup_box(idx, args.box))

    if args.json:
        print(json.dumps(results, ensure_ascii=False, indent=2))
        return 0

    for r in results:
        if not r.get("found"):
            print(f"✗ {r.get('pixel') or r.get('box')}: {r.get('reason')}")
            continue
        if "pixel" in r:
            print(f"像素 {r['pixel'][0]:.0f},{r['pixel'][1]:.0f}"
                  f"  ->  距离 {r['range_m']:.3f} m")
            print(f"   相机系 (m): {r['p_cam_m']}")
            print(f"   雷达系 (m): {r['p_lidar_m']}")
            print(f"   与视线夹角 {r['angle_to_ray_deg']:.2f}°，邻域内 {r['neighbors_within_radius']} 点")
        else:
            rr = r["range_m"]
            print(f"框 {r['box']}  ->  {r['n_points']} 点，距离 "
                  f"{rr['min']:.2f} / {rr['median']:.2f} / {rr['max']:.2f} m (min/中位/max)")
            print(f"   质心 (雷达系 m): {r['centroid_lidar_m']}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
