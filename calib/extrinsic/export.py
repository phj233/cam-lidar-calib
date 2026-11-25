"""把散落的标定产物合并成一份自描述的 `extrinsic.yaml`。

    python -m calib export --npz data/result/T_l2c.npz \
                           --intrinsics data/result/intrinsics.yaml \
                           --report data/result/T_l2c_report.md \
                           --board 6x8x40mm --cam-sn 7F06590PAG94A91 \
                           --lidar-sn 5CWD23324B04DQ1 \
                           --notes "现场 A，三脚架，晴天" \
                           --out data/result/extrinsic.yaml
"""
from __future__ import annotations

import argparse
import os
import re
from datetime import datetime, timezone, timedelta

import numpy as np
import yaml

from ..common.artifacts import Extrinsic, save
from ..common.config import ROOT

CST = timezone(timedelta(hours=8))


def _parse_report(path: str) -> dict:
    """从 extract_board 生成的 report.md 里抠出精度指标（拿不到就跳过，不编造）。"""
    if not path or not os.path.exists(path):
        return {}
    txt = open(path, encoding="utf-8").read()
    out = {}

    def num(pattern):
        m = re.search(pattern, txt)
        return float(m.group(1)) if m else None

    v = num(r"RMS\s+([\d.]+)\s*cm")
    if v is not None:
        out["rms_point_plane_cm"] = v
    v = num(r"均值\s+([\d.]+)\s*cm")
    if v is not None:
        out["mean_abs_cm"] = v
    v = num(r"P95\s+([\d.]+)\s*cm")
    if v is not None:
        out["p95_abs_cm"] = v
    v = num(r"旋转\s*±([\d.]+)\s*°")
    if v is not None:
        out["rot_std_deg"] = v
    v = num(r"平移\s*±([\d.]+)\s*cm")
    if v is not None:
        out["trans_std_cm"] = v
    v = num(r"位姿数\s+(\d+)")
    if v is not None:
        out["n_poses"] = int(v)
    return out


def main() -> int:
    ap = argparse.ArgumentParser(description="打包成单个 extrinsic.yaml")
    ap.add_argument("--npz", default=str(ROOT / "data" / "result" / "T_l2c.npz"))
    ap.add_argument("--intrinsics", default=str(ROOT / "data" / "result" / "intrinsics.yaml"))
    ap.add_argument("--report", default=str(ROOT / "data" / "result" / "T_l2c_report.md"))
    ap.add_argument("--out", default=str(ROOT / "data" / "result" / "extrinsic.yaml"))
    ap.add_argument("--board", default="", help="标定板规格，例如 6x8x40mm")
    ap.add_argument("--cam-sn", default="")
    ap.add_argument("--lidar-sn", default="")
    ap.add_argument("--notes", default="")
    args = ap.parse_args()

    if not os.path.exists(args.npz):
        raise SystemExit(f"找不到 {args.npz}（先跑 python -m calib extract）")
    z = np.load(args.npz)
    T = np.asarray(z["T"], dtype=float)
    K = np.asarray(z["K"], dtype=float)
    D = np.asarray(z["D"], dtype=float).ravel()

    w, h = 1920, 1080
    if os.path.exists(args.intrinsics):
        d = yaml.safe_load(open(args.intrinsics, encoding="utf-8"))
        w = int(d.get("image_width", w))
        h = int(d.get("image_height", h))

    quality = {}
    for k in ("rms_m", "n_poses"):
        if k in z:
            quality[k] = float(z[k]) if k == "rms_m" else int(z[k])
    if "rms_m" in quality:
        quality["rms_point_plane_cm"] = round(quality["rms_m"] * 100, 3)
    quality.update({k: v for k, v in _parse_report(args.report).items()})

    meta = {
        "board": args.board or "(未记录)",
        "camera_sn": args.cam_sn or "(未记录)",
        "lidar_sn": args.lidar_sn or "(未记录)",
        "notes": args.notes,
        "source_files": [os.path.basename(args.npz),
                         os.path.basename(args.intrinsics) if os.path.exists(args.intrinsics) else None,
                         os.path.basename(args.report) if os.path.exists(args.report) else None],
    }
    meta["source_files"] = [s for s in meta["source_files"] if s]

    ex = Extrinsic(T=T, K=K, D=D, width=w, height=h, quality=quality, meta=meta,
                   generated=datetime.now(CST).isoformat(timespec="seconds"))
    p = save(ex, args.out)

    print(f"已生成: {p}")
    print(f"  图像尺寸   : {w}x{h}")
    print(f"  平移 (cm)  : x={T[0,3]*100:+.2f}  y={T[1,3]*100:+.2f}  z={T[2,3]*100:+.2f}")
    print(f"  精度       : {quality if quality else '(无)'}")
    print(f"  元信息     : board={meta['board']}  cam={meta['camera_sn']}  lidar={meta['lidar_sn']}")
    print("\n下游直接读这一个文件：")
    print("  from extrinsic_io import load")
    print(f"  ex = load(r'{p}')")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
