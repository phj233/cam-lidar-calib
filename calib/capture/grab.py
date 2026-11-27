"""相机抓图/信息 CLI（ISAPI 与 RTSP 两条路）。

    python -m calib grab info
    python -m calib grab snap  --count 20 --interval 0 --out data/intrinsics
    python -m calib grab rtsp  --count 5 --out data/frames
"""
from __future__ import annotations

import argparse
import os
import time

from ..common import config
from ..camera import client as cam
def cmd_info(_args, s) -> int:
    try:
        print("型号:", cam.device_type(s))
        info = cam.system_info(s)
        for k, v in info.items():
            print(f"  {k} = {v}")
        print("RTSP 554:", "可连" if cam.probe_rtsp(s) else "不可连")
    except cam.CameraError as e:
        print("失败:", e)
        return 2
    return 0


def cmd_snap(args, s) -> int:
    os.makedirs(args.out, exist_ok=True)
    try:
        model = cam.device_type(s)
        print("型号:", model)
    except cam.CameraError as e:
        print(f"（读型号失败，继续抓图）: {e}")
    for i in range(args.count):
        name = args.prefix + f"{i:03d}.jpg"
        path = os.path.join(args.out, name)
        try:
            cam.snapshot(s, path)
        except cam.CameraError as e:
            print(f"[{i:03d}] 失败: {e}")
            return 2
        import cv2
        img = cv2.imread(path, cv2.IMREAD_GRAYSCALE)
        h, w = img.shape[:2] if img is not None else (0, 0)
        print(f"[{i:03d}] {name}  {w}x{h}  {os.path.getsize(path)/1024:.0f} KB")
        if args.interval > 0 and i != args.count - 1:
            time.sleep(args.interval)
    return 0


def cmd_rtsp(args, s) -> int:
    os.makedirs(args.out, exist_ok=True)
    import cv2
    try:
        frames = cam.grab_rtsp(s, n=args.count)
    except cam.CameraError as e:
        print("失败:", e)
        return 2
    for i, f in enumerate(frames):
        path = os.path.join(args.out, args.prefix + f"{i:03d}.png")
        cv2.imwrite(path, f)
        print(f"[{i:03d}] {path}  {f.shape[1]}x{f.shape[0]}")
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description="大华相机抓图")
    sub = ap.add_subparsers(dest="cmd", required=True)

    p = sub.add_parser("info"); p.set_defaults(fn=cmd_info)
    p = sub.add_parser("snap"); p.set_defaults(fn=cmd_snap)
    p.add_argument("--count", type=int, default=1)
    p.add_argument("--interval", type=float, default=0.0)
    p.add_argument("--out", default=str(config.ROOT / "data" / "frames"))
    p.add_argument("--prefix", default="snap_")
    p = sub.add_parser("rtsp"); p.set_defaults(fn=cmd_rtsp)
    p.add_argument("--count", type=int, default=5)
    p.add_argument("--out", default=str(config.ROOT / "data" / "frames"))
    p.add_argument("--prefix", default="rtsp_")

    args = ap.parse_args()
    return args.fn(args, config.get_settings())


if __name__ == "__main__":
    raise SystemExit(main())
