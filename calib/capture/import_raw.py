"""把"别处拍的"原始数据整理成本项目要的会话目录。

常见情况：图片和点云是别的程序（PCL / LivoxViewer / 自己的脚本）导出的，
命名不统一、可能混在一个目录里。这个脚本负责配对、校验、落成标准布局。

    # 先看一眼会怎么配（不写文件）
    python -m calib import --src data/raw --dry-run

    # 按文件名里的数字配对（推荐：001.jpg <-> 001.pcd）
    python -m calib import --src data/raw --mode sessions --pair name

    # 文件名没法对应时，按排序后一一配对
    python -m calib import --src data/raw --mode sessions --pair order

    # 内参照片：只拷图片，不需要配对
    python -m calib import --src data/raw_intr --mode intrinsics

支持的图像：.jpg .jpeg .png .bmp .tif .tiff
支持的点云：.pcd（ascii 或 binary **未压缩**）
不支持：binary_compressed（PCL 默认压缩格式）、.lvx2 .bag .ply .csv —— 见文末提示
"""
from __future__ import annotations

import argparse
import os
import re
import shutil
import sys

import cv2

from ..common import pcd
from ..common.config import ROOT
IMG_EXT = {".jpg", ".jpeg", ".png", ".bmp", ".tif", ".tiff"}
CLOUD_EXT = {".pcd"}


def list_files(root: str, exts: set[str]) -> list[str]:
    out = []
    for dirpath, _, names in os.walk(root):
        for n in names:
            if os.path.splitext(n)[1].lower() in exts:
                out.append(os.path.join(dirpath, n))
    return sorted(out)


def check_pcd(path: str) -> tuple[bool, str]:
    """只读头部判断可读性，不加载数据。"""
    try:
        with open(path, "rb") as f:
            head = {}
            for _ in range(20):
                raw = f.readline()
                if not raw:
                    break
                line = raw.decode("ascii", "replace").strip()
                if not line or line.startswith("#"):
                    continue
                k, _, v = line.partition(" ")
                head[k.upper()] = v.split()
                if k.upper() == "DATA":
                    break
    except OSError as e:
        return False, f"读不了: {e}"

    if "FIELDS" not in head or "DATA" not in head:
        return False, "头部缺 FIELDS/DATA，不像 PCD"
    fields = [f.lower() for f in head["FIELDS"]]
    for need in ("x", "y", "z"):
        if need not in fields:
            return False, f"缺 {need} 字段（现有 {head['FIELDS']}）"
    kind = head["DATA"][0].lower()
    if kind == "binary_compressed":
        return False, ("binary_compressed 暂不支持。用 PCL 转一下："
                       "open3d.io.write_point_cloud(p, write_ascii=True) "
                       "或 pcl_convert_pcd_ascii_binary")
    if kind not in ("ascii", "binary"):
        return False, f"DATA={kind} 不支持"
    return True, kind


def key_of(path: str) -> str:
    """从文件名里抽配对键：优先取最后一段数字，其次取词干。"""
    stem = os.path.splitext(os.path.basename(path))[0]
    nums = re.findall(r"\d+", stem)
    return nums[-1].zfill(6) if nums else stem.lower()


def pair_by_name(images: list[str], clouds: list[str]):
    ci = {key_of(p): p for p in clouds}
    pairs, used = [], set()
    for im in images:
        k = key_of(im)
        if k in ci:
            pairs.append((im, ci[k]))
            used.add(k)
    orphan_c = [p for k, p in ci.items() if k not in used]
    return pairs, orphan_c


def pair_by_order(images: list[str], clouds: list[str]):
    n = min(len(images), len(clouds))
    pairs = list(zip(images[:n], clouds[:n]))
    return pairs, clouds[n:]


def main() -> int:
    ap = argparse.ArgumentParser(description="导入别处拍的图像/点云")
    ap.add_argument("--src", required=True, help="原始数据目录")
    ap.add_argument("--dst", default=None, help="目标目录（默认 data/sessions 或 data/intrinsics）")
    ap.add_argument("--mode", choices=("sessions", "intrinsics"), default="sessions")
    ap.add_argument("--pair", choices=("name", "order"), default="name")
    ap.add_argument("--max-clouds", type=int, default=0, help="最多导入多少个（0=全部）")
    ap.add_argument("--dry-run", action="store_true")
    args = ap.parse_args()

    if not os.path.isdir(args.src):
        raise SystemExit(f"目录不存在: {args.src}")

    images = list_files(args.src, IMG_EXT)
    clouds = list_files(args.src, CLOUD_EXT)
    print(f"来源 {args.src}")
    print(f"  图像 {len(images)} 个   点云 {len(clouds)} 个")

    if args.mode == "intrinsics":
        if not images:
            raise SystemExit("没有找到图像")
        dst = args.dst or str(ROOT / "data" / "intrinsics")
        sizes = {}
        for p in images:
            im = cv2.imread(p, cv2.IMREAD_GRAYSCALE)
            sizes.setdefault(im.shape[:2] if im is not None else None, []).append(p)
        if len(sizes) > 1:
            print("  ⚠ 图像尺寸不一致：")
            for s, ps in sizes.items():
                print(f"     {s}: {len(ps)} 张，例如 {os.path.basename(ps[0])}")
            print("     内参标定要求所有图同尺寸，先统一再导入")
            return 2
        if not args.dry_run:
            os.makedirs(dst, exist_ok=True)
        for i, p in enumerate(images):
            out = os.path.join(dst, f"b_{i:03d}{os.path.splitext(p)[1].lower()}")
            print(f"  {os.path.basename(p)} -> {out}")
            if not args.dry_run:
                shutil.copy2(p, out)
        print(f"\n完成: {len(images)} 张 -> {dst}")
        return 0

    # ---- sessions
    if not clouds:
        raise SystemExit("没有找到 .pcd；外参导入必须有点云")
    pairs, orphan = (pair_by_name(images, clouds) if args.pair == "name"
                     else pair_by_order(images, clouds))
    if args.max_clouds:
        pairs = pairs[:args.max_clouds]
    print(f"  配对成功 {len(pairs)} 组，未配上的点云 {len(orphan)} 个")
    for p in orphan[:5]:
        print(f"    未配对: {os.path.basename(p)}")
    if not pairs:
        raise SystemExit("一组都没配上。检查命名，或改用 --pair order")

    dst = args.dst or str(ROOT / "data" / "sessions")
    ok_clouds = 0
    for i, (im, cl) in enumerate(pairs):
        good, info = check_pcd(cl)
        img = cv2.imread(im, cv2.IMREAD_GRAYSCALE)
        tag = "OK " if good and img is not None else "跳过"
        size = f"{img.shape[1]}x{img.shape[0]}" if img is not None else "图像读不了"
        print(f"  [{tag}] pose_{i:02d}  {os.path.basename(im)} ({size})  +  "
              f"{os.path.basename(cl)} [{info}]")
        if not (good and img is not None):
            continue
        ok_clouds += 1
        if args.dry_run:
            continue
        d = os.path.join(dst, f"pose_{i:02d}")
        os.makedirs(d, exist_ok=True)
        shutil.copy2(im, os.path.join(d, "image" + os.path.splitext(im)[1].lower()))
        shutil.copy2(cl, os.path.join(d, "cloud.pcd"))

    if args.dry_run:
        print(f"\n[dry-run] 可导入 {ok_clouds} 组；去掉 --dry-run 才会真正写盘")
    else:
        print(f"\n完成: {ok_clouds} 组 -> {dst}")
        print(f"下一步: python -m calib extract --sessions {dst} --iter 3")
    return 0 if ok_clouds >= 3 else 2


if __name__ == "__main__":
    sys.exit(main())
