"""用内参（或 extrinsic.yaml）把 2D 图像 / 目录（递归）/ 视频去畸变，可选同步叠加雷达点云。

    # 单张图像（支持直接传 intrinsics.yaml 或 extrinsic.yaml）
    python -m calib rectify --src data/frames/scene.jpg --out data/frames/undist.jpg --intrinsics data/result/extrinsic.yaml

    # 递归批量矫正整个目录（保留子目录结构，如 data/sessions_r2/pose_XX/image.jpg）
    python -m calib rectify --src data/sessions_r2 --out data/sessions_r2_undist --intrinsics data/result_r2/extrinsic.yaml

    # 批量去畸变 + 自动配对同目录 cloud.pcd / 同名 .pcd 叠加点云（用 K_new + D=0）
    python -m calib rectify --src data/sessions_r2 --out data/sessions_r2_undist --intrinsics data/result_r2/extrinsic.yaml --overlay-cloud

    # 直接对视频去畸变（.mp4 / .avi / .mkv / .mov）
    python -m calib rectify --src raw.mp4 --out undist.mp4 --intrinsics data/result_r2/extrinsic.yaml

    # 视野完全不变（四角留黑边），而不是裁掉边缘
    python -m calib rectify --src in.jpg --out out.jpg --keep-k

两种"新内参"的选择
------------------
OpenCV 的 undistort 需要一个"矫正后的相机矩阵" K_new：
  * 默认（--alpha 0）：自动求一个不留黑边的 K_new —— 视野会略微变窄，图像全是有效像素；
  * --keep-k       ：K_new = K —— 视野不变，但四角出现黑边。
选哪种取决于下游：给检测算法喂图通常用默认（无黑边）；要做像素↔角度精确对应则用 --keep-k。

⚠ 重要：矫正之后图像的几何关系归 K_new 管，畸变为 0。
   之后再用 projectPoints 投影点云，必须用 **K_new + D=0**，否则等于二次矫正。
   本脚本会把 K_new 存成 `intrinsics_rectified.yaml`，下游直接用它。
"""
from __future__ import annotations

import argparse
import os
from pathlib import Path
import sys

import cv2
import numpy as np
import yaml

from ..common import pcd
from ..common.artifacts import Extrinsic
from ..common.config import ROOT
from ..extrinsic import overlay as ex_overlay

IMG_EXTS = {".jpg", ".jpeg", ".png", ".bmp", ".tif", ".tiff"}
VID_EXTS = {".mp4", ".avi", ".mkv", ".mov", ".m4v", ".ts", ".flv"}


def load_intrinsics(path: str):
    """兼容读取 intrinsics.yaml（顶层 K/D）与 extrinsic.yaml（camera.K / camera.D）。"""
    if not os.path.exists(path):
        raise SystemExit(f"找不到内参/外参文件 {path}，先跑 python -m calib intrinsics 或 calib auto")
    with open(path, encoding="utf-8") as f:
        d = yaml.safe_load(f)
    if not isinstance(d, dict):
        raise SystemExit(f"{path} 格式无效（非 YAML 字典）")

    if "K" in d and "D" in d:
        K = np.array(d["K"], dtype=float).reshape(3, 3)
        D = np.array(d["D"], dtype=float).ravel()
        w = int(d.get("image_width", 1920))
        h = int(d.get("image_height", 1080))
    elif isinstance(d.get("camera"), dict) and "K" in d["camera"] and "D" in d["camera"]:
        cam = d["camera"]
        K = np.array(cam["K"], dtype=float).reshape(3, 3)
        D = np.array(cam["D"], dtype=float).ravel()
        w = int(cam.get("width", 1920))
        h = int(cam.get("height", 1080))
    else:
        raise SystemExit(f"{path} 中缺少 K/D（未找到顶层 K/D 或 camera.K/D）")
    return K, D, w, h, d


def extract_extrinsic(meta: dict, K: np.ndarray, D: np.ndarray, w: int, h: int) -> Extrinsic | None:
    """若 YAML 中包含 T_lidar_to_camera（即 extrinsic.yaml），解析并返回 Extrinsic。"""
    if isinstance(meta, dict) and "T_lidar_to_camera" in meta:
        T = np.array(meta["T_lidar_to_camera"], dtype=float).reshape(4, 4)
        return Extrinsic(T=T, K=K, D=D, width=w, height=h)
    return None


def is_identity_distortion(D: np.ndarray, tol: float = 1e-9) -> bool:
    return bool(np.all(np.abs(D) < tol))


def build_maps(
    K: np.ndarray,
    D: np.ndarray,
    size: tuple[int, int],
    alpha: float = 0.0,
    keep_k: bool = False,
) -> tuple[np.ndarray, tuple[int, int, int, int], np.ndarray, np.ndarray]:
    w, h = size
    if keep_k:
        Knew = K.copy()
        roi_t = (0, 0, w, h)
    else:
        Knew, roi = cv2.getOptimalNewCameraMatrix(K, D, (w, h), alpha, (w, h))
        roi_t = (int(roi[0]), int(roi[1]), int(roi[2]), int(roi[3]))
    mapx, mapy = cv2.initUndistortRectifyMap(K, D, None, Knew, (w, h), cv2.CV_32FC1)
    return np.asarray(Knew, dtype=float), roi_t, mapx, mapy


def fov_of(K, size):
    w, h = size
    return (float(np.degrees(2 * np.arctan(w / (2 * K[0, 0])))),
            float(np.degrees(2 * np.arctan(h / (2 * K[1, 1])))))


def collect_images(src: str, recursive: bool = True) -> list[tuple[str, str]]:
    """收集目录内图像，返回 (源绝对路径, 相对 src 的路径) 列表。"""
    src_abs = os.path.abspath(src)
    pairs: list[tuple[str, str]] = []
    if recursive:
        for dirpath, dirnames, filenames in os.walk(src_abs):
            dirnames.sort()
            for n in sorted(filenames):
                if os.path.splitext(n)[1].lower() in IMG_EXTS:
                    full = os.path.join(dirpath, n)
                    pairs.append((full, os.path.relpath(full, src_abs)))
    else:
        for n in sorted(os.listdir(src_abs)):
            full = os.path.join(src_abs, n)
            if os.path.isfile(full) and os.path.splitext(n)[1].lower() in IMG_EXTS:
                pairs.append((full, n))
    return pairs


def find_paired_pcd(img_path: str, explicit_cloud: str | None = None) -> str | None:
    """为图像自动查找配对的 PCD（优先显式 --cloud，其次同目录 cloud.pcd，再其次同名 .pcd）。"""
    if explicit_cloud:
        return explicit_cloud if os.path.exists(explicit_cloud) else None
    p = Path(img_path)
    cand_session = p.parent / "cloud.pcd"
    if cand_session.exists():
        return str(cand_session)
    cand_stem = p.with_suffix(".pcd")
    if cand_stem.exists():
        return str(cand_stem)
    return None


def overlay_on_rectified(
    rect_img: np.ndarray,
    cloud_path: str,
    T_l2c: np.ndarray,
    K_eff: np.ndarray,
    min_range: float = 0.5,
    max_range: float = 30.0,
    radius: int = 1,
    alpha: float = 0.85,
) -> np.ndarray | None:
    """用 K_eff + D=0 将点云投影叠加到已去畸变的图像上。"""
    pts = pcd.xyz(pcd.read_pcd(cloud_path))
    if len(pts) == 0:
        return None
    h, w = rect_img.shape[:2]
    ex_rect = Extrinsic(T=T_l2c, K=K_eff, D=np.zeros(5), width=w, height=h)
    r = ex_overlay.project_cloud(pts, ex_rect)
    uv, rng = r["uv"], r["range"]
    sel = (rng >= min_range) & (rng <= max_range)
    sel &= (uv[:, 0] >= 0) & (uv[:, 0] < w) & (uv[:, 1] >= 0) & (uv[:, 1] < h)
    if not np.any(sel):
        return None
    vis_base = cv2.cvtColor(rect_img, cv2.COLOR_GRAY2BGR) if rect_img.ndim == 2 else rect_img
    return ex_overlay.render_points(vis_base, uv[sel], rng[sel], radius=radius, alpha=alpha)


def rectify_video(
    src_path: str,
    out_path: str,
    K: np.ndarray,
    D: np.ndarray,
    alpha: float = 0.0,
    keep_k: bool = False,
    crop: bool = False,
) -> tuple[int, tuple[int, int], np.ndarray, tuple[int, int, int, int]]:
    """逐帧对视频去畸变（映射表仅算一次），返回 (帧数, 输出尺寸(w,h), K_eff, roi)。"""
    cap = cv2.VideoCapture(src_path)
    if not cap.isOpened():
        raise SystemExit(f"打不开视频: {src_path}")
    fps = cap.get(cv2.CAP_PROP_FPS)
    if not fps or fps <= 0:
        fps = 25.0
    w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    if w <= 0 or h <= 0:
        ok, first = cap.read()
        if not ok or first is None:
            cap.release()
            raise SystemExit(f"读不出视频帧: {src_path}")
        h, w = first.shape[:2]
        cap.set(cv2.CAP_PROP_POS_FRAMES, 0)

    Knew, roi, mapx, mapy = build_maps(K, D, (w, h), alpha, keep_k)
    rx, ry, rw, rh = roi
    do_crop = crop and not keep_k and rw > 0 and rh > 0
    out_w, out_h = (rw, rh) if do_crop else (w, h)
    K_eff = Knew.copy()
    if do_crop:
        K_eff[0, 2] -= rx
        K_eff[1, 2] -= ry

    os.makedirs(os.path.dirname(os.path.abspath(out_path)) or ".", exist_ok=True)
    ext = os.path.splitext(out_path)[1].lower()
    fourcc = cv2.VideoWriter.fourcc(*("XVID" if ext == ".avi" else "mp4v"))
    writer = cv2.VideoWriter(out_path, fourcc, fps, (out_w, out_h))
    if not writer.isOpened():
        cap.release()
        raise SystemExit(f"无法创建输出视频: {out_path}")

    n_frames = 0
    try:
        while True:
            ok, frame = cap.read()
            if not ok or frame is None:
                break
            und = cv2.remap(frame, mapx, mapy, interpolation=cv2.INTER_LINEAR,
                            borderMode=cv2.BORDER_CONSTANT, borderValue=0)
            if do_crop:
                und = und[ry:ry + rh, rx:rx + rw]
            writer.write(und)
            n_frames += 1
    finally:
        writer.release()
        cap.release()

    return n_frames, (out_w, out_h), K_eff, roi


def save_rectified_intrinsics(
    out_path: str | Path,
    W: int,
    H: int,
    source_name: str,
    alpha: float,
    keep_k: bool,
    crop: bool,
    K_eff: np.ndarray,
) -> Path:
    p = Path(out_path)
    p.parent.mkdir(parents=True, exist_ok=True)
    with open(p, "w", encoding="utf-8", newline="\n") as f:
        f.write("# 矫正后图像对应的内参（python -m calib rectify 生成）\n")
        f.write("# 下游用它投影时必须配 D = [0,0,0,0,0]\n")
        f.write(f"image_width: {W}\nimage_height: {H}\n")
        f.write(f"source_intrinsics: {source_name}\n")
        f.write(f"alpha: {alpha}\nkeep_k: {str(keep_k).lower()}\ncrop: {str(crop).lower()}\n")
        f.write(f"K: {[float(v) for v in K_eff.ravel()]}\n")
        f.write("D: [0.0, 0.0, 0.0, 0.0, 0.0]\n")
    return p


def default_param_path() -> str:
    """优先使用 data/result/extrinsic.yaml（同时含内参与外参），不存在时回退 intrinsics.yaml。"""
    ext = ROOT / "data" / "result" / "extrinsic.yaml"
    if ext.exists():
        return str(ext)
    return str(ROOT / "data" / "result" / "intrinsics.yaml")


def main() -> int:
    ap = argparse.ArgumentParser(description="用内参/外参文件批量矫正图像或视频畸变（可选叠加点云）")
    ap.add_argument("--src", required=True, help="图像文件、视频文件或目录（目录默认递归扫描）")
    ap.add_argument("--out", required=True, help="输出文件或目录")
    ap.add_argument("--intrinsics", default=None,
                    help="内参 intrinsics.yaml 或外参 extrinsic.yaml（默认优先 data/result/extrinsic.yaml）")
    ap.add_argument("--extrinsic", default=None,
                    help="可选：显式指定 extrinsic.yaml（优先级高于 --intrinsics）")
    ap.add_argument("--out-intrinsics", default=str(ROOT / "data" / "result" / "intrinsics_rectified.yaml"),
                    help="输出矫正后等效内参 K_new 的路径（默认 data/result/intrinsics_rectified.yaml）")
    ap.add_argument("--alpha", type=float, default=0.0,
                    help="0=不留黑边（视野略窄），1=保留全部像素（留黑边）")
    ap.add_argument("--keep-k", action="store_true", help="保持 K 不变，只去除畸变")
    ap.add_argument("--crop", action="store_true", help="再按实际有效区域裁剪一次")
    ap.add_argument("--no-recursive", action="store_true", help="目录模式仅扫描顶层，不递归子目录")
    ap.add_argument("--overlay-cloud", action="store_true",
                    help="去畸变同时自动配对同目录 cloud.pcd / 同名 .pcd 并用 K_new+D=0 生成叠图")
    ap.add_argument("--cloud", default=None, help="单图模式下指定点云 .pcd（自动启用 --overlay-cloud）")
    ap.add_argument("--min-range", type=float, default=0.5, help="点云叠图最小距离（米）")
    ap.add_argument("--max-range", type=float, default=30.0, help="点云叠图最大距离（米）")
    ap.add_argument("--radius", type=int, default=1, help="点云叠图绘制半径（像素）")
    ap.add_argument("--overlay-alpha", type=float, default=0.85, help="点云叠图不透明度 0–1")
    ap.add_argument("--force", action="store_true", help="畸变系数为 0 时仍强行处理")
    args = ap.parse_args()

    param_path = args.extrinsic or args.intrinsics or default_param_path()
    K, D, W, H, meta = load_intrinsics(param_path)
    if is_identity_distortion(D) and not args.force:
        raise SystemExit(
            f"{param_path} 里的畸变系数全是 0——矫正等于什么都不做。\n"
            "  这份文件多半是占位/自测残留，不是真实标定结果。\n"
            "  先跑 python -m calib intrinsics 或 calib auto 标出真实 K、D；确认要空转就加 --force。")

    want_overlay = args.overlay_cloud or bool(args.cloud)
    ex_obj = extract_extrinsic(meta, K, D, W, H)
    if want_overlay and ex_obj is None:
        raise SystemExit(
            "--overlay-cloud / --cloud 需要外参 T_lidar_to_camera：\n"
            "  请把 extrinsic.yaml 传给 --extrinsic 或 --intrinsics。"
        )

    src = os.path.abspath(str(args.src))
    if not os.path.exists(src):
        raise SystemExit(f"找不到 {src}")

    # ---- 视频模式
    if os.path.isfile(src) and os.path.splitext(src)[1].lower() in VID_EXTS:
        n_frames, (out_w, out_h), K_eff, roi = rectify_video(
            src, args.out, K, D, alpha=args.alpha, keep_k=args.keep_k, crop=args.crop
        )
        hf0, vf0 = fov_of(K, (W, H))
        hf1, vf1 = fov_of(K_eff, (out_w, out_h))
        print(f"已矫正视频 {n_frames} 帧 ({out_w}x{out_h}) -> {args.out}")
        print(f"  视野: 水平 {hf0:.1f}° -> {hf1:.1f}°   垂直 {vf0:.1f}° -> {vf1:.1f}°")
        out_p = save_rectified_intrinsics(
            args.out_intrinsics, out_w, out_h, os.path.basename(param_path),
            args.alpha, args.keep_k, args.crop, K_eff,
        )
        print(f"已保存 K_new: {out_p}")
        return 0

    # ---- 图像 / 递归目录模式
    out_is_dir = os.path.isdir(src) or args.out.endswith(("/", "\\"))
    if os.path.isdir(src):
        file_pairs = collect_images(src, recursive=not args.no_recursive)
        if not file_pairs:
            raise SystemExit(f"{src} 下没有找到支持的图像文件")
    else:
        file_pairs = [(src, os.path.basename(src))]

    maps: tuple[np.ndarray, np.ndarray] | None = None
    Knew: np.ndarray | None = None
    roi: tuple[int, int, int, int] | None = None
    K_eff: np.ndarray | None = None
    out_w, out_h = W, H
    done = 0
    overlaid = 0

    for full_path, rel_path in file_pairs:
        img = cv2.imread(full_path, cv2.IMREAD_UNCHANGED)
        if img is None:
            print(f"  跳过（读不出）: {rel_path}")
            continue
        h, w = img.shape[:2]
        if maps is None or (w, h) != (W, H):
            if (w, h) != (W, H):
                print(f"  注意: {rel_path} 是 {w}x{h}，与标定记录的 {W}x{H} 不符，"
                      "按实际尺寸重算映射（K 需同比例缩放才是对的，建议先统一分辨率）")
            Knew, roi, mapx, mapy = build_maps(K, D, (w, h), args.alpha, args.keep_k)
            maps = (mapx, mapy)
            W, H = w, h
        else:
            mapx, mapy = maps

        assert Knew is not None and roi is not None
        out = cv2.remap(img, mapx, mapy, interpolation=cv2.INTER_LINEAR,
                        borderMode=cv2.BORDER_CONSTANT, borderValue=0)
        rx, ry, rw, rh = roi
        do_crop = args.crop and not args.keep_k and rw > 0 and rh > 0
        k_cur = Knew.copy()
        if do_crop:
            out = out[ry:ry + rh, rx:rx + rw]
            k_cur[0, 2] -= rx
            k_cur[1, 2] -= ry
        K_eff = k_cur
        out_h, out_w = out.shape[:2]

        dst = os.path.join(args.out, rel_path) if out_is_dir else args.out
        os.makedirs(os.path.dirname(os.path.abspath(dst)) or ".", exist_ok=True)
        cv2.imwrite(dst, out)
        done += 1

        if want_overlay and ex_obj is not None:
            cld = find_paired_pcd(full_path, args.cloud if not os.path.isdir(src) else None)
            if cld is not None:
                vis = overlay_on_rectified(
                    out, cld, ex_obj.T, k_cur,
                    min_range=args.min_range, max_range=args.max_range,
                    radius=args.radius, alpha=args.overlay_alpha,
                )
                if vis is not None:
                    stem, _ = os.path.splitext(dst)
                    ov_dst = stem + "_overlay.png"
                    cv2.imwrite(ov_dst, vis)
                    overlaid += 1

    if done == 0 or K_eff is None:
        raise SystemExit("没有成功处理任何图像")

    hf0, vf0 = fov_of(K, (W, H))
    hf1, vf1 = fov_of(K_eff, (out_w, out_h))
    print(f"已处理 {done} 张 -> {args.out}" + (f"（同步生成点云叠图 {overlaid} 张）" if want_overlay else ""))
    print(f"  原始 K: fx={K[0,0]:.2f} fy={K[1,1]:.2f} cx={K[0,2]:.2f} cy={K[1,2]:.2f}")
    print(f"  畸变 D: {np.round(D, 6)}")
    print(f"  矫正 K_new: fx={K_eff[0,0]:.2f} fy={K_eff[1,1]:.2f} "
          f"cx={K_eff[0,2]:.2f} cy={K_eff[1,2]:.2f} ({out_w}x{out_h})")
    print(f"  视野: 水平 {hf0:.1f}° -> {hf1:.1f}°   垂直 {vf0:.1f}° -> {vf1:.1f}°")
    if not args.keep_k and roi is not None:
        x, y, rw, rh = roi
        print(f"  有效区域: x={x}..{x+rw}  y={y}..{y+rh}（--crop 可裁到这个范围）")

    out_path = save_rectified_intrinsics(
        args.out_intrinsics, out_w, out_h, os.path.basename(param_path),
        args.alpha, args.keep_k, args.crop, K_eff,
    )
    print(f"\n已保存 K_new: {out_path}")
    print("  下游投影点云时请用这份 K + D=0（否则等于又矫正了一次）")
    return 0


if __name__ == "__main__":
    sys.exit(main())
