"""`python -m calib viz` 命令行入口（支持单帧与批量统一多帧看板 + 演示视频导出）。"""
from __future__ import annotations

import argparse
import glob
import os
import sys
from typing import Optional

import cv2
import numpy as np

from ..common import pcd
from ..common.artifacts import Extrinsic, load as load_extrinsic
from ..common.config import get_settings
from .colorize import colorize_points, write_ply
from .mesh import build_textured_mesh
from .overlay2d import build_overlay2d_data
from .video import export_orbit_video, export_sequence_video
from .viewer_html import extract_session_boards, pack_frame_payload, write_frame_js, write_viewer_site


def _build_frame(
    frame_id: str,
    image_path: str,
    cloud_path: str,
    ex: Extrinsic,
    out_dir: Optional[str],
    out_ply: Optional[str],
    *,
    min_range: float,
    max_range: float,
    z_buffer_tol: float,
    keep_uncolored: bool,
    coord: str,
    max_html_points: int,
    no_mesh: bool,
    no_2d: bool,
    mesh_width: int,
    mesh_height: int,
    jump_min_m: float,
) -> tuple[float, float]:
    """处理单帧：导出可选 PLY 与 frames/<frame_id>.js，返回 (z_min, range_max)。"""
    img = cv2.imread(image_path, cv2.IMREAD_COLOR)
    if img is None:
        raise SystemExit(f"读不出图像: {image_path}")
    d = pcd.read_pcd(cloud_path)
    xyz = pcd.xyz(d)
    inten = d["intensity"].astype(np.float32) if "intensity" in d else np.zeros(len(xyz), dtype=np.float32)

    cloud = colorize_points(
        xyz, inten, img, ex,
        min_range=min_range,
        max_range=max_range,
        z_buffer_tol=z_buffer_tol,
        keep_uncolored=keep_uncolored,
        coord=coord,
    )
    if out_ply:
        write_ply(out_ply, cloud.xyz, cloud.rgb, cloud.intensity)

    z_min, r_max = -1.2, 16.0
    if out_dir:
        mesh = None if no_mesh else build_textured_mesh(
            xyz, img, ex,
            grid_w=mesh_width,
            grid_h=mesh_height,
            min_range=min_range,
            max_range=max_range,
            jump_min_m=jump_min_m,
            coord=coord,
        )
        overlay2d = None
        if not no_2d and mesh is not None:
            overlay2d = build_overlay2d_data(
                xyz, inten, img, ex, mesh.depth_grid,
                min_range=min_range, max_range=max_range,
            )
        payload = pack_frame_payload(cloud, mesh=mesh, overlay2d=overlay2d, max_points=max_html_points)
        write_frame_js(out_dir, frame_id, payload)
        z_min, r_max = payload["zMin"], payload["rangeMax"]
        mesh_info = f", 网格 {payload['nTris']} 面" if payload["nTris"] else ""
        print(f"  [{frame_id}] 点云 {payload['nPts']} 点{mesh_info}", flush=True)
    else:
        print(f"  [{frame_id}] 输出 {len(cloud.xyz)} 点 -> {out_ply}", flush=True)
    return z_min, r_max


def main(argv: Optional[list[str]] = None) -> int:
    cfg = get_settings()
    default_ex = str(cfg.result_dir / "extrinsic.yaml")

    ap = argparse.ArgumentParser(description="多维点云可视化与统一多帧离线交互看板")
    ap.add_argument("--image", help="单帧模式：相机图像路径")
    ap.add_argument("--cloud", help="单帧模式：点云 .pcd 路径")
    ap.add_argument("--sessions", help="批量模式：会话目录（将全部 pose_XX 汇总到同一个 index.html 看板）")
    ap.add_argument("--extrinsic", default=default_ex, help="外参 extrinsic.yaml 路径（默认 data/result/extrinsic.yaml）")
    ap.add_argument("--boards-dir", help="可选：扫描该会话目录下全部标定板 3D 位姿线框")
    ap.add_argument("--board-cols", type=int, default=cfg.board_cols, help="标定板列数")
    ap.add_argument("--board-rows", type=int, default=cfg.board_rows, help="标定板行数")
    ap.add_argument("--square-mm", type=float, default=cfg.square_m * 1000.0, help="标定板方格边长 mm")
    ap.add_argument("--out-dir", help="看板输出目录（生成 index.html + style.css + app.js + frames/）")
    ap.add_argument("--out-ply", help="单帧模式：输出彩色 .ply 路径")
    ap.add_argument("--out-video", help="单独导出演示视频（.webm 或 .mp4）")
    ap.add_argument("--with-videos", action="store_true",
                    help="批量模式：同步生成浏览器原生 WebM 序列四宫格与 3D 旋转视频并内嵌看板")
    ap.add_argument("--video-mode", choices=("quad", "intensity", "range", "height", "edge"), default="quad",
                    help="序列视频内容模式（默认 quad 2×2 四宫格）")
    ap.add_argument("--video-fps", type=float, default=None, help="视频帧率")
    ap.add_argument("--no-ply", action="store_true", help="批量模式：跳过 .ply 导出")
    ap.add_argument("--no-html", action="store_true", help="批量模式：跳过统一 HTML 看板导出")
    ap.add_argument("--no-mesh", action="store_true", help="跳过 3D 高清贴图网格")
    ap.add_argument("--no-2d", action="store_true", help="跳过 2D 滑块对比与反查视图")
    ap.add_argument("--mesh-width", type=int, default=640, help="3D 网格水平分辨率（默认 640）")
    ap.add_argument("--mesh-height", type=int, default=360, help="3D 网格垂直分辨率（默认 360）")
    ap.add_argument("--jump-thresh", type=float, default=0.12, help="防拉丝深度跳变阈值（米，默认 0.12）")
    ap.add_argument("--min-range", type=float, default=0.3, help="最小距离（米，默认 0.3）")
    ap.add_argument("--max-range", type=float, default=30.0, help="最大距离（米，默认 30.0）")
    ap.add_argument("--z-buffer-tol", type=float, default=0.15, help="深度缓冲遮挡容差（米，默认 0.15）")
    ap.add_argument("--keep-uncolored", action="store_true", help="保留相机视野外/被遮挡的点（灰度）")
    ap.add_argument("--coord", choices=("lidar", "camera"), default="lidar", help="输出坐标系（默认 lidar）")
    ap.add_argument("--max-html-points", type=int, default=250000, help="单帧点云上限（默认 250000）")
    args = ap.parse_args(argv)

    ex = load_extrinsic(args.extrinsic)

    if args.sessions:
        out_dir = args.out_dir or os.path.join(args.sessions, "viewer")
        poses = sorted(p for p in glob.glob(os.path.join(args.sessions, "pose_*")) if os.path.isdir(p))
        if not poses:
            raise SystemExit(f"未在 {args.sessions} 下找到 pose_* 目录")

        if args.out_video:
            export_sequence_video(
                args.sessions, ex, args.out_video,
                mode=args.video_mode, fps=args.video_fps or 4.0,
                min_range=args.min_range, max_range=args.max_range,
            )
            if args.no_ply and args.no_html:
                return 0

        boards = None if args.no_html else extract_session_boards(
            args.boards_dir or args.sessions, ex,
            cols=args.board_cols, rows=args.board_rows, square_mm=args.square_mm,
        )

        frame_entries: list[dict[str, str]] = []
        z_floor, max_r = -1.2, 16.0
        first_pair: Optional[tuple[str, str]] = None

        print(f"开始批量构建 {len(poses)} 个位姿 -> {out_dir}")
        for idx, pdir in enumerate(poses):
            name = os.path.basename(pdir)
            img_p = os.path.join(pdir, "image.jpg")
            pcd_p = os.path.join(pdir, "cloud.pcd")
            if not (os.path.exists(img_p) and os.path.exists(pcd_p)):
                continue
            if first_pair is None:
                first_pair = (img_p, pcd_p)
            ply_p = None if args.no_ply else os.path.join(out_dir, "ply", f"{name}.ply")
            zf, mr = _build_frame(
                name, img_p, pcd_p, ex,
                None if args.no_html else out_dir,
                ply_p,
                min_range=args.min_range,
                max_range=args.max_range,
                z_buffer_tol=args.z_buffer_tol,
                keep_uncolored=args.keep_uncolored,
                coord=args.coord,
                max_html_points=args.max_html_points,
                no_mesh=args.no_mesh,
                no_2d=args.no_2d,
                mesh_width=args.mesh_width,
                mesh_height=args.mesh_height,
                jump_min_m=args.jump_thresh,
            )
            if idx == 0:
                z_floor, max_r = zf, min(max(mr, 12.0), 24.0)
            frame_entries.append({"id": name, "label": name, "script": f"frames/{name}.js"})

        videos: list[dict[str, str]] = []
        if args.with_videos and not args.no_html:
            vid_dir = os.path.join(out_dir, "videos")
            os.makedirs(vid_dir, exist_ok=True)
            seq_vid = os.path.join(vid_dir, f"sequence_{args.video_mode}.webm")
            export_sequence_video(
                args.sessions, ex, seq_vid,
                mode=args.video_mode, fps=args.video_fps or 4.0,
                min_range=args.min_range, max_range=args.max_range,
            )
            videos.append({"label": f"全序列四宫格 ({len(frame_entries)} 帧)", "src": f"videos/sequence_{args.video_mode}.webm"})
            if first_pair is not None:
                orb_vid = os.path.join(vid_dir, "orbit_3d.webm")
                export_orbit_video(
                    first_pair[0], first_pair[1], ex, orb_vid,
                    fps=30.0, min_range=args.min_range, max_range=args.max_range,
                )
                videos.append({"label": "3D 真彩点云旋转", "src": "videos/orbit_3d.webm"})

        if not args.no_html:
            sess_name = os.path.basename(os.path.abspath(args.sessions))
            index_html = write_viewer_site(
                out_dir, ex, frame_entries,
                boards=boards, videos=videos,
                title=f"{sess_name} · 真彩 3D 与标定看板 ({len(frame_entries)} 帧)",
                coord=args.coord, z_floor=z_floor, max_range_grid=max_r,
            )
            print(f"已生成统一多帧看板: {index_html}")
        return 0

    if not (args.image and args.cloud):
        ap.error("单帧模式请指定 --image 与 --cloud，或批量模式指定 --sessions")
    if not (args.out_dir or args.out_ply or args.out_video):
        ap.error("请至少指定 --out-dir、--out-ply 或 --out-video")

    pose_name = str(os.path.basename(os.path.dirname(os.path.abspath(args.image))) or "scene")
    boards = None
    if args.boards_dir and args.out_dir:
        boards = extract_session_boards(
            args.boards_dir, ex,
            cols=args.board_cols, rows=args.board_rows, square_mm=args.square_mm,
        )

    if args.out_dir or args.out_ply:
        zf, mr = _build_frame(
            pose_name, args.image, args.cloud, ex,
            args.out_dir, args.out_ply,
            min_range=args.min_range,
            max_range=args.max_range,
            z_buffer_tol=args.z_buffer_tol,
            keep_uncolored=args.keep_uncolored,
            coord=args.coord,
            max_html_points=args.max_html_points,
            no_mesh=args.no_mesh,
            no_2d=args.no_2d,
            mesh_width=args.mesh_width,
            mesh_height=args.mesh_height,
            jump_min_m=args.jump_thresh,
        )
        if args.out_dir:
            index_html = write_viewer_site(
                args.out_dir, ex,
                [{"id": pose_name, "label": pose_name, "script": f"frames/{pose_name}.js"}],
                boards=boards,
                title=f"{pose_name} · 真彩 3D 与标定看板",
                coord=args.coord, z_floor=zf, max_range_grid=min(max(mr, 12.0), 24.0),
            )
            print(f"已生成看板: {index_html}")

    if args.out_video:
        export_orbit_video(
            args.image, args.cloud, ex, args.out_video,
            fps=args.video_fps or 30.0,
            min_range=args.min_range,
            max_range=args.max_range,
        )
    return 0


if __name__ == "__main__":
    sys.exit(main())
