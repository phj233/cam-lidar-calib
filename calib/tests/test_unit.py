"""单元测试套件（兼容 unittest 与 pytest）：覆盖 config / extract / overlay / lookup / import_raw / collect。

    python -m calib test-unit
    python -m unittest calib.tests.test_unit -v
"""
from __future__ import annotations

import json
import os
from pathlib import Path
import sys
import tempfile
import unittest
from unittest import mock

import cv2
import numpy as np

from ..camera import intrinsics, rectify
from ..capture import auto, collect, import_raw, preview
from ..common import config, pcd
from ..common.artifacts import Extrinsic, save as save_extrinsic
from ..extrinsic import extract, lookup, overlay, synth


def _make_sample_pcd(path: str | Path, pts: np.ndarray) -> None:
    n = len(pts)
    pcd.write_pcd(
        str(path),
        {
            "x": pts[:, 0].astype(np.float32),
            "y": pts[:, 1].astype(np.float32),
            "z": pts[:, 2].astype(np.float32),
            "intensity": np.full(n, 50.0, np.float32),
        },
        sizes={"x": 4, "y": 4, "z": 4, "intensity": 4},
        types={"x": "F", "y": "F", "z": "F", "intensity": "F"},
    )


class TestConfig(unittest.TestCase):
    def test_defaults_and_empty_env_override(self):
        with mock.patch.object(config, "_ENV", {"CAM_PASS": "from_dotenv", "BOARD_COLS": "7"}):
            with mock.patch.dict(os.environ, {"CAM_PASS": ""}, clear=True):
                s = config.Settings()
                # 显式空环境变量不应回退到 .env
                self.assertEqual(s.cam_pass, "")
                # 未设环境变量时回退到 .env
                self.assertEqual(s.board_cols, 7)
                # .env 与环境变量均未设时使用与 .env.example 一致的默认值 6x8
                self.assertEqual(s.board_rows, 8)
                self.assertAlmostEqual(s.square_m, 0.1)

        with mock.patch.object(config, "_ENV", {}):
            with mock.patch.dict(os.environ, {}, clear=True):
                s = config.Settings()
                self.assertEqual((s.board_cols, s.board_rows), (6, 8))

    def test_rtsp_url_escapes_credentials(self):
        s = config.Settings(
            cam_ip="192.168.1.107",
            cam_rtsp_port=554,
            cam_user="admin@lab",
            cam_pass="p@ss:w/rd#1%",
            cam_channel=1,
        )
        url = s.rtsp_url
        self.assertIn("admin%40lab:p%40ss%3Aw%2Frd%231%25@192.168.1.107:554", url)

    def test_host_ip_auto_detect_when_blank(self):
        with mock.patch.object(config, "_ENV", {}), \
             mock.patch.dict(os.environ, {}, clear=True), \
             mock.patch.object(config, "detect_host_ip", return_value="192.168.1.50"):
            s = config.Settings()
            self.assertEqual(s.host_ip, "192.168.1.50")

    def test_extrinsic_schema_v1(self):
        from ..common import artifacts
        self.assertEqual(artifacts.SCHEMA, "v1")
        ex = Extrinsic(T=synth.gt_transform(), K=synth.make_K(), D=np.zeros(5))
        d = ex.to_dict()
        self.assertEqual(d["schema"], "v1")
        ex2 = Extrinsic.from_dict(d)
        np.testing.assert_allclose(ex2.T, ex.T)


class TestExtractVectorized(unittest.TestCase):
    def test_points_in_convex_polygon_matches_opencv(self):
        rng = np.random.default_rng(42)
        hull_ccw = np.array([[100, 100], [400, 120], [380, 350], [120, 320]], dtype=np.float32)
        hull_cw = hull_ccw[::-1].copy()
        pts = rng.uniform(0, 500, size=(500, 2)).astype(np.float32)
        # 加入顶点与边中点
        edge_mids = 0.5 * (hull_ccw + np.roll(hull_ccw, -1, axis=0))
        pts = np.vstack([pts, hull_ccw, edge_mids])

        expected = np.array([
            cv2.pointPolygonTest(hull_ccw, (float(p[0]), float(p[1])), False) >= 0
            for p in pts
        ])
        got_ccw = extract._points_in_convex_polygon(pts, hull_ccw)
        got_cw = extract._points_in_convex_polygon(pts, hull_cw)
        np.testing.assert_array_equal(got_ccw, expected)
        np.testing.assert_array_equal(got_cw, expected)

    def test_points_in_convex_polygon_empty_and_degenerate(self):
        hull = np.array([[0, 0], [10, 0], [5, 10]], dtype=np.float32)
        self.assertEqual(len(extract._points_in_convex_polygon(np.zeros((0, 2)), hull)), 0)
        pts = np.array([[1.0, 1.0], [2.0, 2.0]])
        np.testing.assert_array_equal(
            extract._points_in_convex_polygon(pts, hull[:2]),
            np.array([False, False]),
        )


class TestOverlay(unittest.TestCase):
    def test_render_points_basic_and_near_occlusion(self):
        img = np.zeros((100, 120, 3), dtype=np.uint8)
        # 空点云直接返回原图副本
        out_empty = overlay.render_points(img, np.zeros((0, 2)), np.zeros((0,)), radius=1)
        np.testing.assert_array_equal(out_empty, img)

        # 两个点投到同一像素，近点应覆盖远点（COLORMAP_JET: 0 -> 蓝, 255 -> 红）
        uv = np.array([[50.0, 50.0], [50.0, 50.0], [0.0, 0.0], [119.0, 99.0]])
        rng = np.array([20.0, 2.0, 5.0, 15.0])
        out = overlay.render_points(img, uv, rng, radius=1, alpha=1.0)
        # (50, 50) 应为近点（t=0 -> JET 蓝色 BGR 约 (128, 0, 0)），B 通道显著大于 R 通道
        b, g, r = [int(x) for x in out[50, 50]]
        self.assertGreater(b, r)
        # 邻域像素 (51, 50) 也应被 radius=1 涂上
        self.assertTrue(out[50, 51].any())
        # 边界点不应越界崩溃
        self.assertTrue(out[0, 0].any())
        self.assertTrue(out[99, 119].any())


class TestLookup(unittest.TestCase):
    def test_lookup_pixel_and_box(self):
        K = synth.make_K()
        T_gt = synth.gt_transform()
        ex = Extrinsic(T=T_gt, K=K, D=np.zeros(5), width=1920, height=1080)

        # 构造相机前方 z=4m 的网格点，变到雷达系
        xs, ys = np.meshgrid(np.linspace(-0.5, 0.5, 11), np.linspace(-0.5, 0.5, 11))
        Pc = np.stack([xs.ravel(), ys.ravel(), np.full(xs.size, 4.0)], axis=-1)
        R_inv = ex.R.T
        Pl = (Pc - ex.t) @ R_inv.T

        idx = lookup.build_index(ex, Pl)
        # 光心像素 (cx, cy) 对应 (0, 0, 4.0)
        cx, cy = float(K[0, 2]), float(K[1, 2])
        res = lookup.lookup_pixel(idx, ex, cx, cy, radius_px=8.0)
        self.assertTrue(res["found"])
        self.assertAlmostEqual(res["range_m"], 4.0, places=2)
        self.assertLess(res["angle_to_ray_deg"], 0.1)

        # 远离所有点的像素应返回 found=False
        miss = lookup.lookup_pixel(idx, ex, 10.0, 10.0, radius_px=2.0)
        self.assertFalse(miss["found"])

        # 框选中心区域应命中多个点
        box_res = lookup.lookup_box(idx, (cx - 150, cy - 150, cx + 150, cy + 150))
        self.assertTrue(box_res["found"])
        self.assertGreater(box_res["n_points"], 5)
        self.assertAlmostEqual(box_res["range_m"]["median"], 4.0, places=1)


class TestImportRaw(unittest.TestCase):
    def test_key_and_pairing(self):
        self.assertEqual(import_raw.key_of("dir/snap_07.jpg"), "000007")
        self.assertEqual(import_raw.key_of("dir/cloud_7.pcd"), "000007")
        self.assertEqual(import_raw.key_of("dir/PoseA.jpg"), "posea")

        imgs = ["a_01.jpg", "a_02.jpg", "a_03.jpg"]
        clouds = ["c_2.pcd", "c_1.pcd", "c_9.pcd"]
        pairs, orphan = import_raw.pair_by_name(imgs, clouds)
        self.assertEqual(pairs, [("a_01.jpg", "c_1.pcd"), ("a_02.jpg", "c_2.pcd")])
        self.assertEqual(orphan, ["c_9.pcd"])

        pairs_ord, orphan_ord = import_raw.pair_by_order(imgs[:2], clouds)
        self.assertEqual(len(pairs_ord), 2)
        self.assertEqual(orphan_ord, ["c_9.pcd"])

    def test_check_pcd_formats(self):
        with tempfile.TemporaryDirectory() as td:
            good_path = Path(td) / "good.pcd"
            _make_sample_pcd(good_path, np.array([[1.0, 2.0, 3.0]], dtype=np.float32))
            ok, kind = import_raw.check_pcd(str(good_path))
            self.assertTrue(ok)
            self.assertEqual(kind, "binary")

            comp_path = Path(td) / "comp.pcd"
            comp_path.write_text(
                "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\n"
                "COUNT 1 1 1\nWIDTH 1\nHEIGHT 1\nPOINTS 1\nDATA binary_compressed\n",
                encoding="ascii",
            )
            ok2, msg2 = import_raw.check_pcd(str(comp_path))
            self.assertFalse(ok2)
            self.assertIn("binary_compressed", msg2)

            bad_path = Path(td) / "bad.pcd"
            bad_path.write_text("FIELDS x y\nDATA ascii\n", encoding="ascii")
            ok3, msg3 = import_raw.check_pcd(str(bad_path))
            self.assertFalse(ok3)
            self.assertIn("缺 z", msg3)


class TestCollect(unittest.TestCase):
    def test_next_pose_name_and_cmd(self):
        with tempfile.TemporaryDirectory() as td:
            self.assertEqual(collect.next_pose_name(td), "pose_00")
            (Path(td) / "pose_00").mkdir()
            (Path(td) / "pose_02").mkdir()
            (Path(td) / "other").mkdir()
            self.assertEqual(collect.next_pose_name(td), "pose_03")

        cmd_dur = collect.build_livox_cmd(
            "livox_capture.exe", "out.pcd", "192.168.1.12", "192.168.1.99", duration=2.5
        )
        self.assertIn("--duration", cmd_dur)
        self.assertNotIn("--frames", cmd_dur)

        cmd_frm = collect.build_livox_cmd(
            "livox_capture.exe", "out.pcd", "192.168.1.12", "", duration=None, frames=15
        )
        self.assertIn("--frames", cmd_frm)
        self.assertNotIn("--lidar-ip", cmd_frm)

    def test_collect_session_dry_run_and_mocked_capture(self):
        s = config.Settings(board_cols=6, board_rows=8, square_m=0.1)
        with tempfile.TemporaryDirectory() as td:
            dry = collect.collect_session(s, td, dry_run=True)
            self.assertTrue(dry["ok"])
            self.assertTrue(dry["dry_run"])
            self.assertFalse(Path(dry["pose_dir"]).exists())

            fake_exe = Path(td) / "livox_capture.exe"
            fake_exe.write_bytes(b"")

            # 生成一张可检出 6x8 棋盘的测试图
            board = np.full((8 * 60, 6 * 60), 255, dtype=np.uint8)
            for r in range(8):
                for c in range(6):
                    if (r + c) % 2 == 0:
                        board[r * 60:(r + 1) * 60, c * 60:(c + 1) * 60] = 0
            canvas = np.full((640, 800), 180, dtype=np.uint8)
            canvas[80:80 + board.shape[0], 220:220 + board.shape[1]] = board

            def fake_snap(_cfg, out_path):
                cv2.imwrite(out_path, canvas)
                return out_path

            def fake_lidar(cmd, _timeout):
                out_idx = cmd.index("--out") + 1
                _make_sample_pcd(cmd[out_idx], np.ones((25, 3), dtype=np.float32))
                return 0, "ok", ""

            sessions = Path(td) / "sessions"
            with mock.patch.object(collect.cam, "snapshot", side_effect=fake_snap), \
                 mock.patch.object(collect, "_run_lidar", side_effect=fake_lidar):
                res = collect.collect_session(s, sessions, livox_exe=fake_exe)

            self.assertTrue(res["ok"])
            self.assertEqual(res["n_points"], 25)
            self.assertTrue(res["board_detected"])
            meta_path = Path(res["pose_dir"]) / "meta.json"
            self.assertTrue(meta_path.exists())
            meta = json.loads(meta_path.read_text(encoding="utf-8"))
            self.assertTrue(meta["board_detected"])

            # 失败时应自动清理半成品目录
            def fail_lidar(_cmd, _timeout):
                return 3, "", "no lidar"

            with mock.patch.object(collect.cam, "snapshot", side_effect=fake_snap), \
                 mock.patch.object(collect, "_run_lidar", side_effect=fail_lidar):
                res_fail = collect.collect_session(s, sessions, livox_exe=fake_exe)
            self.assertFalse(res_fail["ok"])
            self.assertFalse(Path(res_fail["pose_dir"]).exists())


class TestBoardOrientations(unittest.TestCase):
    def test_6x8_and_8x6_mixed_intrinsics_and_pnp(self):
        from scipy.spatial.transform import Rotation

        w, h = 1280, 720
        fx_true = 1380.0
        K_true = np.array([[fx_true, 0.0, (w - 1) / 2],
                           [0.0, fx_true, (h - 1) / 2],
                           [0.0, 0.0, 1.0]], dtype=np.float64)
        cols, rows, sq = 6, 8, 0.10
        board = np.full((rows * 80, cols * 80), 255, dtype=np.uint8)
        for r in range(rows):
            for c in range(cols):
                if (r + c) % 2 == 0:
                    board[r * 80:(r + 1) * 80, c * 80:(c + 1) * 80] = 0

        half_w, half_h = cols * sq / 2, rows * sq / 2
        board_m = np.array([[-half_w, -half_h, 0.0], [half_w, -half_h, 0.0],
                            [half_w, half_h, 0.0], [-half_w, half_h, 0.0]], dtype=np.float32)
        board_px = np.array([[0, 0], [cols * 80, 0],
                             [cols * 80, rows * 80], [0, rows * 80]], dtype=np.float32)

        rng = np.random.default_rng(77)
        angles = (0.0, 90.0, 180.0, -90.0)
        with tempfile.TemporaryDirectory() as td:
            paths = []
            tries = 0
            while len(paths) < 12 and tries < 2000:
                tries += 1
                az, el = rng.uniform(-14, 14), rng.uniform(-9, 9)
                dist = rng.uniform(2.0, 3.6)
                d = synth.look_direction(az, el)
                z_rot = angles[len(paths) % len(angles)] + rng.uniform(-12, 12)
                R = (synth.board_basis(d)
                     @ Rotation.from_euler("xy", [rng.uniform(-25, 25), rng.uniform(-25, 25)],
                                           degrees=True).as_matrix()
                     @ Rotation.from_euler("z", z_rot, degrees=True).as_matrix())
                t = d * dist
                rvec, _ = cv2.Rodrigues(R)
                img_pts, _ = cv2.projectPoints(board_m.reshape(-1, 1, 3), rvec, t, K_true, None)
                img_pts = img_pts.reshape(-1, 2).astype(np.float32)
                if (img_pts.min(0) < 30).any() or (img_pts[:, 0].max() > w - 30) \
                   or (img_pts[:, 1].max() > h - 30):
                    continue
                Hm = cv2.getPerspectiveTransform(board_px, img_pts)
                canvas = cv2.warpPerspective(board, Hm, (w, h), flags=cv2.INTER_LINEAR,
                                             borderValue=(127, 127, 127))
                canvas = cv2.GaussianBlur(canvas, (3, 3), 0.7)
                p = os.path.join(td, f"mix_{len(paths):02d}.png")
                cv2.imwrite(p, canvas)
                paths.append(p)

            self.assertEqual(len(paths), 12)
            # 配置写 6x8 或 8x6 都应完整检出并准确标定
            for cfg_c, cfg_r in ((6, 8), (8, 6)):
                res = intrinsics.calibrate(paths, cfg_c, cfg_r, sq, verbose=False)
                self.assertEqual(res["n_images"], 12)
                self.assertLess(res["rms_px"], 0.4)
                self.assertLess(abs(res["K"][0, 0] - fx_true) / fx_true, 0.01)

                # 外参 PnP 对 0°/90°/180°/-90° 均应准确通过
                for p in paths[:4]:
                    g = cv2.imread(p, cv2.IMREAD_GRAYSCALE)
                    assert g is not None
                    pose = extract._board_pose(g, K_true, np.zeros(5), cfg_c, cfg_r, sq)
                    self.assertIsNotNone(pose)
                    assert pose is not None
                    self.assertLess(pose[0], 0.5)

    def test_find_images_recursive_sessions(self):
        with tempfile.TemporaryDirectory() as td:
            p0 = Path(td) / "pose_00" / "image.jpg"
            p1 = Path(td) / "pose_01" / "image.png"
            p0.parent.mkdir()
            p1.parent.mkdir()
            p0.write_bytes(b"")
            p1.write_bytes(b"")
            (Path(td) / "pose_00" / "cloud.pcd").write_bytes(b"")
            found = intrinsics.find_images(td)
            self.assertEqual(found, sorted([str(p0), str(p1)]))
            self.assertEqual(intrinsics._display_name(str(p0), True), "pose_00/image.jpg")


class TestAuto(unittest.TestCase):
    @staticmethod
    def _make_board_canvas(w: int = 800, h: int = 640, x0: int = 220, y0: int = 80,
                           sq: int = 60, cols: int = 6, rows: int = 8) -> np.ndarray:
        canvas = np.full((h, w), 140, dtype=np.uint8)
        for r in range(rows):
            for c in range(cols):
                val = 20 if (r + c) % 2 == 0 else 235
                canvas[y0 + r * sq:y0 + (r + 1) * sq, x0 + c * sq:x0 + (c + 1) * sq] = val
        return cv2.GaussianBlur(canvas, (3, 3), 0.8)

    def test_zone_of_and_coverage(self):
        sz = (1920, 1080)
        self.assertEqual(auto.zone_of((200, 150), sz), "左上")
        self.assertEqual(auto.zone_of((1700, 150), sz), "右上")
        self.assertEqual(auto.zone_of((960, 540), sz), "中心")
        self.assertEqual(auto.zone_of((640, 480), sz), "左上")   # nx=0.33 不再误归中心
        self.assertEqual(auto.zone_of((1280, 600), sz), "右下")  # nx=0.67 不再误归中心
        self.assertEqual(auto.zone_of((200, 900), sz), "左下")
        self.assertEqual(auto.zone_of((1700, 900), sz), "右下")
        txt = auto.format_coverage({"左上": 1, "中心": 2})
        self.assertIn("左上✓(1)", txt)
        self.assertIn("中心✓(2)", txt)
        self.assertIn("右下·(0)", txt)

    def test_board_sharpness_catches_directional_motion_blur(self):
        sharp = self._make_board_canvas()
        ok, corners, _, _ = intrinsics.detect_board(sharp, 6, 8)
        self.assertTrue(ok)
        s_sharp = auto.board_sharpness(sharp, corners)
        self.assertGreater(s_sharp, 4.0)

        # 水平、垂直、斜向 15px 运动拖影以及重度虚焦均应被拦下 (< 2.0)
        k_h = np.full((1, 15), 1.0 / 15.0, dtype=np.float32)
        k_v = np.full((15, 1), 1.0 / 15.0, dtype=np.float32)
        k_d = np.asarray(np.eye(15, dtype=np.float32) / 15.0, dtype=np.float32)
        blur_h = cv2.filter2D(sharp, -1, k_h)
        blur_v = cv2.filter2D(sharp, -1, k_v)
        blur_d = cv2.filter2D(sharp, -1, k_d)
        defocus = cv2.GaussianBlur(sharp, (13, 13), 4.0)
        for blurred in (blur_h, blur_v, blur_d, defocus):
            self.assertLess(auto.board_sharpness(blurred, corners), 2.0)

    def test_corners_shift_order_invariant(self):
        pts = np.array([[100, 100], [300, 100], [300, 260], [100, 260], [200, 180]], np.float32)
        self.assertAlmostEqual(auto.corners_shift_px(pts, pts[::-1]), 0.0, places=4)
        shifted = pts + np.array([6.0, 8.0], np.float32)  # 欧氏距离 10.0 px
        self.assertAlmostEqual(auto.corners_shift_px(pts, shifted), 10.0, places=3)

    def test_auto_capture_drops_empty_and_duplicates(self):
        s = config.Settings(board_cols=6, board_rows=8, square_m=0.1)
        with tempfile.TemporaryDirectory() as td:
            sdir = Path(td) / "sessions"
            seq = [
                (False, None),
                (True, (300.0, 200.0)),
                (True, (305.0, 204.0)),
                (True, (960.0, 540.0)),
                (True, (1650.0, 900.0)),
            ]
            call_idx = {"i": 0}

            def fake_collect(**kwargs):
                i = call_idx["i"]
                call_idx["i"] += 1
                detected, center = seq[i]
                pdir = Path(kwargs["sessions_dir"]) / f"pose_{i:02d}"
                pdir.mkdir(parents=True, exist_ok=True)
                (pdir / "image.jpg").write_bytes(b"img")
                (pdir / "cloud.pcd").write_bytes(b"pcd")
                return {
                    "ok": True,
                    "pose_dir": str(pdir),
                    "image_path": str(pdir / "image.jpg"),
                    "cloud_path": str(pdir / "cloud.pcd"),
                    "image_size": (1920, 1080),
                    "n_points": 1000,
                    "board_detected": detected,
                    "board_orient": (6, 8) if detected else None,
                    "board_center": center,
                    "board_corners": None,
                }

            with mock.patch.object(auto.collect, "collect_session", side_effect=fake_collect):
                res = auto.run_auto_capture(
                    s=s,
                    sessions_dir=sdir,
                    target=3,
                    mode="timer",
                    interval=0.0,
                    duration=0.5,
                    min_move_px=35.0,
                    max_drift_px=0.0,
                    min_sharpness=0.0,
                    beep=False,
                    sleep_fn=lambda _t: None,
                )

            self.assertEqual(res["n_valid"], 3)
            self.assertEqual(res["dropped_empty"], 1)
            self.assertEqual(res["dropped_duplicate"], 1)
            self.assertEqual(res["stopped_by"], "target")
            self.assertEqual(res["zone_counts"]["左上"], 1)
            self.assertEqual(res["zone_counts"]["中心"], 1)
            self.assertEqual(res["zone_counts"]["右下"], 1)
            remaining = sorted(d.name for d in sdir.iterdir() if d.is_dir())
            self.assertEqual(remaining, ["pose_01", "pose_03", "pose_04"])

    def test_auto_capture_still_mode_blur_and_drift_gates(self):
        s = config.Settings(board_cols=6, board_rows=8, square_m=0.1)
        sharp_a = self._make_board_canvas(x0=180, y0=80)
        sharp_a_micro = self._make_board_canvas(x0=188, y0=84)   # 手持微晃 ~8.9 px <= 15 px（应放行）
        sharp_a_big_drift = self._make_board_canvas(x0=230, y0=80)  # 大幅晃动 50 px > 15 px（应丢弃）
        blur_a = cv2.filter2D(sharp_a, -1, np.full((1, 15), 1.0 / 15.0, dtype=np.float32))  # 拖影（应丢弃）

        ok_a, corners_a, _, _ = intrinsics.detect_board(sharp_a, 6, 8)
        self.assertTrue(ok_a)

        # 监测队列：
        # 1) 静稳触发第 1 次：2 帧 sharp_a 稳定 -> 触发 collect 1（返回拖影图 -> 丢弃）
        # 2) 静稳触发第 2 次：2 帧 sharp_a 稳定 -> 触发 collect 2（采后返回 sharp_a_big_drift -> 晃动丢弃）
        # 3) 静稳触发第 3 次：2 帧 sharp_a 稳定 -> 触发 collect 3（采后返回 sharp_a_micro -> 放行）
        grab_queue = iter([
            sharp_a, sharp_a,                      # poll 1 -> ready
            sharp_a, sharp_a,                      # poll 2 -> ready
            sharp_a_big_drift,                     # after-check 2 -> drift > 15 -> drop
            sharp_a, sharp_a,                      # poll 3 -> ready
            sharp_a_micro,                         # after-check 3 -> drift ~9 px <= 15 -> pass
        ])

        collect_imgs = [blur_a, sharp_a, sharp_a]
        idx = {"i": 0}

        with tempfile.TemporaryDirectory() as td:
            sdir = Path(td) / "sessions"

            def fake_collect(**kwargs):
                i = idx["i"]
                idx["i"] += 1
                pdir = Path(kwargs["sessions_dir"]) / f"pose_{i:02d}"
                pdir.mkdir(parents=True, exist_ok=True)
                img_p = pdir / "image.jpg"
                cv2.imwrite(str(img_p), collect_imgs[i])
                (pdir / "cloud.pcd").write_bytes(b"pcd")
                mean_xy = corners_a.mean(axis=0)
                return {
                    "ok": True,
                    "pose_dir": str(pdir),
                    "image_path": str(img_p),
                    "cloud_path": str(pdir / "cloud.pcd"),
                    "image_size": (800, 640),
                    "n_points": 800,
                    "board_detected": True,
                    "board_orient": (6, 8),
                    "board_center": (float(mean_xy[0]), float(mean_xy[1])),
                    "board_corners": corners_a,
                }

            with mock.patch.object(auto.collect, "collect_session", side_effect=fake_collect):
                res = auto.run_auto_capture(
                    s=s,
                    sessions_dir=sdir,
                    target=1,
                    mode="still",
                    poll_interval=0.0,
                    duration=0.5,
                    still_px=12.0,
                    still_sec=0.0,
                    max_drift_px=15.0,
                    min_sharpness=2.0,
                    beep=False,
                    grab_gray_fn=lambda _cfg: next(grab_queue),
                    sleep_fn=lambda _t: None,
                )

            self.assertEqual(res["n_valid"], 1)
            self.assertEqual(res["dropped_blur"], 1)
            self.assertEqual(res["dropped_drift"], 1)
            remaining = sorted(d.name for d in sdir.iterdir() if d.is_dir())
            self.assertEqual(remaining, ["pose_02"])

    def test_auto_capture_resume_and_interrupt(self):
        s = config.Settings(board_cols=6, board_rows=8, square_m=0.1)
        with tempfile.TemporaryDirectory() as td:
            sdir = Path(td) / "sessions"
            existing = sdir / "pose_00"
            existing.mkdir(parents=True)
            (existing / "image.jpg").write_bytes(b"img")
            (existing / "cloud.pcd").write_bytes(b"pcd")

            def raise_interrupt(**_kwargs):
                raise KeyboardInterrupt()

            with mock.patch.object(auto.collect, "collect_session", side_effect=raise_interrupt):
                res = auto.run_auto_capture(
                    s=s,
                    sessions_dir=sdir,
                    target=5,
                    mode="timer",
                    interval=0.0,
                    resume=True,
                    beep=False,
                    sleep_fn=lambda _t: None,
                )

            self.assertEqual(res["stopped_by"], "interrupt")
            self.assertEqual(res["n_valid"], 1)


class TestPreview(unittest.TestCase):
    def test_parse_band_and_lidar_band_check(self):
        self.assertEqual(preview.parse_band("0.20,0.75"), (0.20, 0.75))
        self.assertIsNone(preview.parse_band("off"))
        self.assertTrue(preview.is_in_lidar_band((960.0, 540.0), (1920, 1080), (0.20, 0.75)))
        self.assertFalse(preview.is_in_lidar_band((960.0, 100.0), (1920, 1080), (0.20, 0.75)))

    def test_preview_server_http_endpoints(self):
        import urllib.request

        img = TestAuto._make_board_canvas()
        ok, corners, _, _ = intrinsics.detect_board(img, 6, 8)
        self.assertTrue(ok)

        with preview.PreviewServer(port=0, host="127.0.0.1", target=26) as srv:
            srv.update(
                img=img,
                corners=corners,
                status_text="已停稳，开始采集！",
                level="ok",
                n_valid=3,
                target=26,
                zone_counts={"左上": 1, "中心": 2},
                sharpness=8.4,
                drift_px=5.2,
                center=(400.0, 320.0),
            )
            base = f"http://127.0.0.1:{srv.port}"
            with urllib.request.urlopen(f"{base}/", timeout=5) as r:
                html = r.read().decode("utf-8")
                self.assertIn("/stream.mjpg", html)
                self.assertIn("/status.json", html)

            with urllib.request.urlopen(f"{base}/status.json", timeout=5) as r:
                st = json.loads(r.read().decode("utf-8"))
                self.assertEqual(st["n_valid"], 3)
                self.assertEqual(st["target"], 26)
                self.assertEqual(st["level"], "ok")
                self.assertTrue(st["in_lidar_band"])
                self.assertAlmostEqual(st["sharpness"], 8.4, places=1)

            with urllib.request.urlopen(f"{base}/frame.jpg", timeout=5) as r:
                jpg = r.read()
                self.assertTrue(jpg.startswith(b"\xff\xd8"))
                decoded = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
                self.assertIsNotNone(decoded)
                assert decoded is not None
                self.assertEqual(decoded.shape[1], 800)


class TestRectify(unittest.TestCase):
    def test_load_intrinsics_supports_both_yaml_formats(self):
        K = synth.make_K()
        D = np.array([-0.32, 0.08, 0.0005, -0.0002, 0.0])
        T = synth.gt_transform()
        with tempfile.TemporaryDirectory() as td:
            p_intr = Path(td) / "intrinsics.yaml"
            intrinsics.save(
                {"K": K, "D": D, "rms_px": 0.11, "image_size": (1920, 1080),
                 "hfov_deg": 71.2, "vfov_deg": 43.9},
                str(p_intr),
            )
            K1, D1, w1, h1, m1 = rectify.load_intrinsics(str(p_intr))
            np.testing.assert_allclose(K1, K, atol=1e-5)
            np.testing.assert_allclose(D1, D, atol=1e-6)
            self.assertEqual((w1, h1), (1920, 1080))
            self.assertIsNone(rectify.extract_extrinsic(m1, K1, D1, w1, h1))

            p_ext = Path(td) / "extrinsic.yaml"
            save_extrinsic(Extrinsic(T=T, K=K, D=D, width=1920, height=1080), str(p_ext))
            K2, D2, w2, h2, m2 = rectify.load_intrinsics(str(p_ext))
            np.testing.assert_allclose(K2, K, atol=1e-5)
            np.testing.assert_allclose(D2, D, atol=1e-5)
            self.assertEqual((w2, h2), (1920, 1080))
            ex = rectify.extract_extrinsic(m2, K2, D2, w2, h2)
            self.assertIsNotNone(ex)
            assert ex is not None
            np.testing.assert_allclose(ex.T, T, atol=1e-5)

    def test_recursive_batch_rectify_with_cloud_overlay_and_video(self):
        w, h = 640, 480
        K = np.array([[450.0, 0.0, 320.0], [0.0, 450.0, 240.0], [0.0, 0.0, 1.0]])
        D = np.array([-0.25, 0.06, 0.0, 0.0, 0.0])
        T = synth.gt_transform()

        with tempfile.TemporaryDirectory() as td:
            root = Path(td)
            p_ext = root / "extrinsic.yaml"
            save_extrinsic(Extrinsic(T=T, K=K, D=D, width=w, height=h), str(p_ext))

            # 1) 递归子目录 + cloud.pcd 与同名 .pcd 配对
            src_dir = root / "sessions"
            (src_dir / "pose_00").mkdir(parents=True)
            (src_dir / "pose_01").mkdir(parents=True)
            img = np.full((h, w, 3), 120, dtype=np.uint8)
            cv2.imwrite(str(src_dir / "pose_00" / "image.jpg"), img)
            cv2.imwrite(str(src_dir / "pose_01" / "frame_01.png"), img)

            # 相机前方 3 m 处的点云，变换到雷达系
            Pc = np.array([[0.0, 0.0, 3.0], [0.3, -0.2, 3.0], [-0.3, 0.2, 3.0]])
            Pl = (Pc - T[:3, 3]) @ T[:3, :3]
            _make_sample_pcd(src_dir / "pose_00" / "cloud.pcd", Pl)
            _make_sample_pcd(src_dir / "pose_01" / "frame_01.pcd", Pl)

            out_dir = root / "out_sessions"
            out_intr = root / "intrinsics_rectified.yaml"
            old_argv = sys.argv
            try:
                sys.argv = [
                    "calib rectify",
                    "--src", str(src_dir),
                    "--out", str(out_dir),
                    "--extrinsic", str(p_ext),
                    "--out-intrinsics", str(out_intr),
                    "--overlay-cloud",
                ]
                rc = rectify.main()
            finally:
                sys.argv = old_argv

            self.assertEqual(rc, 0)
            self.assertTrue((out_dir / "pose_00" / "image.jpg").exists())
            self.assertTrue((out_dir / "pose_00" / "image_overlay.png").exists())
            self.assertTrue((out_dir / "pose_01" / "frame_01.png").exists())
            self.assertTrue((out_dir / "pose_01" / "frame_01_overlay.png").exists())
            self.assertTrue(out_intr.exists())

            # 2) 视频直接去畸变
            in_vid = root / "in.mp4"
            out_vid = root / "out.mp4"
            wr = cv2.VideoWriter(str(in_vid), cv2.VideoWriter.fourcc(*"mp4v"), 10.0, (w, h))
            for _ in range(4):
                wr.write(img)
            wr.release()
            n_frames, (ow, oh), K_eff, _roi = rectify.rectify_video(str(in_vid), str(out_vid), K, D)
            self.assertEqual(n_frames, 4)
            self.assertEqual((ow, oh), (w, h))
            self.assertTrue(out_vid.exists() and out_vid.stat().st_size > 0)
            self.assertGreater(K_eff[0, 0], 0)


class TestViz(unittest.TestCase):
    @staticmethod
    def _make_scene():
        w, h = 160, 120
        K = np.array([[120.0, 0.0, w / 2.0], [0.0, 120.0, h / 2.0], [0.0, 0.0, 1.0]])
        D = np.zeros(5)
        T = np.eye(4)
        T[:3, :3] = np.array([[0.0, -1.0, 0.0], [0.0, 0.0, -1.0], [1.0, 0.0, 0.0]])
        ex = Extrinsic(T=T, K=K, D=D, width=w, height=h, quality={"rms_point_plane_cm": 1.2})
        img = np.full((h, w, 3), (30, 140, 220), dtype=np.uint8)
        # 在相机前方 z=3m 构造规则平面点云 + 一块 z=2m 遮挡前景
        xs, ys = np.meshgrid(np.linspace(-1.2, 1.2, 40), np.linspace(-0.9, 0.9, 30))
        Pc_bg = np.column_stack([xs.ravel(), ys.ravel(), np.full(xs.size, 3.0)])
        Pc_fg = np.array([[0.0, 0.0, 2.0], [0.05, 0.0, 2.0]])
        Pc = np.vstack([Pc_bg, Pc_fg])
        Pl = (Pc - ex.t) @ ex.R
        inten = np.linspace(10.0, 200.0, len(Pl), dtype=np.float32)
        return ex, img, Pl, inten

    def test_colorize_mesh_overlay_ply_and_viewer_site(self):
        from calib.viz import (
            build_overlay2d_data,
            build_textured_mesh,
            colorize_points,
            pack_frame_payload,
            write_frame_js,
            write_ply,
            write_viewer_site,
        )

        ex, img, Pl, inten = self._make_scene()
        cloud = colorize_points(Pl, inten, img, ex, z_buffer_tol=0.15)
        self.assertGreater(len(cloud.xyz), 500)
        # BGR=(30,140,220) -> RGB=(220,140,30)
        self.assertEqual(tuple(cloud.rgb[0].tolist()), (220, 140, 30))

        mesh = build_textured_mesh(Pl, img, ex, grid_w=40, grid_h=30)
        self.assertGreater(len(mesh.indices), 100)
        self.assertEqual(mesh.depth_grid.shape, (30, 40))

        o2d = build_overlay2d_data(Pl, inten, img, ex, mesh.depth_grid, lookup_w=40, lookup_h=30)
        self.assertGreater(len(o2d.intensity_jpg), 100)
        self.assertGreater(len(o2d.edge_jpg), 100)
        self.assertTrue(np.isfinite(o2d.lookup_xyz).any())

        with tempfile.TemporaryDirectory() as td:
            ply_p = os.path.join(td, "test.ply")
            write_ply(ply_p, cloud.xyz, cloud.rgb, cloud.intensity)
            with open(ply_p, "rb") as f:
                head = f.read(200).decode("ascii", "ignore")
            self.assertIn("format binary_little_endian 1.0", head)
            self.assertIn(f"element vertex {len(cloud.xyz)}", head)

            payload = pack_frame_payload(cloud, mesh=mesh, overlay2d=o2d)
            write_frame_js(td, "pose_00", payload)
            idx_html = write_viewer_site(
                td, ex, [{"id": "pose_00", "label": "pose_00", "script": "frames/pose_00.js"}]
            )
            for rel in ("index.html", "style.css", "app.js", "frames/manifest.js", "frames/pose_00.js"):
                self.assertTrue(os.path.exists(os.path.join(td, rel)), f"缺少 {rel}")
            self.assertTrue(os.path.exists(idx_html))

    def test_viz_cli_batch_and_webm(self):
        from calib.viz import cli as viz_cli

        ex, img, Pl, _inten = self._make_scene()
        with tempfile.TemporaryDirectory() as td:
            root = Path(td)
            ex_p = root / "extrinsic.yaml"
            save_extrinsic(ex, str(ex_p))
            pose_dir = root / "sessions" / "pose_00"
            pose_dir.mkdir(parents=True)
            cv2.imwrite(str(pose_dir / "image.jpg"), img)
            _make_sample_pcd(pose_dir / "cloud.pcd", Pl)

            out_dir = root / "viewer"
            rc = viz_cli.main([
                "--sessions", str(root / "sessions"),
                "--extrinsic", str(ex_p),
                "--out-dir", str(out_dir),
                "--mesh-width", "40",
                "--mesh-height", "30",
                "--with-videos",
            ])
            self.assertEqual(rc, 0)
            self.assertTrue((out_dir / "index.html").exists())
            self.assertTrue((out_dir / "ply" / "pose_00.ply").exists())
            self.assertTrue((out_dir / "videos" / "sequence_quad.webm").exists())
            self.assertTrue((out_dir / "videos" / "orbit_3d.webm").exists())


def main() -> int:
    suite = unittest.defaultTestLoader.loadTestsFromModule(sys.modules[__name__])
    runner = unittest.TextTestRunner(verbosity=2)
    result = runner.run(suite)
    return 0 if result.wasSuccessful() else 1


if __name__ == "__main__":
    sys.exit(main())
