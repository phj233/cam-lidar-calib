"""零依赖本地网页实时预览服务（标准库 http.server + MJPEG）。

专用于 `python -m calib auto --preview`：
  - 复用自动采集正在拉取的 snapshot 帧（延迟 ~0.2–0.3 s，远低于相机网页端 H.265 缓冲）；
  - 画面实时叠加：3.6 mm 镜头中间 55% 雷达重叠区参考带、检出的棋盘角点与状态色；
  - 页面顶部与底部实时显示中文状态、已采进度、5 区覆盖统计、锐度/晃动指标；
  - 绑定 0.0.0.0，电脑本机（127.0.0.1）与同局域网手机均可直接浏览器打开。
"""
from __future__ import annotations

import json
import threading
import time
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any, cast

import cv2
import numpy as np

ZONES = ("左上", "右上", "中心", "左下", "右下")

_COLORS = {
    "idle":   (180, 180, 180),  # 灰
    "warn":   (0, 200, 255),    # 琥珀黄（移动/请挪板）
    "busy":   (255, 190, 0),    # 青蓝（采集中）
    "ok":     (60, 230, 100),   # 绿（停稳/采集成功）
    "error":  (60, 70, 255),    # 红（拖影/晃动/失败）
}

_HTML = """<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1">
<title>标定实时预览 · calib auto</title>
<style>
  :root { --bg:#111418; --card:#1b2028; --text:#eef2f7; --muted:#9aa4b2; }
  * { box-sizing:border-box; margin:0; padding:0; }
  body { background:var(--bg); color:var(--text); font-family:system-ui,-apple-system,"Microsoft YaHei",sans-serif; padding:10px; }
  .bar { display:flex; flex-wrap:wrap; align-items:center; gap:10px; background:var(--card); padding:10px 14px; border-radius:10px; margin-bottom:10px; }
  .prog { font-size:20px; font-weight:700; padding:4px 10px; border-radius:8px; background:#252c38; }
  .status { font-size:18px; font-weight:600; flex:1; min-width:200px; }
  .st-idle { color:#cbd5e1; }
  .st-warn { color:#fbbf24; }
  .st-busy { color:#38bdf8; }
  .st-ok   { color:#4ade80; }
  .st-error{ color:#f87171; }
  .metrics { font-size:13px; color:var(--muted); }
  .stage { background:#000; border-radius:10px; overflow:hidden; text-align:center; border:1px solid #262e3a; }
  .stage img { width:100%; max-height:76vh; object-fit:contain; display:block; margin:0 auto; }
  .zones { display:grid; grid-template-columns:repeat(5,1fr); gap:8px; margin-top:10px; }
  .z { background:var(--card); border-radius:8px; padding:8px 6px; text-align:center; border:1px solid #2a3342; font-size:14px; }
  .z.hit { border-color:#22c55e; background:#14291f; color:#86efac; font-weight:600; }
  .tip { margin-top:8px; font-size:12px; color:var(--muted); text-align:center; }
</style>
</head>
<body>
  <div class="bar">
    <div class="prog" id="prog">0 / 0</div>
    <div class="status st-idle" id="status">等待画面...</div>
    <div class="metrics" id="metrics"></div>
  </div>
  <div class="stage">
    <img id="stream" src="/stream.mjpg" alt="live preview">
  </div>
  <div class="zones" id="zones"></div>
  <div class="tip">绿框区间为 3.6 mm 镜头雷达竖直重叠参考带（约中间 55%）；内参补拍四角可超出该带</div>
<script>
  const ZONES = ["左上","右上","中心","左下","右下"];
  async function poll() {
    try {
      const r = await fetch("/status.json", {cache:"no-store"});
      const d = await r.json();
      document.getElementById("prog").textContent = d.n_valid + " / " + d.target;
      const st = document.getElementById("status");
      st.textContent = d.status_text || "";
      st.className = "status st-" + (d.level || "idle");
      const m = [];
      if (d.sharpness != null) m.push("锐度 " + d.sharpness.toFixed(1));
      if (d.drift_px != null) m.push("晃动 " + d.drift_px.toFixed(1) + "px");
      if (d.in_lidar_band === true) m.push("雷达带内 ✓");
      if (d.in_lidar_band === false) m.push("偏离雷达带(仅内参)");
      document.getElementById("metrics").textContent = m.join(" · ");
      const zbox = document.getElementById("zones");
      const zc = d.zone_counts || {};
      zbox.innerHTML = ZONES.map(z => {
        const c = zc[z] || 0;
        return `<div class="z ${c>0?'hit':''}">${z} ${c>0?'✓':''} (${c})</div>`;
      }).join("");
    } catch(e) {}
  }
  poll();
  setInterval(poll, 350);
  // 若 MJPEG 连接断开则自动重连
  const img = document.getElementById("stream");
  img.onerror = () => setTimeout(() => { img.src = "/stream.mjpg?t=" + Date.now(); }, 1000);
</script>
</body>
</html>
"""


def annotate_frame(
    img: np.ndarray,
    corners: np.ndarray | None = None,
    level: str = "idle",
    n_valid: int = 0,
    target: int = 24,
    sharpness: float | None = None,
    lidar_band: tuple[float, float] | None = (0.20, 0.75),
    max_width: int = 960,
    jpeg_quality: int = 75,
) -> bytes:
    """将检测角点与雷达重叠参考带绘到预览图上并编码为 JPEG 字节。"""
    if img.ndim == 2:
        vis = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    else:
        vis = img.copy()

    h, w = vis.shape[:2]
    scale = 1.0
    if 0 < max_width < w:
        scale = max_width / float(w)
        vis = cv2.resize(vis, (max_width, int(round(h * scale))), interpolation=cv2.INTER_AREA)
    vh, vw = vis.shape[:2]

    # 1) 雷达竖直重叠区参考带（带外轻微压暗，边界画绿线）
    if lidar_band is not None:
        y_top = max(0, min(vh, int(round(vh * lidar_band[0]))))
        y_bot = max(0, min(vh, int(round(vh * lidar_band[1]))))
        if y_top > 0:
            vis[:y_top] = (vis[:y_top].astype(np.float32) * 0.65).astype(np.uint8)
        if y_bot < vh:
            vis[y_bot:] = (vis[y_bot:].astype(np.float32) * 0.65).astype(np.uint8)
        band_color = (70, 220, 110)
        cv2.line(vis, (0, y_top), (vw - 1, y_top), band_color, 1, cv2.LINE_AA)
        cv2.line(vis, (0, y_bot), (vw - 1, y_bot), band_color, 1, cv2.LINE_AA)
        cv2.putText(
            vis, "LiDAR OVERLAP BAND", (10, max(18, y_top + 18)),
            cv2.FONT_HERSHEY_SIMPLEX, 0.5, band_color, 1, cv2.LINE_AA,
        )

    # 2) 5 区辅助虚线（30% / 70% 中心框）
    cx0, cx1 = int(vw * 0.30), int(vw * 0.70)
    cy0, cy1 = int(vh * 0.30), int(vh * 0.70)
    cv2.rectangle(vis, (cx0, cy0), (cx1, cy1), (90, 90, 90), 1, cv2.LINE_AA)

    # 3) 检出的棋盘角点与外包凸包
    color = _COLORS.get(level, _COLORS["idle"])
    if corners is not None and len(corners) >= 4:
        pts = (np.asarray(corners, dtype=np.float32).reshape(-1, 2) * scale)
        hull = cv2.convexHull(pts.reshape(-1, 1, 2)).reshape(-1, 2).astype(np.int32)
        cv2.polylines(vis, [hull], True, color, 2, cv2.LINE_AA)
        for p in pts.astype(np.int32):
            cv2.circle(vis, (int(p[0]), int(p[1])), 3, color, -1, cv2.LINE_AA)
        cxy = pts.mean(axis=0).astype(np.int32)
        cv2.drawMarker(vis, (int(cxy[0]), int(cxy[1])), color, cv2.MARKER_CROSS, 16, 2, cv2.LINE_AA)

    # 4) 左上角轻量 ASCII 计数（中文详情由 HTML 顶栏展示）
    hud = f"{n_valid}/{target}"
    if sharpness is not None:
        hud += f"  SHARP {sharpness:.1f}"
    cv2.putText(vis, hud, (12, vh - 14), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (20, 20, 20), 3, cv2.LINE_AA)
    cv2.putText(vis, hud, (12, vh - 14), cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 1, cv2.LINE_AA)

    ok, buf = cv2.imencode(".jpg", vis, [int(cv2.IMWRITE_JPEG_QUALITY), int(jpeg_quality)])
    if not ok:
        return b""
    return buf.tobytes()


def is_in_lidar_band(
    center: tuple[float, float] | None,
    image_size: tuple[int, int] | None,
    lidar_band: tuple[float, float] | None = (0.20, 0.75),
) -> bool | None:
    if center is None or image_size is None or lidar_band is None:
        return None
    h = max(image_size[1], 1)
    ny = center[1] / h
    return lidar_band[0] <= ny <= lidar_band[1]


class PreviewServer:
    """后台线程运行的零依赖 HTTP 实时预览服务。"""

    def __init__(
        self,
        port: int = 8765,
        host: str = "0.0.0.0",
        target: int = 24,
        lidar_band: tuple[float, float] | None = (0.20, 0.75),
    ) -> None:
        self.host = host
        self.requested_port = int(port)
        self.port = int(port)
        self.lidar_band = lidar_band

        self._lock = threading.Lock()
        self._cond = threading.Condition(self._lock)
        self._frame: bytes = self._make_placeholder()
        self._frame_seq = 0
        self._running = False
        self._status: dict = {
            "n_valid": 0,
            "target": target,
            "status_text": "预览服务已启动，等待第一帧...",
            "level": "idle",
            "zone_counts": {z: 0 for z in ZONES},
            "sharpness": None,
            "drift_px": None,
            "in_lidar_band": None,
            "updated_at": time.time(),
        }
        self._httpd: ThreadingHTTPServer | None = None
        self._thread: threading.Thread | None = None

    @staticmethod
    def _make_placeholder() -> bytes:
        blank = np.full((360, 640, 3), 24, dtype=np.uint8)
        cv2.putText(
            blank, "Waiting for camera frame...", (160, 185),
            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (170, 170, 170), 1, cv2.LINE_AA,
        )
        ok, buf = cv2.imencode(".jpg", blank)
        return buf.tobytes() if ok else b""

    def start(self) -> int:
        server_ref = self

        class Handler(BaseHTTPRequestHandler):
            # noinspection PyShadowingBuiltins
            def log_message(self, format: str, *args: Any) -> None:  # noqa: A002
                return

            def do_GET(self) -> None:
                path = self.path.split("?", 1)[0]
                if path in ("/", "/index.html"):
                    body = _HTML.encode("utf-8")
                    self.send_response(HTTPStatus.OK)
                    self.send_header("Content-Type", "text/html; charset=utf-8")
                    self.send_header("Content-Length", str(len(body)))
                    self.send_header("Cache-Control", "no-store")
                    self.end_headers()
                    self.wfile.write(body)
                    return

                if path == "/status.json":
                    with server_ref._lock:
                        body = json.dumps(server_ref._status, ensure_ascii=False).encode("utf-8")
                    self.send_response(HTTPStatus.OK)
                    self.send_header("Content-Type", "application/json; charset=utf-8")
                    self.send_header("Content-Length", str(len(body)))
                    self.send_header("Cache-Control", "no-store")
                    self.end_headers()
                    self.wfile.write(body)
                    return

                if path == "/frame.jpg":
                    with server_ref._lock:
                        jpg = server_ref._frame
                    self.send_response(HTTPStatus.OK)
                    self.send_header("Content-Type", "image/jpeg")
                    self.send_header("Content-Length", str(len(jpg)))
                    self.send_header("Cache-Control", "no-store")
                    self.end_headers()
                    self.wfile.write(jpg)
                    return

                if path == "/stream.mjpg":
                    self.send_response(HTTPStatus.OK)
                    self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                    self.send_header("Cache-Control", "no-store")
                    self.end_headers()
                    last_seq = -1
                    try:
                        while server_ref._running:
                            with server_ref._cond:
                                if server_ref._frame_seq == last_seq:
                                    server_ref._cond.wait(timeout=0.5)
                                if not server_ref._running:
                                    break
                                if server_ref._frame_seq == last_seq:
                                    continue
                                jpg = server_ref._frame
                                last_seq = server_ref._frame_seq
                            part = (
                                b"--frame\r\n"
                                b"Content-Type: image/jpeg\r\n"
                                + f"Content-Length: {len(jpg)}\r\n\r\n".encode("ascii")
                                + jpg
                                + b"\r\n"
                            )
                            self.wfile.write(part)
                            self.wfile.flush()
                    except (BrokenPipeError, ConnectionResetError, OSError):
                        return
                    return

                self.send_error(HTTPStatus.NOT_FOUND)

        class _ReuseHTTPServer(ThreadingHTTPServer):
            allow_reuse_address = True
            daemon_threads = True

        httpd = _ReuseHTTPServer((self.host, self.requested_port), cast(Any, Handler))
        self._httpd = httpd
        self.port = int(httpd.server_address[1])
        self._running = True
        thread = threading.Thread(target=httpd.serve_forever, daemon=True)
        self._thread = thread
        thread.start()
        return self.port

    def update(
        self,
        img: np.ndarray | None = None,
        corners: np.ndarray | None = None,
        status_text: str | None = None,
        level: str | None = None,
        n_valid: int | None = None,
        target: int | None = None,
        zone_counts: dict[str, int] | None = None,
        sharpness: float | None = None,
        drift_px: float | None = None,
        center: tuple[float, float] | None = None,
        image_size: tuple[int, int] | None = None,
    ) -> None:
        """线程安全地更新预览状态与可选标注画面。"""
        with self._cond:
            if status_text is not None:
                self._status["status_text"] = status_text
            if level is not None:
                self._status["level"] = level
            if n_valid is not None:
                self._status["n_valid"] = int(n_valid)
            if target is not None:
                self._status["target"] = int(target)
            if zone_counts is not None:
                self._status["zone_counts"] = dict(zone_counts)
            if sharpness is not None:
                self._status["sharpness"] = round(float(sharpness), 2)
            elif img is not None and corners is None:
                self._status["sharpness"] = None
            if drift_px is not None:
                self._status["drift_px"] = round(float(drift_px), 1)
            if img is not None:
                if image_size is None:
                    image_size = (img.shape[1], img.shape[0])
                self._status["in_lidar_band"] = is_in_lidar_band(center, image_size, self.lidar_band)
                jpg = annotate_frame(
                    img=img,
                    corners=corners,
                    level=self._status["level"],
                    n_valid=self._status["n_valid"],
                    target=self._status["target"],
                    sharpness=sharpness,
                    lidar_band=self.lidar_band,
                )
                if jpg:
                    self._frame = jpg
                    self._frame_seq += 1
            self._status["updated_at"] = time.time()
            self._cond.notify_all()

    def stop(self) -> None:
        with self._cond:
            self._running = False
            self._cond.notify_all()
        if self._httpd is not None:
            self._httpd.shutdown()
            self._httpd.server_close()
            self._httpd = None
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None

    def __enter__(self) -> PreviewServer:
        self.start()
        return self

    def __exit__(self, *_exc) -> None:
        self.stop()


def parse_band(spec: str | None) -> tuple[float, float] | None:
    """解析 '0.20,0.75' 格式的雷达竖直重叠区比例，传空或 'off' 关闭。"""
    if not spec or spec.strip().lower() in ("off", "none", "0"):
        return None
    parts = [float(x.strip()) for x in spec.split(",")]
    if len(parts) != 2 or not (0.0 <= parts[0] < parts[1] <= 1.0):
        raise SystemExit(f"无效的 --preview-band 参数: {spec}（应为如 0.20,0.75）")
    return parts[0], parts[1]
