"""大华相机访问层：ISAPI(HTTP Digest) + RTSP。

不用 NetSDK 也能拿图（静态标定足够）；NetSDK 留给需要帧级时间戳的场景。
仅用标准库，避免额外依赖。
"""
from __future__ import annotations

import json
import socket
import urllib.error
import urllib.parse
import urllib.request
from urllib.request import HTTPDigestAuthHandler, HTTPPasswordMgrWithDefaultRealm

from ..common.config import Settings


class CameraError(RuntimeError):
    pass


_OPENER_CACHE: dict[tuple[str, int, str, str], urllib.request.OpenerDirector] = {}


def _opener(cfg: Settings) -> urllib.request.OpenerDirector:
    key = (cfg.cam_ip, cfg.cam_http_port, cfg.cam_user, cfg.cam_pass)
    op = _OPENER_CACHE.get(key)
    if op is None:
        mgr = HTTPPasswordMgrWithDefaultRealm()
        # 用户名里若含 @ 需要转义；大华默认 admin
        mgr.add_password(None, f"http://{cfg.cam_ip}:{cfg.cam_http_port}", cfg.cam_user, cfg.cam_pass)
        mgr.add_password(None, f"http://{cfg.cam_ip}", cfg.cam_user, cfg.cam_pass)
        # 绕过系统 HTTP 代理（如 FlClash），确保直连局域网相机
        op = urllib.request.build_opener(urllib.request.ProxyHandler({}), HTTPDigestAuthHandler(mgr))
        _OPENER_CACHE[key] = op
    return op


def _get(cfg: Settings, path: str, timeout: float = 8.0) -> bytes:
    url = f"http://{cfg.cam_ip}:{cfg.cam_http_port}{path}"
    try:
        with _opener(cfg).open(url, timeout=timeout) as r:
            return r.read()
    except urllib.error.HTTPError as e:
        if e.code == 401:
            raise CameraError(
                f"401 未授权：{url}\n"
                f"  用户名={cfg.cam_user!r}，密码={'已填' if cfg.cam_pass else '空'}\n"
                f"  请把正确密码写进仓库根目录 .env 的 CAM_PASS=") from None
        raise CameraError(f"HTTP {e.code}: {url}") from None
    except (urllib.error.URLError, socket.timeout) as e:
        raise CameraError(f"连不上 {url}: {e}") from None


# ------------------------------------------------------------------ ISAPI


def device_type(cfg: Settings) -> str:
    """返回设备型号字符串，例如 DH-P20A1-A-IL2。用于确认镜头焦段。"""
    body = _get(cfg, "/cgi-bin/magicBox.cgi?action=getDeviceType").decode(errors="replace")
    for line in body.splitlines():
        if line.startswith("type="):
            return line.partition("=")[2].strip()
    return body.strip()


def system_info(cfg: Settings) -> dict:
    body = _get(cfg, "/cgi-bin/magicBox.cgi?action=getSystemInfo").decode(errors="replace")
    return dict(line.split("=", 1) for line in body.splitlines() if "=" in line)


def video_caps(cfg: Settings) -> str:
    """视频输入能力（分辨率/帧率等）。"""
    return _get(cfg, "/cgi-bin/devVideoInput.cgi?action=getCaps").decode(errors="replace")


def snapshot_bytes(cfg: Settings, timeout: float = 15.0) -> bytes:
    """抓一张主码流 JPEG 原图字节流（不落盘，用于实时监测与采后防晃校验）。"""
    data = _get(cfg, f"/cgi-bin/snapshot.cgi?channel={cfg.cam_channel}", timeout=timeout)
    if not data.startswith(b"\xff\xd8"):
        raise CameraError(f"返回内容不是 JPEG（前 16 字节: {data[:16]!r}）")
    return data


def snapshot(cfg: Settings, out_path: str) -> str:
    """抓一张主码流 JPEG 原图（不缩放、不后处理）。"""
    data = snapshot_bytes(cfg, timeout=15.0)
    with open(out_path, "wb") as f:
        f.write(data)
    return out_path


# ------------------------------------------------------------------ RTSP


def probe_rtsp(cfg: Settings, timeout: float = 5.0) -> bool:
    """只测 554 端口是否可连（不做 RTSP 握手）。"""
    try:
        with socket.create_connection((cfg.cam_ip, cfg.cam_rtsp_port), timeout=timeout):
            return True
    except OSError:
        return False


def grab_rtsp(cfg: Settings, n: int = 1, warmup: int = 10):
    """用 OpenCV 从 RTSP 抓 n 帧（返回 list[np.ndarray]）。"""
    import cv2

    url = cfg.rtsp_url
    # 打印时隐去密码（兼容 URL 编码后的密码）
    if cfg.cam_pass:
        quoted = urllib.parse.quote(cfg.cam_pass, safe="")
        safe = url.replace(quoted, "***").replace(cfg.cam_pass, "***")
    else:
        safe = url
    cap = cv2.VideoCapture(url, cv2.CAP_FFMPEG)
    if not cap.isOpened():
        raise CameraError(f"RTSP 打不开: {safe}")
    for _ in range(warmup):
        cap.read()
    frames = []
    for _ in range(n):
        ok, frame = cap.read()
        if not ok:
            break
        frames.append(frame)
    cap.release()
    if not frames:
        raise CameraError(f"RTSP 读不到帧: {safe}")
    return frames


if __name__ == "__main__":
    import sys
    s = __import__("config").get_settings()
    print("配置:", json.dumps({k: str(v) for k, v in s.masked().items()},
                              ensure_ascii=False, indent=2))
    try:
        print("型号:", device_type(s))
        print("系统:", json.dumps(system_info(s), ensure_ascii=False, indent=2))
    except CameraError as err:
        print("ISAPI 失败:", err)
        sys.exit(2)
