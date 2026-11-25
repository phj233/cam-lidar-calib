"""集中配置：从仓库根目录的 .env 读取，带安全默认值。

优先级：环境变量 > .env > 代码默认值。
密码只放 .env，.env 已被 .gitignore 排除，任何日志/报告都不打印它。
"""
from __future__ import annotations

import os
from dataclasses import dataclass, field
from pathlib import Path
import socket
from urllib.parse import quote

ROOT = Path(__file__).resolve().parents[2]


def load_env(path: Path | None = None) -> dict[str, str]:
    p = Path(path or ROOT / ".env")
    data: dict[str, str] = {}
    if not p.exists():
        return data
    # 容错：有人用 GBK 存过 .env 的话，按 UTF-8 硬读会直接 UnicodeDecodeError 崩掉整个工具链
    try:
        text = p.read_text(encoding="utf-8")
    except UnicodeDecodeError:
        text = p.read_text(encoding="gbk", errors="replace")
        print(f"警告: {p.name} 不是 UTF-8，已按 GBK 读取。建议另存为 UTF-8。")
    for raw in text.splitlines():
        line = raw.strip()
        if not line or line.startswith("#") or "=" not in line:
            continue
        k, v = line.split("=", 1)
        v = v.strip()
        if len(v) >= 2 and v[0] == v[-1] and v[0] in "\"'":
            v = v[1:-1]
        data[k.strip()] = v
    return data


_ENV = load_env()


def _get(key: str, default: str = "") -> str:
    if key in os.environ:
        return os.environ[key]
    return _ENV.get(key, default)


def detect_host_ip(target_ip: str) -> str:
    """按系统路由表自动探测通往雷达（target_ip）的本机出口网卡 IP（不发实际数据包）。"""
    if not target_ip:
        return ""
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            sock.connect((target_ip, 56000))
            ip = sock.getsockname()[0]
            return "" if ip.startswith("127.") else ip
    except OSError:
        return ""


@dataclass
class Settings:
    # --- 相机
    cam_ip: str = field(default_factory=lambda: _get("CAM_IP", "192.168.1.107"))
    cam_http_port: int = field(default_factory=lambda: int(_get("CAM_HTTP_PORT", "80")))
    cam_rtsp_port: int = field(default_factory=lambda: int(_get("CAM_RTSP_PORT", "554")))
    cam_user: str = field(default_factory=lambda: _get("CAM_USER", "admin"))
    cam_pass: str = field(default_factory=lambda: _get("CAM_PASS", ""))
    cam_channel: int = field(default_factory=lambda: int(_get("CAM_CHANNEL", "1")))

    # --- 雷达（HOST_IP 留空时自动按路由表探测通往 LIDAR_IP 的本机网口 IP）
    lidar_ip: str = field(default_factory=lambda: _get("LIDAR_IP", "192.168.1.99"))
    host_ip: str = field(default_factory=lambda: _get("HOST_IP", ""))

    def __post_init__(self) -> None:
        if not self.host_ip:
            self.host_ip = detect_host_ip(self.lidar_ip)

    # --- 雷达相对相机的粗略平移（厘米），只用作出参标定的初值，±20cm 量级即可
    lidar_off_x: float = field(default_factory=lambda: float(_get("LIDAR_OFF_X", "0")))
    lidar_off_y: float = field(default_factory=lambda: float(_get("LIDAR_OFF_Y", "0")))
    lidar_off_z: float = field(default_factory=lambda: float(_get("LIDAR_OFF_Z", "0")))

    # --- 标定板
    board_cols: int = field(default_factory=lambda: int(_get("BOARD_COLS", "6")))
    board_rows: int = field(default_factory=lambda: int(_get("BOARD_ROWS", "8")))
    square_m: float = field(default_factory=lambda: float(_get("SQUARE_MM", "100")) / 1000.0)

    # --- 路径
    data_dir: Path = field(default_factory=lambda: ROOT / "data")
    result_dir: Path = field(default_factory=lambda: ROOT / "data" / "result")

    @property
    def rtsp_url(self) -> str:
        """大华主码流。subtype=1 为子码流。"""
        user = quote(self.cam_user, safe="")
        pwd = quote(self.cam_pass, safe="")
        return (f"rtsp://{user}:{pwd}@{self.cam_ip}:"
                f"{self.cam_rtsp_port}/cam/realmonitor?channel={self.cam_channel}&subtype=0")

    def masked(self) -> dict:
        """可以安全打印的配置副本。"""
        d = dict(self.__dict__)
        d["cam_pass"] = "***" if self.cam_pass else "(空！请填 .env 的 CAM_PASS)"
        d["data_dir"], d["result_dir"] = str(self.data_dir), str(self.result_dir)
        return d


def get_settings() -> Settings:
    return Settings()


def assert_board_ready(s: Settings) -> None:
    """格距未确认时直接拦住，绝不用 0 或猜测值去算标定。"""
    if s.square_m <= 0:
        raise SystemExit(
            "标定板格距还没确认（.env 里 SQUARE_MM=0）。\n"
            "确认方法二选一：\n"
            "  1) 量 4 个格子的总长，除以 4，把结果（毫米）填进 .env 的 SQUARE_MM\n"
            "  2) 把板正对镜头放 2.0 m 处抓一张图，然后跑：\n"
            "     python -m calib grab snap --count 1 --out data/lens\n"
            "     python -m calib measure data/lens/snap_000.jpg --distance 2.0 --auto\n"
            "     它会同时反推出板规格、格距和镜头焦段\n"
            f"当前配置：{s.board_cols} 列 x {s.board_rows} 行 格")


def main() -> int:
    """打印当前生效的配置（密码脱敏），用于排查 .env 是否被正确读取。"""
    s = get_settings()
    for k, v in s.masked().items():
        print(f"{k:16s} = {v}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
