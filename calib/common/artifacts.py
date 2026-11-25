"""标定产物的统一读写。

一份 `extrinsic.yaml` 同时装下四件事，下游只认这一个文件：
  1. 外参 T（4×4，LiDAR → Camera）
  2. 内参 K、D
  3. 精度指标（残差、位姿数、不确定度）
  4. 元信息（日期、板规格、传感器 SN、备注）

坐标约定（写进文件里，避免以后自己都忘了）：
  p_cam = R @ p_lid + t
  camera = OpenCV 约定（x 右、y 下、z 沿光轴向前）
  lidar  = Livox 约定（x 向前、y 向左、z 向上）
  单位：米
"""
from __future__ import annotations

from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path

import numpy as np
import yaml

SCHEMA = "v1"
CONVENTION = ("p_cam = R @ p_lid + t | camera: OpenCV (x right, y down, z forward) | "
              "lidar: Livox (x forward, y left, z up)")
UNITS = "metre"


@dataclass
class Extrinsic:
    T: np.ndarray                                  # 4×4, LiDAR -> Camera
    K: np.ndarray                                  # 3×3
    D: np.ndarray                                  # (5,) k1 k2 p1 p2 k3
    width: int = 1920
    height: int = 1080
    quality: dict = field(default_factory=dict)    # rms_point_plane_m / n_poses / ...
    meta: dict = field(default_factory=dict)       # board / sensors / notes / source_files
    generated: str = ""

    # ---- 便捷访问
    @property
    def R(self) -> np.ndarray:
        return self.T[:3, :3]

    @property
    def t(self) -> np.ndarray:
        return self.T[:3, 3]

    def inverse(self) -> np.ndarray:
        """Camera -> LiDAR，把相机系点搬回雷达系。"""
        Ti = np.eye(4)
        Ti[:3, :3] = self.R.T
        Ti[:3, 3] = -self.R.T @ self.t
        return Ti

    # ---- 序列化
    def to_dict(self) -> dict:
        return {
            "schema": SCHEMA,
            "generated": self.generated or datetime.now().astimezone().isoformat(timespec="seconds"),
            "convention": CONVENTION,
            "units": UNITS,
            "T_lidar_to_camera": [[float(v) for v in row] for row in self.T],
            "R": [[float(v) for v in row] for row in self.R],
            "t": [float(v) for v in self.t],
            "camera": {
                "width": int(self.width),
                "height": int(self.height),
                "distortion_model": "brown5",
                "K": [[float(v) for v in row] for row in self.K],
                "D": [float(v) for v in np.asarray(self.D).ravel()],
                "hfov_deg": round(float(np.degrees(2 * np.arctan(self.width / (2 * self.K[0, 0])))), 3),
                "vfov_deg": round(float(np.degrees(2 * np.arctan(self.height / (2 * self.K[1, 1])))), 3),
            },
            "quality": self.quality,
            "meta": self.meta,
        }

    @classmethod
    def from_dict(cls, d: dict) -> "Extrinsic":
        if d.get("schema") not in (None, SCHEMA):
            print(f"警告: schema 是 {d.get('schema')!r}，期望 {SCHEMA!r}，仍按本格式解析")
        cam = d.get("camera", {})
        return cls(
            T=np.array(d["T_lidar_to_camera"], dtype=float),
            K=np.array(cam["K"], dtype=float),
            D=np.array(cam["D"], dtype=float),
            width=int(cam.get("width", 1920)),
            height=int(cam.get("height", 1080)),
            quality=d.get("quality", {}),
            meta=d.get("meta", {}),
            generated=d.get("generated", ""),
        )


def save(ex: Extrinsic, path: str | Path) -> Path:
    p = Path(path)
    p.parent.mkdir(parents=True, exist_ok=True)
    with open(p, "w", encoding="utf-8", newline="\n") as f:
        f.write("# 相机-激光雷达外参（python -m calib export 生成）\n")
        f.write("# 坐标约定与单位见文件内 convention / units 字段\n")
        yaml.safe_dump(ex.to_dict(), f, allow_unicode=True, sort_keys=False,
                       default_flow_style=None, width=100)
    return p


def load(path: str | Path) -> Extrinsic:
    """读 extrinsic.yaml；也接受 T_l2c.npz 作为兜底（此时内参从同目录 intrinsics.yaml 找）。"""
    p = Path(path)
    if not p.exists():
        raise SystemExit(f"找不到标定结果: {p}\n先跑 python -m calib export（或 python -m calib extract）")

    if p.suffix.lower() in (".yaml", ".yml"):
        with open(p, encoding="utf-8") as f:
            return Extrinsic.from_dict(yaml.safe_load(f))

    if p.suffix.lower() == ".npz":
        z = np.load(p)
        T = np.asarray(z["T"], dtype=float)
        K = np.asarray(z["K"], dtype=float) if "K" in z else None
        D = np.asarray(z["D"], dtype=float) if "D" in z else np.zeros(5)
        w, h = 1920, 1080
        if K is None:
            raise SystemExit(f"{p} 里没有 K，请改用 extrinsic.yaml")
        intr = p.parent / "intrinsics.yaml"
        if intr.exists():
            with open(intr, encoding="utf-8") as f:
                d = yaml.safe_load(f)
            w = int(d.get("image_width", w))
            h = int(d.get("image_height", h))
        q = {k: float(z[k]) for k in ("rms_m",) if k in z}
        return Extrinsic(T=T, K=K, D=D, width=w, height=h, quality=q,
                         meta={"source": str(p)})

    raise SystemExit(f"不认识的扩展名: {p.suffix}（支持 .yaml / .npz）")
