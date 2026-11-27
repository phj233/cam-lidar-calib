"""PCD 读写（PCL 兼容子集：ascii / binary，支持任意 FIELDS 组合）。

与 tools/livox_capture 约定的字段：
    FIELDS x y z intensity tag t
    SIZE   4 4 4 4         2   8
    TYPE   F F F F         U   F
"""
from __future__ import annotations

import numpy as np

_NP_TYPE = {
    ("F", 4): "<f4", ("F", 8): "<f8",
    ("U", 1): "<u1", ("U", 2): "<u2", ("U", 4): "<u4", ("U", 8): "<u8",
    ("I", 1): "<i1", ("I", 2): "<i2", ("I", 4): "<i4", ("I", 8): "<i8",
}


def read_pcd_header(f, max_lines: int | None = None) -> dict[str, list[str]]:
    """从已打开的二进制 PCD 文件流读取头部字段，停在 DATA 行之后。"""
    header: dict[str, list[str]] = {}
    n_lines = 0
    while max_lines is None or n_lines < max_lines:
        raw = f.readline()
        if not raw:
            break
        n_lines += 1
        line = raw.decode("ascii", "replace").strip()
        if not line or line.startswith("#"):
            continue
        key, _, rest = line.partition(" ")
        header[key.upper()] = rest.split()
        if key.upper() == "DATA":
            break
    return header


def read_pcd(path: str) -> dict[str, np.ndarray]:
    """返回 {field: ndarray}。二进制按 PCD 规范紧密排布（无对齐填充）。"""
    with open(path, "rb") as f:
        header = read_pcd_header(f)
        if "DATA" not in header:
            raise ValueError(f"{path}: 头部未找到 DATA 行")
        data_kind = header["DATA"][0].lower()
        fields = header["FIELDS"]
        sizes = [int(s) for s in header["SIZE"]]
        types = header["TYPE"]
        counts = [int(c) for c in header.get("COUNT", ["1"] * len(fields))]
        n_points = int(header["POINTS"][0]) if "POINTS" in header else None

        if data_kind == "ascii":
            arr = np.loadtxt(f, dtype=np.float64, ndmin=2)
            if n_points is not None:
                arr = arr[:n_points]
            return {name: arr[:, i] for i, name in enumerate(fields)}

        if data_kind != "binary":
            raise ValueError(f"{path}: 只支持 ascii / binary，收到 {data_kind}")

        dtype = np.dtype([
            (name, _NP_TYPE[(t, s)])
            for name, s, t, c in zip(fields, sizes, types, counts) if c == 1
        ])
        if any(c != 1 for c in counts):
            raise ValueError(f"{path}: 暂不支持 COUNT != 1 的字段")
        if n_points is None:
            n_points = -1
        table = np.fromfile(f, dtype=dtype, count=n_points)
        return {name: table[name] for name in (table.dtype.names or ())}


def write_pcd(path: str, fields: dict[str, np.ndarray], sizes: dict[str, int],
              types: dict[str, str]) -> None:
    names = list(fields)
    n = len(fields[names[0]])
    header = [
        "# .PCD v0.7 - Point Cloud Data file format",
        "VERSION 0.7",
        "FIELDS " + " ".join(names),
        "SIZE " + " ".join(str(sizes[k]) for k in names),
        "TYPE " + " ".join(types[k] for k in names),
        "COUNT " + " ".join("1" for _ in names),
        f"WIDTH {n}",
        "HEIGHT 1",
        "VIEWPOINT 0 0 0 1 0 0 0",
        f"POINTS {n}",
        "DATA binary",
    ]
    dtype = np.dtype([(k, _NP_TYPE[(types[k], sizes[k])]) for k in names])
    table = np.empty(n, dtype=dtype)
    for k in names:
        table[k] = np.asarray(fields[k]).astype(dtype[k])
    with open(path, "wb") as f:
        f.write(("\n".join(header) + "\n").encode("ascii"))
        table.tofile(f)


def xyz(cloud: dict[str, np.ndarray]) -> np.ndarray:
    """取 (N,3) float64 的 XYZ。"""
    return np.stack([cloud["x"], cloud["y"], cloud["z"]], axis=-1).astype(np.float64)
