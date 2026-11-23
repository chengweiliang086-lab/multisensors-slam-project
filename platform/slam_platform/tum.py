"""TUM 轨迹：`timestamp tx ty tz qx qy qz qw`。平面轨迹 tz = 0。"""
from __future__ import annotations

from pathlib import Path

import numpy as np

from .conventions import quat_to_yaw, yaw_to_quat


def _fmt(value: float) -> str:
    return format(float(value), ".16e")


def write_tum(path, times, poses) -> None:
    """把平面位姿写成 TUM 文件。poses 为 (N, 3) = [px, py, theta]。"""
    times = np.asarray(times, dtype=float).reshape(-1)
    poses = np.asarray(poses, dtype=float)
    if poses.ndim != 2 or poses.shape[1] != 3:
        raise ValueError("poses 须为 (N, 3)，列是 px, py, theta")
    if times.shape[0] != poses.shape[0]:
        raise ValueError("times 与 poses 的行数不一致")
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    lines = ["# timestamp tx ty tz qx qy qz qw"]
    for t, pose in zip(times, poses):
        qx, qy, qz, qw = yaw_to_quat(float(pose[2]))
        cols = [
            _fmt(t), _fmt(pose[0]), _fmt(pose[1]), _fmt(0.0),
            _fmt(qx), _fmt(qy), _fmt(qz), _fmt(qw),
        ]
        lines.append(" ".join(cols))
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def read_tum(path) -> tuple[np.ndarray, np.ndarray]:
    """读 TUM 文件。返回 times (N,) 和 poses (N, 3) = [tx, ty, yaw]。"""
    times = []
    poses = []
    for line in Path(path).read_text(encoding="utf-8").splitlines():
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        parts = line.split()
        if len(parts) != 8:
            raise ValueError(f"TUM 行应有 8 列，实际 {len(parts)} 列: {line}")
        nums = [float(p) for p in parts]
        times.append(nums[0])
        yaw = quat_to_yaw(nums[4:8])
        poses.append([nums[1], nums[2], yaw])
    if not times:
        raise ValueError(f"TUM 文件是空的: {path}")
    return np.asarray(times, dtype=float), np.asarray(poses, dtype=float)
