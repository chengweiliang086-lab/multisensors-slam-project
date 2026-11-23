"""真值世界：固定路标 + 两圈圆角矩形轨迹。轨迹不使用随机数。"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .conventions import advance_raw, wrap_angle
from .spec import (
    DT,
    LANDMARKS_XY,
    N_LOOPS,
    SPEED,
    START_POSE,
    STRAIGHT_STEPS,
    TURN_STEPS,
    YAW_RATE,
)


@dataclass(frozen=True)
class GroundTruth:
    times: np.ndarray       # (N+1,) 秒，times[0] = 0
    poses: np.ndarray       # (N+1, 3) 航向已折到 (-pi, pi]
    theta_raw: np.ndarray   # (N+1,) 不折返的航向，只给采样器算增量
    v_step: np.ndarray      # (N+1,) 区间 (k-1, k] 上的线速度；下标 0 为 0
    w_step: np.ndarray      # (N+1,) 区间 (k-1, k] 上的角速度


def _segment_table() -> list[tuple[int, float, float]]:
    """每段：(细步数, 线速度, 角速度)。直道与左转交替，重复两圈。"""
    segments: list[tuple[int, float, float]] = []
    for _ in range(N_LOOPS):
        for _side in range(4):
            segments.append((STRAIGHT_STEPS, SPEED, 0.0))
            segments.append((TURN_STEPS, SPEED, float(YAW_RATE)))
    return segments


def build_ground_truth() -> GroundTruth:
    segments = _segment_table()
    n = sum(length for length, _, _ in segments)
    # k * DT。段长是整数步，不在循环里累加时间，避免漂移。
    times = np.arange(n + 1, dtype=float) * DT

    poses_raw = np.empty((n + 1, 3), dtype=float)
    v_step = np.zeros(n + 1, dtype=float)
    w_step = np.zeros(n + 1, dtype=float)
    poses_raw[0] = START_POSE

    k = 0
    for length, v, omega in segments:
        origin = poses_raw[k].copy()
        for i in range(1, length + 1):
            k += 1
            poses_raw[k] = advance_raw(origin, v, omega, i * DT)
            v_step[k] = v
            w_step[k] = omega

    if k != n:
        raise RuntimeError("轨迹步数与段长不一致")

    poses = poses_raw.copy()
    poses[:, 2] = wrap_angle(poses_raw[:, 2])
    return GroundTruth(
        times=times,
        poses=poses,
        theta_raw=poses_raw[:, 2].copy(),
        v_step=v_step,
        w_step=w_step,
    )


def landmarks_xy() -> np.ndarray:
    """(M, 2) 的路标平面坐标。行号就是路标 id。"""
    return LANDMARKS_XY.copy()
