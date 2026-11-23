"""坐标、角度和轮式运动学。全组共用这一份，不要在估计器里重写。"""
from __future__ import annotations

import numpy as np

# 角度区间 (-pi, pi]。恰好落在 -pi 的值提升到 +pi，这样 ±pi 只有一种表示。
def wrap_angle(a):
    """把角度折到 (-pi, pi]。标量和数组都可以。"""
    arr = np.asarray(a, dtype=float)
    out = (arr + np.pi) % (2.0 * np.pi) - np.pi
    out = np.where(out == -np.pi, np.pi, out)
    if out.shape == ():
        return float(out)
    return out


def yaw_to_quat(yaw: float) -> tuple[float, float, float, float]:
    """平面航向 → 四元数 (qx, qy, qz, qw)，并保证 qw >= 0。"""
    half = 0.5 * float(yaw)
    qx, qy = 0.0, 0.0
    qz = float(np.sin(half))
    qw = float(np.cos(half))
    if qw < 0.0:
        qx, qy, qz, qw = -qx, -qy, -qz, -qw
    return qx, qy, qz, qw


def quat_to_yaw(q) -> float:
    """四元数 (qx, qy, qz, qw) → 航向，结果在 (-pi, pi]。"""
    qx, qy, qz, qw = (float(v) for v in q)
    yaw = np.arctan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
    return wrap_angle(yaw)


def yaw_rotation(theta: float) -> np.ndarray:
    """机体 → 世界 的旋转矩阵。机体 x 向前，y 向左，z 向上。"""
    c = float(np.cos(theta))
    s = float(np.sin(theta))
    return np.array(
        [[c, -s, 0.0],
         [s, c, 0.0],
         [0.0, 0.0, 1.0]],
        dtype=float,
    )


def advance_raw(pose, v: float, omega: float, tau: float) -> np.ndarray:
    """以恒定线速度 v、角速度 omega 前进时间 tau。航向不折返。

    直线走欧拉闭式；转弯走圆弧闭式。tau=1 且 v=弧长、omega=转角时，
    就是一次单轮模型步进。
    """
    x, y, th = (float(pose[0]), float(pose[1]), float(pose[2]))
    if abs(omega) < 1e-15:
        return np.array(
            [x + v * np.cos(th) * tau,
             y + v * np.sin(th) * tau,
             th],
            dtype=float,
        )
    th2 = th + omega * tau
    radius = v / omega
    return np.array(
        [x + radius * (np.sin(th2) - np.sin(th)),
         y - radius * (np.cos(th2) - np.cos(th)),
         th2],
        dtype=float,
    )


def propagate_unicycle(pose, delta_s: float, delta_theta: float) -> np.ndarray:
    """用一条轮速读数把平面位姿推进一步。返回的航向已折到 (-pi, pi]。

    delta_s 是这段时间的弧长（米），delta_theta 是航向增量（弧度）。
    噪声为零、且这段时间内角速度恒定时，重复调用可以还原真值轨迹。
    """
    raw = advance_raw(pose, float(delta_s), float(delta_theta), 1.0)
    raw[2] = wrap_angle(raw[2])
    return raw
