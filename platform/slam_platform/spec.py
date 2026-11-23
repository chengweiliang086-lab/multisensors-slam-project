"""平台里全部物理常量的唯一来源。估计器不要在自己的代码里再抄一份。"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

FORMAT_VERSION = 1

# 仿真时钟：100 Hz 细网格。轮速 / 相机 / 激光的周期都是它的整数倍，
# 因此每一小段采样都落在同一段匀速或匀角速度运动里。
IMU_HZ = 100.0
DT = 1.0 / IMU_HZ

# 两圈圆角矩形。直道 20 s，转弯 3.2 s（320 个细步），转角正好是 pi/2。
N_LOOPS = 2
STRAIGHT_STEPS = 2000
TURN_STEPS = 320
SPEED = 1.0  # m/s
# 转弯角速度，使 TURN_STEPS 个细步刚好转过 pi/2。
YAW_RATE = (np.pi / 2.0) / (TURN_STEPS * DT)

START_POSE = np.array([8.0, 8.0, 0.0], dtype=float)  # px, py, theta
WORLD_SIZE = 50.0  # 米，世界是 [0, WORLD_SIZE] × [0, WORLD_SIZE]

# 路标高度（世界系 z）。2D 地图只存 xy，相机用这个高度做投影。
LANDMARK_Z = 1.2

# 16 个在轨迹内侧，8 个在外侧。id 就是这个数组的行号，0..23。
LANDMARKS_XY = np.array(
    [
        [12.0, 14.0], [12.0, 18.0], [12.0, 22.0], [12.0, 26.0],
        [16.0, 14.0], [16.0, 18.0], [16.0, 22.0], [16.0, 26.0],
        [20.0, 14.0], [20.0, 18.0], [20.0, 22.0], [20.0, 26.0],
        [24.0, 14.0], [24.0, 18.0], [24.0, 22.0], [24.0, 26.0],
        [2.0, 8.0], [40.0, 8.0], [40.0, 32.0], [2.0, 32.0],
        [8.0, 2.0], [30.0, 2.0], [8.0, 45.0], [30.0, 45.0],
    ],
    dtype=float,
)

SENSOR_IDS = ("imu", "wheel_odom", "lidar_rb", "cam_px")
# 同一时刻的事件按这个顺序排列。
SENSOR_RANK = {name: i for i, name in enumerate(SENSOR_IDS)}

# 关联真值里的哨兵。估计器看不到这些数。
ASSOC_CLUTTER = -1
ASSOC_NONE = -2  # 轮速和 IMU 没有路标关联

# 每种噪声一条 SeedSequence，互不影响。
STREAM_ID = {
    "wheel_odom": 11,
    "lidar_rb": 12,
    "lidar_clutter": 13,
    "cam_px": 14,
    "imu": 15,
}


@dataclass(frozen=True)
class WheelSpec:
    rate_hz: float = 10.0
    sigma_trans: float = 0.005  # 米 / 每次采样
    sigma_rot: float = 0.002    # 弧度 / 每次采样


@dataclass(frozen=True)
class LidarSpec:
    rate_hz: float = 5.0
    min_range: float = 0.2
    max_range: float = 25.0
    sigma_range: float = 0.05   # 米
    sigma_bearing: float = 0.01  # 弧度
    clutter_prob: float = 0.2   # 每次扫描额外产生一条杂波的概率


@dataclass(frozen=True)
class CameraSpec:
    rate_hz: float = 10.0
    width: int = 640
    height: int = 480
    fx: float = 300.0
    fy: float = 300.0
    cx: float = 320.0
    cy: float = 240.0
    max_range: float = 25.0
    sigma_px: float = 1.0
    # 相机在机体坐标系中的位置（米）：前 0.1，上 0.5。
    t_bc: tuple[float, float, float] = (0.10, 0.0, 0.50)


@dataclass(frozen=True)
class ImuSpec:
    rate_hz: float = 100.0
    sigma_gyro: float = 0.005  # rad/s，离散白噪声
    sigma_acc: float = 0.05    # m/s^2，离散白噪声
    g: float = 9.81


WHEEL = WheelSpec()
LIDAR = LidarSpec()
CAMERA = CameraSpec()
IMU = ImuSpec()

# 相机坐标轴在机体坐标系下的方向，按列排列：
# 相机 x 向右 = 机体 -y，相机 y 向下 = 机体 -z，相机 z 向前 = 机体 +x。
R_BC = np.array(
    [
        [0.0, 0.0, 1.0],
        [-1.0, 0.0, 0.0],
        [0.0, -1.0, 0.0],
    ],
    dtype=float,
)


def ticks_per_sample(rate_hz: float) -> int:
    """该传感器每隔多少个细步产生一次读数。必须整除。"""
    step = int(round(IMU_HZ / rate_hz))
    if abs(IMU_HZ / step - rate_hz) > 1e-9:
        raise ValueError(f"采样率 {rate_hz} Hz 不能整除 {IMU_HZ} Hz 网格")
    return step
