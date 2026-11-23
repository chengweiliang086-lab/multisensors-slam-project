"""生成、保存、读取一条仿真序列。

load_sequence 只打开 sequence.npz，不读取 associations.npz。
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np

from .sensors import sample_sensors
from .spec import (
    ASSOC_CLUTTER,
    ASSOC_NONE,
    CAMERA,
    FORMAT_VERSION,
    IMU,
    LANDMARK_Z,
    LIDAR,
    R_BC,
    SENSOR_IDS,
    WHEEL,
    WORLD_SIZE,
)
from .world import build_ground_truth, landmarks_xy

Z_WIDTH = 6  # IMU 是最长的测量，其余用 nan 补齐后存盘


class Sequence:
    """一条仿真。直接迭代时只交出 events、gt_poses、gt_map 这三项。"""

    def __init__(self, events, gt_poses, gt_map, gt_times, meta, associations):
        self.events = events
        self.gt_poses = np.asarray(gt_poses, dtype=float)
        self.gt_map = np.asarray(gt_map, dtype=float)
        self.gt_times = np.asarray(gt_times, dtype=float)
        self.meta = meta
        # 仅供 save_sequence 写旁路文件。估计器不要读这个属性。
        self._associations = None if associations is None else np.asarray(associations, dtype=np.int32)

    def __iter__(self):
        yield self.events
        yield self.gt_poses
        yield self.gt_map


def _meta(seed: int, noise: bool, sensors: tuple[str, ...]) -> dict:
    return {
        "format_version": FORMAT_VERSION,
        "dataset": "rounded_rect_2loops",
        "seed": int(seed),
        "noise": bool(noise),
        "sensors": list(sensors),
        "t0": 0.0,
        "world_size_m": WORLD_SIZE,
        "n_loops": 2,
        "landmark_z_m": LANDMARK_Z,
        "event_order": list(SENSOR_IDS),
        "z_layout": {
            "wheel_odom": ["delta_s", "delta_theta"],
            "lidar_rb": ["range", "bearing"],
            "cam_px": ["u", "v"],
            "imu": ["wx", "wy", "wz", "ax", "ay", "az"],
        },
        "angle_index": {
            "wheel_odom": [1],
            "lidar_rb": [1],
            "cam_px": [],
            "imu": [],
        },
        "assoc_sentinels": {"clutter": ASSOC_CLUTTER, "not_landmark": ASSOC_NONE},
        "wheel": {
            "rate_hz": WHEEL.rate_hz,
            "sigma_trans_m": WHEEL.sigma_trans,
            "sigma_rot_rad": WHEEL.sigma_rot,
        },
        "lidar": {
            "rate_hz": LIDAR.rate_hz,
            "min_range_m": LIDAR.min_range,
            "max_range_m": LIDAR.max_range,
            "sigma_range_m": LIDAR.sigma_range,
            "sigma_bearing_rad": LIDAR.sigma_bearing,
            "clutter_prob": LIDAR.clutter_prob,
        },
        "camera": {
            "rate_hz": CAMERA.rate_hz,
            "width": CAMERA.width,
            "height": CAMERA.height,
            "fx": CAMERA.fx,
            "fy": CAMERA.fy,
            "cx": CAMERA.cx,
            "cy": CAMERA.cy,
            "max_range_m": CAMERA.max_range,
            "sigma_px": CAMERA.sigma_px,
            "t_bc_m": list(CAMERA.t_bc),
            "R_bc": R_BC.tolist(),
        },
        "imu": {
            "rate_hz": IMU.rate_hz,
            "sigma_gyro": IMU.sigma_gyro,
            "sigma_acc": IMU.sigma_acc,
            "g": IMU.g,
        },
    }


def generate_sequence(seed: int = 0, sensors: tuple[str, ...] = SENSOR_IDS, noise: bool = True) -> Sequence:
    """生成一条序列。真值轨迹与种子无关；种子只决定各传感器的噪声子流。"""
    gt = build_ground_truth()
    landmarks = landmarks_xy()
    events, assoc = sample_sensors(gt, landmarks, seed, tuple(sensors), noise)
    return Sequence(
        events=events,
        gt_poses=gt.poses,
        gt_map=landmarks,
        gt_times=gt.times,
        meta=_meta(seed, noise, tuple(sensors)),
        associations=assoc,
    )


def _directory(path) -> Path:
    p = Path(path)
    if p.is_dir():
        return p
    if p.name == "sequence.npz":
        return p.parent
    raise FileNotFoundError(f"找不到序列目录: {path}")


def save_sequence(seq: Sequence, directory) -> Path:
    """写成 sequence.npz、gt.tum、meta.json，以及旁路的 associations.npz。"""
    from .tum import write_tum

    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    n = len(seq.events)
    if seq._associations is None:
        raise RuntimeError(
            "load_sequence 的结果不能再保存：关联真值不在这条返回值里。"
            "请保存 generate_sequence 生成的对象。"
        )
    if seq._associations.shape[0] != n:
        raise RuntimeError("关联真值行数与事件数不一致")
    t = np.empty(n, dtype=float)
    sensor = np.empty(n, dtype="U16")
    z = np.full((n, Z_WIDTH), np.nan, dtype=float)
    z_dim = np.empty(n, dtype=np.int8)
    for i, (ti, name, zi) in enumerate(seq.events):
        t[i] = ti
        sensor[i] = name
        z_dim[i] = zi.shape[0]
        z[i, : zi.shape[0]] = zi
    meta_text = json.dumps(seq.meta, ensure_ascii=False, indent=2)
    meta_bytes = np.frombuffer(meta_text.encode("utf-8"), dtype=np.uint8).copy()
    np.savez_compressed(
        directory / "sequence.npz",
        t=t,
        sensor=sensor,
        z=z,
        z_dim=z_dim,
        gt_t=seq.gt_times,
        gt_pose=seq.gt_poses,
        gt_map=seq.gt_map,
        meta_json=meta_bytes,
    )
    np.savez_compressed(
        directory / "associations.npz",
        landmark_id=seq._associations,
        notice=np.asarray(
            "评估脚本专用。估计器禁止读取本文件，也禁止调用 load_associations。"
        ),
    )
    write_tum(directory / "gt.tum", seq.gt_times, seq.gt_poses)
    (directory / "meta.json").write_text(meta_text + "\n", encoding="utf-8")
    return directory


def load_sequence(path) -> Sequence:
    """读取一条序列。返回值可解包为 events, gt_poses, gt_map。

    不打开 associations.npz。解包之后若还需要时间戳或标定，用返回对象的
    gt_times 和 meta 属性。
    """
    directory = _directory(path)
    with np.load(directory / "sequence.npz", allow_pickle=False) as blob:
        meta = json.loads(bytes(blob["meta_json"]).decode("utf-8"))
        if int(meta["format_version"]) != FORMAT_VERSION:
            raise ValueError(f"不认识的序列版本: {meta['format_version']}")
        t = np.asarray(blob["t"], dtype=float)
        sensor = np.asarray(blob["sensor"])
        z = np.asarray(blob["z"], dtype=float)
        z_dim = np.asarray(blob["z_dim"], dtype=int)
        gt_poses = np.asarray(blob["gt_pose"], dtype=float)
        gt_map = np.asarray(blob["gt_map"], dtype=float)
        gt_times = np.asarray(blob["gt_t"], dtype=float)
    events = []
    for i in range(t.shape[0]):
        dim = int(z_dim[i])
        events.append((float(t[i]), str(sensor[i]), z[i, :dim].copy()))
    # 估计器路径上这里故意没有关联数组。
    return Sequence(
        events=events,
        gt_poses=gt_poses,
        gt_map=gt_map,
        gt_times=gt_times,
        meta=meta,
        associations=None,
    )


def load_associations(path) -> np.ndarray:
    """读取与 events 对齐的路标 id。只给评估脚本用。

    >= 0 是路标 id，-1 是激光杂波，-2 表示这条事件不是路标观测。
    """
    directory = _directory(path)
    with np.load(directory / "associations.npz", allow_pickle=False) as blob:
        return np.asarray(blob["landmark_id"], dtype=np.int32)
