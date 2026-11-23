"""ATE、RPE、地图误差、NEES、关联精确率/召回率。"""
from __future__ import annotations

from typing import NamedTuple

import numpy as np

from .conventions import wrap_angle
from .tum import read_tum


class EvalResult(NamedTuple):
    ate: float
    rpe: float
    map_error: float


class AssocScore(NamedTuple):
    precision: float
    recall: float


def interpolate_poses(times, poses, query_times) -> np.ndarray:
    """把平面位姿插到 query_times。位置线性插值，航向走最短弧。

    查询时刻超出 times 范围时，该行填 nan。
    """
    times = np.asarray(times, dtype=float).reshape(-1)
    poses = np.asarray(poses, dtype=float)
    query = np.asarray(query_times, dtype=float).reshape(-1)
    out = np.full((query.shape[0], 3), np.nan, dtype=float)
    if times.shape[0] < 2:
        raise ValueError("插值至少需要两个位姿")
    for i, tq in enumerate(query):
        if tq < times[0] - 1e-12 or tq > times[-1] + 1e-12:
            continue
        j = int(np.searchsorted(times, tq, side="left"))
        if j < times.shape[0] and abs(times[j] - tq) <= 1e-9:
            out[i] = poses[j]
            continue
        if j > 0 and abs(times[j - 1] - tq) <= 1e-9:
            out[i] = poses[j - 1]
            continue
        left = j - 1
        if left < 0 or left + 1 >= times.shape[0]:
            continue
        span = times[left + 1] - times[left]
        a = 0.0 if span == 0.0 else (tq - times[left]) / span
        xy = (1.0 - a) * poses[left, :2] + a * poses[left + 1, :2]
        dth = wrap_angle(poses[left + 1, 2] - poses[left, 2])
        th = wrap_angle(poses[left, 2] + a * dth)
        out[i, 0] = xy[0]
        out[i, 1] = xy[1]
        out[i, 2] = th
    return out


def _body_delta(pose_i, pose_j) -> np.ndarray:
    """pose_j 在 pose_i 机体坐标系下的平面位移。"""
    dx = float(pose_j[0] - pose_i[0])
    dy = float(pose_j[1] - pose_i[1])
    c = float(np.cos(pose_i[2]))
    s = float(np.sin(pose_i[2]))
    return np.array([c * dx + s * dy, -s * dx + c * dy], dtype=float)


def evaluate_poses(
    est_times,
    est_poses,
    gt_times,
    gt_poses,
    est_map=None,
    gt_map=None,
    delta: float = 1.0,
) -> EvalResult:
    """在内存里算 ATE、RPE 和地图误差。不估计世界系对齐，仿真共用一个坐标系。"""
    est_times = np.asarray(est_times, dtype=float).reshape(-1)
    est_poses = np.asarray(est_poses, dtype=float)
    gt_on_est = interpolate_poses(gt_times, gt_poses, est_times)
    ok = np.isfinite(gt_on_est[:, 0])
    if not np.any(ok):
        raise ValueError("估计轨迹的时间戳与真值没有重叠")
    diff = est_poses[ok, :2] - gt_on_est[ok, :2]
    ate = float(np.sqrt(np.mean(np.sum(diff * diff, axis=1))))

    rpe = _translational_rpe(est_times, est_poses, gt_times, gt_poses, delta)
    map_error = _map_error(est_map, gt_map)
    return EvalResult(ate, rpe, map_error)


def _translational_rpe(est_times, est_poses, gt_times, gt_poses, delta: float) -> float:
    if not np.isfinite(delta) or delta <= 0.0:
        raise ValueError("delta 必须是正数，单位是秒")
    gt_on_est = interpolate_poses(gt_times, gt_poses, est_times)
    n = est_times.shape[0]
    sq = []
    for i in range(n):
        if not np.isfinite(gt_on_est[i, 0]):
            continue
        target = est_times[i] + delta
        j = int(np.searchsorted(est_times, target, side="left"))
        if j <= i or j >= n:
            continue
        if j > i + 1 and abs(est_times[j - 1] - target) < abs(est_times[j] - target):
            j = j - 1
        if abs(est_times[j] - target) > 0.05:
            continue
        if not np.isfinite(gt_on_est[j, 0]):
            continue
        d_est = _body_delta(est_poses[i], est_poses[j])
        d_gt = _body_delta(gt_on_est[i], gt_on_est[j])
        err = d_est - d_gt
        sq.append(float(err @ err))
    if not sq:
        return float("nan")
    return float(np.sqrt(np.mean(sq)))


def _map_error(est_map, gt_map) -> float:
    if est_map is None or gt_map is None:
        return float("nan")
    est = np.asarray(est_map, dtype=float)
    gt = np.asarray(gt_map, dtype=float)
    if est.shape != gt.shape or est.ndim != 2 or est.shape[1] != 2:
        raise ValueError("est_map 与 gt_map 都须为 (M, 2)，行序与路标 id 一致")
    diff = est - gt
    return float(np.sqrt(np.mean(np.sum(diff * diff, axis=1))))


def evaluate(est_tum, gt_tum, est_map=None, gt_map=None, delta: float = 1.0) -> EvalResult:
    """比较两份 TUM 轨迹。返回 (ate, rpe, map_error)，单位都是米。

    未提供地图时 map_error 为 nan。RPE 默认比较 1 秒内的机体位移。
    """
    est_t, est_p = read_tum(est_tum)
    gt_t, gt_p = read_tum(gt_tum)
    return evaluate_poses(est_t, est_p, gt_t, gt_p, est_map, gt_map, delta=delta)


def nees(x_est, cov, x_gt, angle_idx=(2,)) -> float:
    """归一化估计误差平方 eᵀ P⁻¹ e。

    先算 e = x_est - x_gt，再把 angle_idx 里的分量折到 (-pi, pi]。
    一致的高斯滤波器里，NEES 的期望等于状态维数。
    """
    e = np.asarray(x_est, dtype=float).reshape(-1) - np.asarray(x_gt, dtype=float).reshape(-1)
    e = e.copy()
    for i in angle_idx:
        e[int(i)] = wrap_angle(e[int(i)])
    cov = np.asarray(cov, dtype=float)
    if cov.shape != (e.shape[0], e.shape[0]):
        raise ValueError("cov 的形状须为 (n, n)，n 是状态维数")
    solved = np.linalg.solve(cov, e)
    return float(e @ solved)


def score_associations(estimated_ids, dataset) -> AssocScore:
    """比较估计器给出的路标 id 和 associations.npz。

    estimated_ids 与 events 等长。轮速和 IMU 的位置不参与统计。
    id >= 0 表示关联到该路标，-1 表示判为杂波或放弃关联。
    """
    from .sequence import load_associations

    gt = load_associations(dataset)
    est = np.asarray(estimated_ids, dtype=int).reshape(-1)
    if est.shape[0] != gt.shape[0]:
        raise ValueError(
            f"estimated_ids 长度 {est.shape[0]} 与事件数 {gt.shape[0]} 不一致"
        )
    usable = gt >= -1
    gt_u = gt[usable]
    est_u = est[usable]
    true_pos = (gt_u >= 0) & (est_u == gt_u)
    n_claimed = int(np.sum(est_u >= 0))
    n_gt = int(np.sum(gt_u >= 0))
    n_tp = int(np.sum(true_pos))
    precision = float(n_tp / n_claimed) if n_claimed else float("nan")
    recall = float(n_tp / n_gt) if n_gt else float("nan")
    return AssocScore(precision, recall)
