"""把 KITTI odometry 的 poses/00.txt 转成全组共用的 gt.tum。

KITTI 原始包不能预置进仓库。有人下载 poses（和可选的 times.txt）后，在项目根目录执行：

    py -3 scripts/kitti_poses_to_tum.py

默认会在 data/kitti_00/ 下查找官方文件，写出 data/kitti_00/gt.tum。
该文件很小，生成后可以提交到 Git，三人共用同一份真值。

自检（不依赖真实 KITTI）：

    py -3 scripts/kitti_poses_to_tum.py --selftest
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_OUT = ROOT / "data" / "kitti_00" / "gt.tum"


def _rotation_to_quat(R: np.ndarray) -> tuple[float, float, float, float]:
    """旋转矩阵 → (qx, qy, qz, qw)，并保证 qw >= 0。"""
    m = np.asarray(R, dtype=float).reshape(3, 3)
    t = float(np.trace(m))
    if t > 0.0:
        s = 0.5 / np.sqrt(t + 1.0)
        qw = 0.25 / s
        qx = (m[2, 1] - m[1, 2]) * s
        qy = (m[0, 2] - m[2, 0]) * s
        qz = (m[1, 0] - m[0, 1]) * s
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = 2.0 * np.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2])
        qw = (m[2, 1] - m[1, 2]) / s
        qx = 0.25 * s
        qy = (m[0, 1] + m[1, 0]) / s
        qz = (m[0, 2] + m[2, 0]) / s
    elif m[1, 1] > m[2, 2]:
        s = 2.0 * np.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2])
        qw = (m[0, 2] - m[2, 0]) / s
        qx = (m[0, 1] + m[1, 0]) / s
        qy = 0.25 * s
        qz = (m[1, 2] + m[2, 1]) / s
    else:
        s = 2.0 * np.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1])
        qw = (m[1, 0] - m[0, 1]) / s
        qx = (m[0, 2] + m[2, 0]) / s
        qy = (m[1, 2] + m[2, 1]) / s
        qz = 0.25 * s
    q = np.array([qx, qy, qz, qw], dtype=float)
    q /= np.linalg.norm(q)
    if q[3] < 0.0:
        q = -q
    return float(q[0]), float(q[1]), float(q[2]), float(q[3])


def load_kitti_poses(path: Path) -> np.ndarray:
    """读取 KITTI poses：每行 12 个数 = 3x4 [R|t]，返回 (N, 3, 4)。"""
    rows = []
    for line in path.read_text(encoding="utf-8").splitlines():
        line = line.strip()
        if not line:
            continue
        vals = [float(x) for x in line.split()]
        if len(vals) != 12:
            raise ValueError(f"{path} 中有一行不是 12 列: {line[:80]}")
        rows.append(np.asarray(vals, dtype=float).reshape(3, 4))
    if not rows:
        raise ValueError(f"poses 文件是空的: {path}")
    return np.stack(rows, axis=0)


def load_kitti_times(path: Path | None, n: int) -> np.ndarray:
    """读取 times.txt；没有则用 0.1 * 帧号（odometry 约 10 Hz）。"""
    if path is None or not path.is_file():
        return np.arange(n, dtype=float) * 0.1
    times = []
    for line in path.read_text(encoding="utf-8").splitlines():
        line = line.strip()
        if line:
            times.append(float(line))
    times = np.asarray(times, dtype=float)
    if times.shape[0] != n:
        raise ValueError(
            f"times 行数 {times.shape[0]} 与 poses 行数 {n} 不一致: {path}"
        )
    return times


def write_tum_se3(path: Path, times: np.ndarray, poses_3x4: np.ndarray) -> None:
    """写出完整 3D TUM：timestamp tx ty tz qx qy qz qw。"""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    lines = ["# timestamp tx ty tz qx qy qz qw"]
    for t, T in zip(times, poses_3x4):
        R = T[:, :3]
        x, y, z = (float(T[0, 3]), float(T[1, 3]), float(T[2, 3]))
        qx, qy, qz, qw = _rotation_to_quat(R)
        cols = [
            format(float(t), ".16e"),
            format(x, ".16e"),
            format(y, ".16e"),
            format(z, ".16e"),
            format(qx, ".16e"),
            format(qy, ".16e"),
            format(qz, ".16e"),
            format(qw, ".16e"),
        ]
        lines.append(" ".join(cols))
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def find_default_inputs(root: Path = ROOT / "data" / "kitti_00") -> tuple[Path, Path | None]:
    """在常见落盘位置里找 poses/00.txt 与 times.txt。"""
    pose_candidates = [
        root / "poses" / "00.txt",
        root / "dataset" / "poses" / "00.txt",
        root / "00.txt",
    ]
    poses = next((p for p in pose_candidates if p.is_file()), None)
    if poses is None:
        tried = "\n  ".join(str(p) for p in pose_candidates)
        raise FileNotFoundError(
            "找不到 KITTI poses/00.txt。请先下载 odometry ground truth poses，"
            f"并放到下列之一：\n  {tried}"
        )
    time_candidates = [
        root / "sequences" / "00" / "times.txt",
        root / "dataset" / "sequences" / "00" / "times.txt",
        poses.parent.parent / "sequences" / "00" / "times.txt",
    ]
    times = next((p for p in time_candidates if p.is_file()), None)
    return poses, times


def convert(poses_path: Path, times_path: Path | None, out_path: Path) -> Path:
    poses = load_kitti_poses(poses_path)
    times = load_kitti_times(times_path, poses.shape[0])
    write_tum_se3(out_path, times, poses)
    return out_path


def selftest() -> int:
    tmp = ROOT / "data" / "kitti_00" / "_selftest_poses.txt"
    out = ROOT / "data" / "kitti_00" / "_selftest_gt.tum"
    # 两帧：平移 + 绕 z 转 90°
    c, s = 0.0, 1.0
    lines = [
        "1 0 0 0  0 1 0 0  0 0 1 0",
        f"{c} {-s} 0 1  {s} {c} 0 2  0 0 1 0",
    ]
    tmp.write_text("\n".join(lines) + "\n", encoding="utf-8")
    try:
        convert(tmp, None, out)
        rows = [
            ln for ln in out.read_text(encoding="utf-8").splitlines()
            if ln.strip() and not ln.startswith("#")
        ]
        assert len(rows) == 2
        a = [float(x) for x in rows[0].split()]
        b = [float(x) for x in rows[1].split()]
        assert abs(a[0] - 0.0) < 1e-12 and abs(a[1]) < 1e-12
        assert abs(b[0] - 0.1) < 1e-12
        assert abs(b[1] - 1.0) < 1e-9 and abs(b[2] - 2.0) < 1e-9
        # 绕 z 90° → 四元数约 (0,0,√2/2,√2/2)
        assert abs(abs(b[6]) - np.sqrt(0.5)) < 1e-6
        assert abs(abs(b[7]) - np.sqrt(0.5)) < 1e-6
        print(f"自检通过：写出 {out.relative_to(ROOT)}")
        return 0
    finally:
        if tmp.exists():
            tmp.unlink()
        if out.exists():
            out.unlink()


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description="KITTI poses → 共用 gt.tum")
    parser.add_argument("--poses", type=Path, default=None, help="poses/00.txt 路径")
    parser.add_argument("--times", type=Path, default=None, help="sequences/00/times.txt")
    parser.add_argument("--out", type=Path, default=DEFAULT_OUT, help="输出 gt.tum")
    parser.add_argument("--selftest", action="store_true")
    args = parser.parse_args(argv)
    if args.selftest:
        return selftest()

    if args.poses is None:
        poses_path, times_path = find_default_inputs()
    else:
        poses_path = args.poses
        times_path = args.times
        if times_path is None:
            guess = poses_path.parent.parent / "sequences" / "00" / "times.txt"
            times_path = guess if guess.is_file() else None

    out = convert(poses_path, times_path, args.out)
    n = sum(
        1
        for ln in out.read_text(encoding="utf-8").splitlines()
        if ln.strip() and not ln.startswith("#")
    )
    print(f"已写入 {out} ｜ {n} 帧")
    if times_path is None:
        print("未找到 times.txt，时间戳用 0.1 * 帧号；有 times 时请放到 sequences/00/ 下再跑一次。")
    else:
        print(f"时间戳来自 {times_path}")
    print("生成后可把 gt.tum 提交到 Git，供全组共用。")
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except FileNotFoundError as exc:
        print(exc, file=sys.stderr)
        raise SystemExit(2) from exc
