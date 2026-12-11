"""B 方向纯视觉平面 SLAM 命令行。"""

import argparse
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from .bundle_adjustment import local_bundle_adjustment
from .camera_data import PROJECT
from .visual_odometry import build_map, run_odometry
from slam_platform import write_tum


@dataclass
class SlamResult:
    times: np.ndarray
    poses: np.ndarray
    landmarks: dict
    reports: list
    prediction_only_frames: int


def run_slam(directory, *, use_ba=True):
    camera, odometry = run_odometry(directory)
    poses, reports = local_bundle_adjustment(camera, odometry) if use_ba else (odometry.poses, [])
    landmarks = build_map(camera, odometry.tracks, poses, odometry.times)[0] if use_ba else odometry.landmarks
    return SlamResult(odometry.times, poses, landmarks, reports,
                      int(np.count_nonzero(odometry.inliers[1:] == 0)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data", type=Path, default=PROJECT / "data" / "loop_seed0")
    parser.add_argument("--out", type=Path, default=Path(__file__).resolve().parent / "est.tum")
    parser.add_argument("--no-ba", action="store_true")
    args = parser.parse_args()
    result = run_slam(args.data, use_ba=not args.no_ba)
    write_tum(args.out, result.times, result.poses)
    print(f"poses={len(result.times)} landmarks={len(result.landmarks)} "
          f"prediction_only={result.prediction_only_frames} ba_windows={len(result.reports)}")


if __name__ == "__main__":
    main()
