"""生成一条示例序列，并用真值轨迹自检 ATE / RPE。

    python -m slam_platform --out example_sequence --seed 0
"""
from __future__ import annotations

import argparse
import tempfile
from pathlib import Path

from .metrics import evaluate
from .sequence import generate_sequence, save_sequence


def _self_check(seed: int) -> None:
    a = generate_sequence(seed=seed, noise=True)
    b = generate_sequence(seed=seed, noise=True)
    if len(a.events) != len(b.events):
        raise SystemExit("同一种子两次生成的事件数不同")
    for ea, eb in zip(a.events, b.events):
        if ea[0] != eb[0] or ea[1] != eb[1] or not (ea[2] == eb[2]).all():
            raise SystemExit("同一种子两次生成的观测不一致")
    if not (a.gt_poses == b.gt_poses).all():
        raise SystemExit("真值轨迹不一致")

    with tempfile.TemporaryDirectory() as tmp:
        directory = save_sequence(a, Path(tmp) / "seq")
        ate, rpe, _map_error = evaluate(directory / "gt.tum", directory / "gt.tum")
    if abs(ate) > 1e-9 or abs(rpe) > 1e-9:
        raise SystemExit(f"真值对真值的误差不为 0: ATE={ate}, RPE={rpe}")
    print(f"自检通过：事件 {len(a.events)} 条，ATE={ate:.3e} m，RPE={rpe:.3e} m")


def main() -> None:
    parser = argparse.ArgumentParser(description="生成 SLAM 平台的仿真序列")
    parser.add_argument("--out", type=Path, default=None, help="输出目录；省略则只做自检")
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--no-noise", action="store_true")
    args = parser.parse_args()
    _self_check(args.seed)
    if args.out is not None:
        seq = generate_sequence(seed=args.seed, noise=not args.no_noise)
        save_sequence(seq, args.out)
        print(f"已写入 {args.out.resolve()}")


if __name__ == "__main__":
    main()
