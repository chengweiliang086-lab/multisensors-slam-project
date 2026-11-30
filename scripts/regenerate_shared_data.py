"""重新生成三人共用的仿真序列（覆盖 data/loop_seed0 与 loop_seed0_ideal）。

在项目根目录执行：
    py -3 scripts/regenerate_shared_data.py
"""
from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PLATFORM = ROOT / "platform"
sys.path.insert(0, str(PLATFORM))

from slam_platform import evaluate, generate_sequence, save_sequence  # noqa: E402


def _write(name: str, seed: int, noise: bool) -> Path:
    out = ROOT / "data" / name
    seq = generate_sequence(seed=seed, noise=noise)
    save_sequence(seq, out)
    ate, rpe, _ = evaluate(out / "gt.tum", out / "gt.tum")
    if abs(ate) > 1e-9 or abs(rpe) > 1e-9:
        raise SystemExit(f"{name}: 真值自检失败 ATE={ate} RPE={rpe}")
    print(
        f"已写入 {out.relative_to(ROOT)} ｜ 事件 {len(seq.events)} ｜ "
        f"路标 {seq.gt_map.shape[0]} ｜ seed={seed} noise={noise}"
    )
    return out


def main() -> int:
    _write("loop_seed0", seed=0, noise=True)
    _write("loop_seed0_ideal", seed=0, noise=False)
    print("完成。三人请直接读 data/loop_seed0，不要各自另生成主数据。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
