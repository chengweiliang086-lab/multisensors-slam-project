"""实验记录。没有写进这张表的数字，不算平台上的一次实验。"""
from __future__ import annotations

import csv
from datetime import date
from pathlib import Path


HEADER = ("日期", "实验名", "数据集", "种子", "ATE_m", "RPE_m", "地图误差_m", "耗时_s", "备注")


def append_experiment(
    csv_path,
    *,
    name: str,
    seed: int,
    ate: float,
    rpe: float,
    elapsed_s: float,
    map_error: float = float("nan"),
    dataset: str = "",
    note: str = "",
    when: str | None = None,
) -> None:
    """追加一行。文件不存在时先写表头。编码是 utf-8-sig，方便用 Excel 打开。"""
    path = Path(csv_path)
    path.parent.mkdir(parents=True, exist_ok=True)
    new_file = not path.exists() or path.stat().st_size == 0
    with path.open("a", encoding="utf-8-sig", newline="") as fh:
        writer = csv.writer(fh)
        if new_file:
            writer.writerow(HEADER)
        writer.writerow([
            when or date.today().isoformat(),
            name,
            dataset,
            int(seed),
            f"{float(ate):.6g}",
            f"{float(rpe):.6g}",
            f"{float(map_error):.6g}",
            f"{float(elapsed_s):.6g}",
            note,
        ])
