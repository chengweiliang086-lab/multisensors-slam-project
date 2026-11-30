# 共用数据说明

三人只共用这里列出的内容。主实验数字一律来自仿真；KITTI 原始包不进 Git。

## 已内置（克隆后即可用）

| 目录 | 种子 | 噪声 | 用途 |
|---|---|---|---|
| `loop_seed0/` | 0 | 有 | **主数据**：E1–E6、三人总表 |
| `loop_seed0_ideal/` | 0 | 无 | 运动学/接口核对；纯轮速积分误差应接近 0 |

每个仿真目录里有：

```text
sequence.npz       事件 + 真值位姿 + 地图 + meta（估计器读这个）
gt.tum             真值轨迹
meta.json          标定与噪声的可读副本
associations.npz   仅评估脚本可读；估计器禁止打开
```

读取：

```python
from slam_platform import load_sequence, evaluate
seq = load_sequence("data/loop_seed0")
events, gt_poses, gt_map = seq
```

## 重新生成（一般不需要）

规格或平台采样逻辑改了之后，在项目根目录执行：

```text
py -3 scripts/regenerate_shared_data.py
```

会覆盖上面两个目录。改完后全组要一起换成新数据，并在例会里记下日期。

## KITTI `00`

| 文件 | 是否进 Git |
|---|---|
| 图像 / 激光 / IMU 原始包 | **否** |
| `kitti_00/README.md` | 是 |
| `kitti_00/gt.tum` | **可以**：一人用脚本生成后提交，全组共用 |

生成真值（需先有官方 `poses/00.txt`）：

```text
py -3 scripts/kitti_poses_to_tum.py
```

说明见 [kitti_00/README.md](kitti_00/README.md) 与 [../docs/07_公开数据集选型与计划调整.md](../docs/07_公开数据集选型与计划调整.md)。仿真主线闭环后再下图像/激光；做不了就取消公开对照。
