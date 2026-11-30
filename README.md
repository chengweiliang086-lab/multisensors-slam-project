# SLAM 大作业

三人共用一套仿真和评估，各自按一种传感器写估计器。平台在 `platform/`，文档在 `docs/`。估计器放在本目录下各自的文件夹里，不要改 `platform/slam_platform/` 的接口。

## 文档先看哪份

写代码的人先看 [docs/接口文档.md](docs/接口文档.md) 第 0 节，里面有导入方式、共享数据目录和三条线各自读哪些传感器。

排期和分工以这三份为准：

- [docs/05_SLAM大作业_四周压缩版执行计划.md](docs/05_SLAM大作业_四周压缩版执行计划.md)
- [docs/04_SLAM大作业_四周进度表.md](docs/04_SLAM大作业_四周进度表.md)
- [docs/07_公开数据集选型与计划调整.md](docs/07_公开数据集选型与计划调整.md)（仿真为主；三人共选公开对照 KITTI `00`）

其余计划文档：

| 文件 | 内容 |
|---|---|
| [00_SLAM大作业_总体方案与分工.md](docs/00_SLAM大作业_总体方案与分工.md) | 共享平台与三条传感器线 |
| [01_SLAM大作业_进度表.md](docs/01_SLAM大作业_进度表.md) | 六周加长路径；当前不按这份执行 |
| [02_SLAM大作业_接口与验收契约.md](docs/02_SLAM大作业_接口与验收契约.md) | 估计器侧草案（滤波/BA/关联）。平台以 `接口文档.md` 为准；角度约定为 `±π → +π` |
| [03_SLAM大作业_任务书.md](docs/03_SLAM大作业_任务书.md) | 每人的任务 |
| [06_SLAM大作业_出彩点清单.md](docs/06_SLAM大作业_出彩点清单.md) | 报告里可以展开的点 |
| [07_公开数据集选型与计划调整.md](docs/07_公开数据集选型与计划调整.md) | 三人共选数据集：仿真 + KITTI `00` |

## 环境与运行

Python 3.11。在项目根目录安装依赖：

```text
py -3 -m pip install -r requirements.txt
```

克隆后直接使用已内置的 `data/loop_seed0`（主数据）和 `data/loop_seed0_ideal`（无噪声对照）。说明见 [data/README.md](data/README.md)。

进入 `platform` 做自检：

```text
py -3 -m unittest test_platform
```

只有平台规格变更时才重新生成共用数据：

```text
py -3 scripts/regenerate_shared_data.py
```

看路标、真值轨迹和当前观测（在项目根目录）：

```text
py -3 app_gui.py
py -3 app_gui.py --data data/loop_seed0
py -3 app_gui.py --selftest
```

界面里可以改种子、开关噪声、播放时间轴。若序列目录里有 `est.tum`，会叠画估计轨迹。

## 目录

```text
SLAM_Project/
  README.md
  requirements.txt 依赖：numpy、matplotlib
  app_gui.py       简单可视化（Tkinter + matplotlib）
  docs/            计划与接口文档
  platform/        仿真、轨迹读写、ATE/RPE
  data/            已内置仿真；KITTI 说明在 data/kitti_00/README.md
  scripts/         重新生成共用仿真的脚本
  track_lidar/     激光估计器，自行建立
  track_visual/    视觉估计器，自行建立
  track_vio/       视觉惯性估计器，自行建立
```

## 数据集（三人共选）

| 用途 | 数据 | 是否进 Git |
|---|---|---|
| 主数据 / 总表 | `data/loop_seed0` | 是（约数 MB） |
| 无噪声对照 | `data/loop_seed0_ideal` | 是 |
| 公开对照（可选） | `data/kitti_00` 原始包 | 否；只跟踪 README，本机下载 |

D12 主线闭环后再做 KITTI。细则见 [docs/07](docs/07_公开数据集选型与计划调整.md) 与 [data/kitti_00/README.md](data/kitti_00/README.md)。
