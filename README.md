# SLAM 大作业

三人共用一套仿真和评估，各自按一种传感器写估计器。平台在 `platform/`，文档在 `docs/`。估计器放在本目录下各自的文件夹里，不要改 `platform/slam_platform/` 的接口。

## 文档先看哪份

写代码的人先看 [docs/接口文档.md](docs/接口文档.md) 第 0 节，里面有导入方式、共享数据目录和三条线各自读哪些传感器。

排期和分工以这两份为准：

- [docs/05_SLAM大作业_四周压缩版执行计划.md](docs/05_SLAM大作业_四周压缩版执行计划.md)
- [docs/04_SLAM大作业_四周进度表.md](docs/04_SLAM大作业_四周进度表.md)

其余计划文档：

| 文件 | 内容 |
|---|---|
| [00_SLAM大作业_总体方案与分工.md](docs/00_SLAM大作业_总体方案与分工.md) | 共享内核和三条传感器线 |
| [01_SLAM大作业_进度表.md](docs/01_SLAM大作业_进度表.md) | 六周加长路径；当前不按这份执行 |
| [02_SLAM大作业_接口与验收契约.md](docs/02_SLAM大作业_接口与验收契约.md) | 早期接口草案。平台已实现的部分以 `接口文档.md` 为准 |
| [03_SLAM大作业_任务书.md](docs/03_SLAM大作业_任务书.md) | 每人的任务 |
| [06_SLAM大作业_出彩点清单.md](docs/06_SLAM大作业_出彩点清单.md) | 报告里可以展开的点 |

## 环境与运行

Python 3.11。在项目根目录安装依赖：

```text
py -3 -m pip install -r requirements.txt
```

然后进入 `platform` 目录：

```text
py -3 -m unittest test_platform
py -3 -m slam_platform --out ..\data\loop_seed0 --seed 0
```

第一行确认环境。第二行生成全组共用的一份序列。三个人都读 `data/loop_seed0`，不要各自再生成一份来比误差。无噪声对照数据：

```text
py -3 -m slam_platform --out ..\data\loop_seed0_ideal --seed 0 --no-noise
```

## 目录

```text
SLAM_Project/
  README.md
  requirements.txt 依赖，目前只有 numpy
  docs/            计划与接口文档
  platform/        仿真、轨迹读写、ATE/RPE
  data/            生成出来的序列（运行上面的命令后出现）
  track_lidar/     激光估计器，自行建立
  track_visual/    视觉估计器，自行建立
  track_vio/       视觉惯性估计器，自行建立
```
