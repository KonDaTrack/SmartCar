# SmartCar LiDAR(-IMU / 视觉) SLAM 算法对比工程

统一目录：`/home/k/SmartCar/slam-bench/algorithm_bench`

本目录汇总 2026-11-18 数据上做过对比的全部算法源码、配置、脚本、轨迹结果和报告。

```
algorithm_bench/
├── src/                 # 算法源码（可直接编译）
├── configs/             # 各组外参/算法配置
│   ├── lio/             # FAST-LIO2 / Point-LIO / iG-LIO / DLIO
│   └── livo/            # FAST-LIVO2 + 相机内参
├── scripts/
│   ├── build/           # 编译脚本（FAST-LIVO2 / Sophus 适配）
│   ├── run/             # 运行脚本（ROS2 LIO、ROS1 LIVO）
│   ├── config/          # 配置生成（外参、z-up/修正版、相机外参）
│   ├── convert/         # ROS2→ROS1 bag、z-up bag
│   ├── eval/            # 轨迹评测与辅助分析
│   └── tools/           # slam_bench 评测/绘图工具（eval_lio.py、plot_*.py 等）
├── results/
│   ├── lio_runs/        # 每条轨迹 odom.tum + 日志
│   ├── livo_runs/
│   ├── figures_lio/     # LIO 对比图
│   ├── figures_livo/    # FAST-LIO2 vs FAST-LIVO2 图
│   └── lio_metrics.json
└── docs/
    ├── lio_benchmark_20261201.md / .pdf     # LIO 全量对比报告
    ├── livo_vs_lio_20261206.md              # FAST-LIO2 vs FAST-LIVO2
    ├── lio_bench_worklog.md                 # 评测工作记录
    └── figures/                             # 报告配图
```

## 1. 算法与源码来源

| 算法 | 上游 | 本目录 | 说明 |
|---|---|---|---|
| FAST-LIO2 | hku-mars/FAST_LIO（ROS2 分支） | `src/FAST_LIO` | LiDAR-IMU |
| Point-LIO | hku-mars/point_lio（ROS2） | `src/Point-LIO` | LiDAR-IMU |
| DLIO | vectr-ucla/direct_lidar_inertial_odometry（feature/ros2） | `src/DLIO` | 直接法 LiDAR-IMU |
| iG-LIO | leenslf/ig_lio（dropLivox-rebased，ROS2 移植） | `src/iG-LIO` | GICP LiDAR-IMU |
| FAST-LIVO2 | hku-mars/FAST-LIVO2 | `src/FAST-LIVO2` | LiDAR-IMU-视觉 |
| livox_ros_driver2 | Livox 官方 | `src/livox_ros_driver2` | FAST-LIO/Point-LIO 的消息依赖 |
| rpg_vikit | xuankuzcr/rpg_vikit | `src/rpg_vikit` | FAST-LIVO2 相机模型依赖 |
| Sophus | strasdat/Sophus | `src/Sophus` | 仅作参考；实际构建使用 ROS 官方 `ros-noetic-sophus` |

GLIM 与 KISS-SLAM 当时直接运行在预装镜像 `smartcar-slam-bench` 中，源码未纳入本目录。

## 2. 外参

完整矩阵、四元数与各算法字段见 `docs/lio_benchmark_20261201.md` 第 3 节。

静态：

| 变换 | t (m) |
|---|---|
| `T_base_lidar`（L→B） | (1.2, 0, 1.47) |
| `T_imu_lidar`（L→I） | (1.2, 0, −1.27) |
| `T_lidar_imu`（I→L） | (0, −1.2, −1.27) |
| `T_base_imu`（I→B） | (0, 0, 0.2)，R=diag(1,−1,−1) |

标定（2026-11-17 标定链）：

| 变换 | t (m) |
|---|---|
| `T_base_lidar` | (1.1538, −0.0497, 1.4634) |
| `T_imu_lidar` | (1.1538, 0.0497, −1.2634) |
| `T_lidar_imu` | (−0.1069, −1.2309, −1.1846) |
| `T_cam_lidar`（彩色帧） | (0.0649, −0.1950, −0.4455) |

FAST-LIVO2 使用 `extrinsic_T/R`（L→I）+ `Rcl/Pcl`（相机←LiDAR）+ `img_time_offset=0.040`；
相机内参用出厂值：fx=613.13, fy=611.95, cx=324.36, cy=237.41, D=0。

## 3. 数据

| 数据 | 路径 |
|---|---|
| 原始 ROS2 包（LiDAR+IMU+彩色） | `/home/k/SmartCar/bags/calib_lidar_ins_rgb_20261118_v01`（5.5 GB） |
| 评测用 prepared ROS2 包 | `/home/k/SmartCar/slam-bench/newdata/calib_lidar_ins_rgb_20261118_v01_prepared`（2.1 GB） |
| z-up 变体（GLIM 机体系对比） | `.../calib_lidar_ins_rgb_20261118_v01_zup` |
| FAST-LIVO2 用 ROS1 包 | `/home/k/SmartCar/slam-bench/livo_bag/calib_lidar_ins_rgb_20261118_v01_livo.bag`（5.4 GB） |

prepared 包相对原始包的改动：只保留 LiDAR/IMU/底盘里程计/tf_static，LiDAR header 从扫描结束
回移到扫描起始（约 −100 ms），并合成 odom→base TF。

## 4. 结果摘要

### 4.1 LiDAR-IMU（正确外参，hRMSE / 3D RMSE，米）

| 算法 | 静态 | 标定 |
|---|---|---|
| FAST-LIO2 | 0.255 / 0.666 | 0.293 / 1.031 |
| Point-LIO | 0.180 / 0.190 | 0.176 / 0.185 |
| iG-LIO | 0.207 / 0.210 | 0.238 / 0.240 |
| DLIO | 0.248 / 0.643 | 0.201 / 0.277 |
| KISS-SLAM（纯 LiDAR） | 0.318 / 0.349 | — |
| GLIM | 0.624 / 1.083 | 0.692 / 1.465 |

### 4.2 FAST-LIO2 vs FAST-LIVO2

| 算法 | 外参 | hRMSE | 3D RMSE | loop | path |
|---|---|---|---|---|---|
| FAST-LIO2 | 静态 | 0.255 | 0.666 | 1.90 | 250.2 |
| FAST-LIO2 | 标定 | 0.293 | 1.031 | 2.78 | 249.3 |
| FAST-LIVO2 | 静态 | 0.193 | 0.208 | 1.01 | 270.5 |
| FAST-LIVO2 | 标定 | 0.202 | 0.209 | 1.04 | 270.4 |

参考路径 248.8 m。

## 5. 复现

容器：

- `lio_bench`：ROS2 humble，FAST-LIO2 / Point-LIO / DLIO / iG-LIO
- `livo_bench`：ROS1 noetic，FAST-LIVO2（构建位于容器内 `/livo_ws`）
- `smartcar-slam-bench`：评测与绘图

```bash
# LiDAR-IMU：生成配置 → 运行 → 评测
docker exec lio_bench python3 /lio_ws/gen_lio_configs.py
docker exec lio_bench /lio_ws/run_zup_all.sh
docker exec smartcar-slam-bench /ws/tools/slam_bench/env.sh \
  python3 /ws/tools/slam_bench/eval_lio.py

# FAST-LIVO2：生成 ROS1 包 → 配置 → 构建 → 运行
docker exec smartcar-slam-bench /ws/tools/slam_bench/env.sh \
  python3 /results/make_livo_bag.py
docker exec smartcar-slam-bench /ws/tools/slam_bench/env.sh \
  python3 /results/make_livo_cfg.py
docker exec -u root livo_bench bash /src/build_livo.sh
docker exec livo_bench /src/run_livo.sh static livo 420
docker exec livo_bench /src/run_livo.sh calib  livo 420

# 绘图
docker exec smartcar-slam-bench /ws/tools/slam_bench/env.sh \
  python3 /ws/tools/slam_bench/plot_livo_vs_lio.py
```

说明：运行脚本里的 `/lio_ws`、`/livo_ws`、`/results`、`/src`、`/bags-bench` 是容器内挂载路径，
对应主机上的 `slam-bench/lio_ws`、`slam-bench/lio_src`、`slam-bench`、`slam-bench/lio_src`、`bags`。
本目录 `src/` 是这些源码的汇总副本；如果改为以本目录为准，把容器挂载和
`scripts/build/build_livo.sh` 里的 `/src` 指到 `algorithm_bench/src` 即可。

## 6. 文档

- `docs/lio_benchmark_20261201.md` / `.pdf`：四套 LiDAR-IMU 算法 + KISS + GLIM 全量对比
- `docs/livo_vs_lio_20261206.md`：FAST-LIO2 vs FAST-LIVO2（含构建适配说明）
- `docs/lio_bench_worklog.md`：评测过程记录
- `docs/figures/`：报告配图
