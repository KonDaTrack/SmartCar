# FAST-LIO2 与 FAST-LIVO2 对比（2026-11-18 数据）

- 数据：`calib_lidar_ins_rgb_20261118_v01`（264 s；C16 点云 10 Hz，VX1000 IMU 100 Hz，
  D435i 彩色 640×480 @15 Hz）
- 参考：RTK 天线经 INS 姿态杆臂转到 base_link，路径 248.8 m
- 指标：TUM 轨迹，Umeyama 位置对齐后的 hRMSE / 3D RMSE / loop / path
- 评测脚本：`tools/slam_bench/plot_livo_vs_lio.py`

---

## 1. 结果

| 算法 | 外参 | hRMSE | 3D RMSE | 中位 | p95 | loop | path |
|---|---|---|---|---|---|---|---|
| FAST-LIO2 | 静态 | 0.255 | 0.666 | 0.234 | 0.394 | 1.90 | 250.2 |
| FAST-LIO2 | 标定 | 0.293 | 1.031 | 0.299 | 0.462 | 2.78 | 249.3 |
| FAST-LIVO2 | 静态 | **0.193** | **0.208** | 0.144 | 0.355 | **1.01** | 270.5 |
| FAST-LIVO2 | 标定 | 0.202 | 0.209 | 0.149 | 0.383 | 1.04 | 270.4 |

单位：米。参考路径 248.8 m。

要点：

1. **引入视觉后水平误差降 24%（静态）/ 31%（标定）**，3D 误差降 69% / 80%，
   主要收益在垂直方向（FAST-LIO2 的 3D 明显大于 hRMSE，FAST-LIVO2 两者接近）。
2. **回环误差**从 1.90–2.78 m 降到 1.01–1.04 m。
3. **对外参更不敏感**：FAST-LIVO2 静态与标定只差 0.9 cm（hRMSE），
   FAST-LIO2 差 3.8 cm。
4. **代价是路径长度偏长**：FAST-LIVO2 为 270.5 m（比参考长约 8.7%），
   FAST-LIO2 为 250.2 m（+0.6%）。转弯和纵向尺度上有轻微外扩，
   绝对位置误差不大但累计里程偏大，使用里程计时需注意。

![轨迹与水平误差着色](figures/livo_vs_lio/fig1_traj.png)

![水平误差随时间变化](figures/livo_vs_lio/fig2_errors_vs_time.png)

![hRMSE / 3D RMSE 对比](figures/livo_vs_lio/fig3_rmse_bars.png)

---

## 2. 配置

### 2.1 输入数据

FAST-LIVO2 是 ROS1 包，需要把 ROS2 包转成 ROS1 bag：

- 保留 `/lslidar_point_cloud`、`/imu/data`、`/camera/camera/color/image_raw`
- 点云逐点 `time` 字段由秒改为**微秒**（FAST-LIVO2 的 Velodyne handler 按
  `time / 1000` 得到毫秒）
- 生成脚本：`/home/k/SmartCar/slam-bench/make_livo_bag.py`
  → `livo_bag/calib_lidar_ins_rgb_20261118_v01_livo.bag`（5.4 GB）

### 2.2 外参（两组）

| 字段 | 含义 | 静态 | 标定 |
|---|---|---|---|
| `extrinsic_T` / `extrinsic_R` | `T_imu_lidar`（LiDAR→IMU） | t=(1.2, 0, −1.27) | t=(1.1538, 0.0497, −1.2634) |
| `Rcl` / `Pcl` | `T_cam_lidar`（相机←雷达，彩色光学帧） | t=(0.0649, −0.1950, −0.4455) | 同左 |

- 相机-LiDAR 标定原始结果对应 D435i **红外 infra1**；彩色流与红外在
  `camera_link` 下相差 15 mm / 0.29°，已按 `/tf_static` 换算到彩色光学帧。
- `img_time_offset: 0.040`（VINS 标定得到的 `td_cam_imu`）。
- 相机内参用出厂 `camera_info`：`fx=613.13, fy=611.95, cx=324.36, cy=237.41`，D=0。

### 2.3 FAST-LIO2 侧

沿用之前评测的配置：body = base_link（IMU 数据绕 x 轴旋转 180°），
外参为 `T_base_lidar`（静态 t=(1.2, 0, 1.47) / 标定 t=(1.1538, −0.0497, 1.4634)）。
FAST-LIVO2 的 body 是 `imu_link`，评测时用 0.2 m 杆臂转到 base。

---

## 3. 构建说明（FAST-LIVO2）

上游要求旧版非模板 Sophus；本机使用 ROS 官方包的 `ros-noetic-sophus`
（header-only、模板版），因此对源码做了如下**本地适配**（脚本
`/home/k/SmartCar/slam-bench/lio_src/build_livo.sh`）：

1. 提供转发头 `sophus/se3.h` → `sophus/se3.hpp`、`so3.h` → `so3.hpp`；
2. 旧的具体类型 `SE3` / `Sophus::SE3` → `Sophus::SE3d`；
3. `rotation_matrix()` → `rotationMatrix()`，`Vector6d` → `Sophus::Vector6d`；
4. 去掉同时存在 `using namespace Eigen;` 与 `using namespace Sophus;` 的三处
   （新版 Sophus 也定义了 `Matrix`/`Vector` 别名，会与 Eigen 冲突）；
5. CMake 中去掉硬编码的 `libSophus.so` 链接；
6. 转发头里定义 `SOPHUS_DISABLE_ENSURES`（新版对 SO3 正交性检查到 1e-10，
   而 FAST-LIVO2 传入的矩阵正交精度约 4e-10，旧版可接受）。

依赖：`rpg_vikit`（相机模型）+ `FAST-LIVO2`，容器 `livo_bench`（noetic）。

---

## 4. 注意事项

- FAST-LIVO2 在本数据上路径长度偏长约 8.7%，若下游用里程做里程计或速度估计需校正。
- 彩色相机内参用的是出厂值（D=0），未做彩色镜头的畸变标定；若要进一步提升，
  可标定彩色内参后重跑。
- 本次只跑了 LIVO 模式（`img_en: 1`）；FAST-LIVO2 也支持纯 LIO 模式
  （`img_en: 0`），可用来在同一代码基线下隔离视觉贡献。
- FAST-LIVO2 输出 15 Hz（跟随图像/点云），评测按 header stamp 去重。

---

## 5. 复现

```bash
# 1) 生成 ROS1 bag（含相机）
docker exec smartcar-slam-bench /ws/tools/slam_bench/env.sh \
  python3 /results/make_livo_bag.py

# 2) 生成配置（static / calib）
docker exec smartcar-slam-bench /ws/tools/slam_bench/env.sh \
  python3 /results/make_livo_cfg.py

# 3) 构建（首次）
docker exec -u root livo_bench bash /src/build_livo.sh

# 4) 运行
docker exec livo_bench /src/run_livo.sh static livo 420
docker exec livo_bench /src/run_livo.sh calib  livo 420

# 5) 评测与绘图
docker exec smartcar-slam-bench /ws/tools/slam_bench/env.sh \
  python3 /ws/tools/slam_bench/plot_livo_vs_lio.py
```

轨迹：`/home/k/SmartCar/slam-bench/livo_runs/fastlivo2_{static,calib}_livo/odom.tum`
