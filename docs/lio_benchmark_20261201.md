# SmartCar LiDAR(-IMU) SLAM 评测报告

**外参、机体系与算法对比（FAST-LIO2 / Point-LIO / DLIO / iG-LIO / GLIM / KISS-SLAM）**

- 数据：`calib_lidar_ins_rgb_20261118_v01_prepared`（2026-11-18，264 s，2642 帧 @10 Hz，IMU 100 Hz）
- 参考：RTK 天线经 INS 姿态杆臂转到 base_link（后轴中心），路径 248.8 m
- 评测：TUM 轨迹，Umeyama 位置对齐，指标为 hRMSE（水平）、3D RMSE、loop、path

---

## 1. 结论

1. 四套 LiDAR-IMU 算法在正确外参下均达到 **0.176–0.293 m** 的水平误差：
   Point-LIO 最好（0.176–0.180 m），其次 DLIO 标定外参（0.201 m）、
   iG-LIO 静态外参（0.207 m）、FAST-LIO2（0.255–0.293 m）。
2. 静态外参与标定外参只差厘米级（hRMSE 0.4–4.7 cm），方向不一致；两者均可使用。
3. KISS-SLAM（纯 LiDAR）0.318 / 0.349 m；GLIM 0.624 / 1.083 m，
   标定外参加重力修正后为 0.619 / 0.762 m。
4. 机体系可以用 `imu_link`（原始 NED）或 `base_link`（z 朝上，需旋转 IMU 数据），
   对应外参见第 3 节；两种配置的结果一致。

---

## 2. 数据与评测方法

**点云**：rslidar C16，Velodyne 布局 `x, y, z, intensity, ring, time`；
`time` 为扫描内相对时间 0–0.1 s，header stamp 为扫描起始时刻。

**IMU**：VX1000，`imu_link`，NED（x 前、y 右、z 下），静止时 `acc.z ≈ −9.81`。

**参考轨迹**：`rtk_lidar_tum.txt`，RTK 固定解（fix mode = 4）的 ENU 位置，
经 INS 航向/姿态把天线杆臂（1.35, 0.03, 1.40 m）转到 base_link。

**指标**：位置 Umeyama 对齐（旋转+平移，不缩放）后计算
`hRMSE = sqrt(mean(‖Δxy‖²))`、`3D RMSE`；`loop` 为首末位置距离，`path` 为路径长度。

---

## 3. 坐标系与正确外参

### 3.1 坐标系定义

| 坐标系 | 轴向 | 安装位置（相对 base_link） |
|---|---|---|
| `base_link` (B) | x 前、y 左、z 上 | 后轴中心 |
| `rslidar` (L) | x 右、y 前、z 上 | B + (1.2, 0, 1.47) m |
| `imu_link` (I) | x 前、y 右、z 下（NED） | B + (0, 0, 0.2) m |

记 `T_a_b` 为把 b 系坐标变换到 a 系的变换（`p_a = R·p_b + t`）；
**平移 t = b 系原点在 a 系下的坐标**。四元数顺序 `[qx, qy, qz, qw]`。

- `T_base_imu`（I→B）：`R = diag(1, −1, −1)`，`t = (0, 0, 0.2)`，`q = (1, 0, 0, 0)`

### 3.2 静态外参

| 变换 | R | t (m) | q (xyzw) |
|---|---|---|---|
| `T_base_lidar`（L→B） | `[[0,1,0],[-1,0,0],[0,0,1]]` | (1.2, 0, 1.47) | (0, 0, −0.707106781, 0.707106781) |
| `T_imu_lidar`（L→I） | `[[0,1,0],[1,0,0],[0,0,-1]]` | (1.2, 0, −1.27) | (0.707106781, 0.707106781, 0, 0) |
| `T_lidar_imu`（I→L） | `[[0,1,0],[1,0,0],[0,0,-1]]` | (0, −1.2, −1.27) | (0.707106781, 0.707106781, 0, 0) |

### 3.3 标定外参（2026-11-17 标定链）

`T_imu_lidar`（L→I）：

```
R = [[ 0.029703175,  0.997433796, -0.065142487],
     [ 0.999393990, -0.030818437, -0.016182613],
     [-0.018148675, -0.064622335, -0.997744747]]
t = (1.153771677, 0.049744817, -1.263433384)
q = (0.717332970, 0.695920817, -0.029028068, -0.016881882)
```

| 变换 | R | t (m) | q (xyzw) |
|---|---|---|---|
| `T_lidar_imu`（I→L） | Rᵀ | (−0.106914995, −1.230923822, −1.184619464) | (0.717332970, 0.695920817, −0.029028068, 0.016881882) |
| `T_base_lidar`（L→B） | `[[0.029703175,0.997433796,-0.065142487],[-0.999393990,0.030818437,0.016182613],[0.018148675,0.064622335,0.997744747]]` | (1.153771677, −0.049744817, 1.463433384) | (0.016881882, −0.029028068, −0.695920817, 0.717332970) |

### 3.4 各算法字段对应

| 算法 | 机体系 | 字段 | 静态 | 标定 |
|---|---|---|---|---|
| FAST-LIO2 | imu_link | `mapping.extrinsic_T` / `extrinsic_R`（L→I） | t=(1.2,0,−1.27) | t=(1.1538,0.0497,−1.2634) |
| Point-LIO | imu_link | `mapping.extrinsic_T` / `extrinsic_R`（L→I） | 同上 | 同上 |
| iG-LIO | imu_link | `extrinsics/imu2lidar/t`、`/r`（按 L→I 使用） | 同上 | 同上 |
| DLIO | base_link | `baselink2lidar`（L→B）、`baselink2imu`（I→B） | t=(1.2,0,1.47) | t=(1.1538,−0.0497,1.4634) |
| GLIM | imu_link | `T_lidar_imu`（I→L） | t=(0,−1.2,−1.27) | t=(−0.1069,−1.2309,−1.1846) |
| KISS-SLAM | LiDAR | 无外参；评测用 `T_lidar_base` 转 base | — | — |

若把 IMU 数据绕 x 轴旋转 180°（`diag(1,−1,−1)`）后送入 FAST-LIO/Point-LIO/iG-LIO，
机体系变为 base_link，外参改用 `T_base_lidar`（静态 t=(1.2,0,1.47)，
标定 t=(1.1538,−0.0497,1.4634)），点云仍保持 rslidar 原始帧。

---

## 4. 结果

### 4.1 总表

hRMSE / 3D RMSE（m），全段 264 s：

| 算法 | 静态 h / 3D | 标定 h / 3D | path 静/标 (m) | loop 静/标 (m) |
|---|---|---|---|---|
| FAST-LIO2 | 0.255 / 0.666 | 0.293 / 1.031 | 250.2 / 249.3 | 1.90 / 2.78 |
| Point-LIO | 0.180 / 0.190 | **0.176 / 0.185** | 264.0 / 261.9 | 1.02 / 1.01 |
| iG-LIO | **0.207 / 0.210** | 0.238 / 0.240 | 259.7 / 259.3 | 0.99 / 0.98 |
| DLIO | 0.248 / 0.643 | **0.201 / 0.277** | 251.8 / 252.1 | 1.87 / 1.04 |
| KISS-SLAM（纯 LiDAR） | 0.318 / 0.349 | — | 251.9 | 1.04 |
| GLIM | 0.624 / 1.083 | 0.692 / 1.465 | 244.4 / 244.8 | 2.40 / 3.60 |
| GLIM + 重力修正 | 0.643 / 1.078 | 0.619 / 0.762 | 244.5 / 244.6 | 2.44 / 1.27 |

注：FAST-LIO/Point-LIO/iG-LIO 的 z-up 版本把 IMU 视为装在 base_link，
0.2 m 安装偏置未建模（残差中约 0.1–0.2 m 属此项）；DLIO 已通过 `baselink2imu` 建模。

![静态外参：四套 LIO 的水平误差着色轨迹](figures/lio_benchmark/fig1_traj_static.png)

![标定外参：四套 LIO 的水平误差着色轨迹](figures/lio_benchmark/fig2_traj_calib.png)

![四套 LIO、KISS、GLIM 的水平误差随时间变化](figures/lio_benchmark/fig3_errors_vs_time.png)

![各算法 hRMSE / 3D RMSE 柱状对比](figures/lio_benchmark/fig4_rmse_bars.png)

---

## 5. KISS-SLAM 与 GLIM

- **KISS-SLAM（纯 LiDAR）**：0.318 / 0.349 m，路径 251.9 m，作为 LiDAR 建图/配准基线。
  四套 LIO 的水平误差都低于 KISS；3D 上 Point-LIO、iG-LIO、DLIO 优于 KISS，
  FAST-LIO2（0.66–1.03 m）高于 KISS（0.35 m），差异主要在垂直方向。
- **GLIM**：静态 0.624 / 1.083 m，标定 0.692 / 1.465 m；对 `T_lidar_imu` 做 3.43°
  重力/地面修正后，标定外参改善到 0.619 / 0.762 m。其残差高于四套 LIO，
  适合作为建图/回环的补充而非主力里程计。

---

## 6. 各算法注意事项

**FAST-LIO2**
- `lidar_type: 2`、`scan_line: 16`、`timestamp_unit: 0`（`time` 为秒）、`blind: 0.5`、
  `extrinsic_est_en: false`；外参按 L→I 填写。
- 关闭 `pcd_save_en`，否则会写整段地图 PCD。
- 在线外参估计对本数据的平移可观测性弱，不建议依赖它校正粗大安装偏差。

**Point-LIO**
- 外参/topic/时间字段同 FAST-LIO2；`gravity` 与 `gravity_init` 设为 `[0, 0, −9.80665]`。
- 本数据上水平与 3D 精度最好，但路径长度偏长约 5–6%，纵向尺度需留意。
- 急转向时可适当调整 `point_filter_num` 与 `filter_size_*`。

**iG-LIO**
- 使用 ROS2 移植版；`odom/time_scale: 1000`（`time` 为秒）；外参按 L→I 填写。
- **必须把 `map/map_frame` 设为 `odom`**（或提供 map→odom TF），否则每帧
  `lookupTransform("map","odom")` 等 1 s 超时，处理频率被拖到 1 Hz。
- 结果 0.207–0.240 m，静态略优于标定。

**DLIO**
- `frames/baselink: base_link`，`baselink2imu = {R=diag(1,−1,−1), t=(0,0,0.2)}`，
  `baselink2lidar = T_base_lidar`；内部已处理 NED→base，无需额外旋转数据。
- 里程计按 IMU 频率输出（~46 Hz），评测时按 header stamp 去重。
- 本数据上标定外参优于静态（0.201 / 0.277 vs 0.248 / 0.643）；
  `computeTimeOffset: false`。

**GLIM**
- 字段为 `T_lidar_imu`（I→L）；对 IMU 机体系不敏感。
- 建议做重力/地面修正（本数据 3.43°），标定外参可改善到 0.619 / 0.762 m。

**KISS-SLAM**
- 纯 LiDAR，无 IMU/外参；评测时用 `T_lidar_base` 把 LiDAR 位姿转到 base。

---

## 7. 复现

- 工作区：`/home/k/SmartCar/slam-bench/lio_ws`（`src/` 算法源码、`configs/` 参数、
  `run_*.sh` 脚本），容器 `lio_bench`（运行）与 `smartcar-slam-bench`（评测/绘图）。
- 轨迹与指标：`/home/k/SmartCar/slam-bench/lio_runs/`（`<algo>_<variant>/odom.tum`、
  `lio_metrics.json`）。
- 评测与绘图：`tools/slam_bench/eval_lio.py`、`tools/slam_bench/plot_lio_report.py`。
- 配置生成：`tools/slam_bench/lio_bench/gen_lio_configs.py`。
