# LiDAR-IMU SLAM 评测工作记录（2026-12-01）

完整报告（含外参矩阵、论文风格图和逐算法说明）：[`docs/lio_benchmark_20261201.md`](../../../docs/lio_benchmark_20261201.md)

数据：`calib_lidar_ins_rgb_20261118_v01_prepared`（264 s，10 Hz 点云，100 Hz IMU，
IMU 为 NED）。参考：RTK 天线经 INS 姿态杆臂转到 base_link，路径 248.8 m。
评测：Umeyama 位置对齐后的 hRMSE / 3D RMSE。

## 结论

1. 正确外参下，四套 LIO 的水平误差为 0.176–0.293 m；Point-LIO 最好，
   其次是 DLIO（标定）与 iG-LIO（静态）。
2. 静态与标定外参只差厘米级（hRMSE 0.4–4.7 cm），方向不一致；
   外参选择不是当前精度瓶颈。
3. 早期出现的 ~1.1 m 误差**不是机体系问题**，而是把 `T_lidar_imu` 的平移
   `(0,−1.2,−1.27)` 当成了 FAST-LIO/Point-LIO/iG-LIO 需要的 `T_imu_lidar`
   平移 `(1.2,0,−1.27)`，造成 1.7 m 杆臂误差。已在 3.5 节说明。
4. GLIM 对机体系不敏感，残差 0.62 m；KISS-SLAM（纯 LiDAR）0.318 m。

## 结果（z-up 机体系，正确外参）

| 算法 | 静态 h / 3D | 标定 h / 3D | path 静/标 |
|---|---|---|---|
| FAST-LIO2 | 0.255 / 0.666 | 0.293 / 1.031 | 250.2 / 249.3 |
| Point-LIO | 0.180 / 0.190 | **0.176 / 0.185** | 264.0 / 261.9 |
| iG-LIO | **0.207 / 0.210** | 0.238 / 0.240 | 259.7 / 259.3 |
| DLIO | 0.248 / 0.643 | **0.201 / 0.277** | 251.8 / 252.1 |
| KISS-SLAM | 0.318 / 0.349 | — | 251.9 |
| GLIM | 0.624 / 1.083 | 0.692 / 1.465 | 244.4 / 244.8 |

GLIM 加 3.43° 重力修正后：静态 0.643 / 1.078，标定 0.619 / 0.762。

## 机体系验证（静态外参）

| 算法 | NED（body=imu_link，正确 L→I 平移） | z-up（body=base_link，T_base_lidar） |
|---|---|---|
| FAST-LIO2 | 0.274 / 1.016 | 0.255 / 0.666 |
| Point-LIO | 0.176 / 0.188 | 0.180 / 0.190 |
| iG-LIO | 0.219 / 0.222 | 0.207 / 0.210 |

差异在厘米级 → 机体系不是误差源。

## 外参平移方向陷阱（实测）

FAST-LIO 静态外参：

| 填写 | hRMSE | 3D |
|---|---|---|
| `(0,−1.2,−1.27)`（I→L 平移，错） | 1.124 | 1.546 |
| `(1.2,0,−1.27)`（L→I 平移，对） | 0.274 | 1.016 |
| IMU 旋到 base + `T_base_lidar` | 0.255 | 0.666 |

正确外参见完整报告 3.2/3.3 节；关键自查：`T_imu_lidar` 的平移应约等于
“雷达原点在 IMU 下的坐标” ≈ (1.2, 0, −1.27)。

## 复现

工作区 `/home/k/SmartCar/slam-bench/lio_ws`（容器 `lio_bench`），
轨迹在 `/home/k/SmartCar/slam-bench/lio_runs/`。

```bash
# 生成两组外参、四套算法的配置
docker exec lio_bench python3 /lio_ws/gen_lio_configs.py

# 正确机体系（z-up）
docker exec lio_bench /lio_ws/run_zup_all.sh          # pointlio / iglio static
docker exec lio_bench /lio_ws/run_zup_calib_all.sh    # pointlio / iglio calib
docker exec lio_bench /lio_ws/run_fastlio_zup_var.sh static
docker exec lio_bench /lio_ws/run_fastlio_zup_var.sh calib
# DLIO 已按 baselink=base_link 正确配置，直接用 run_all.sh 的两组 dlio_* 结果

# 修正后的 NED 机体系（验证用）
docker exec lio_bench /lio_ws/run_fix.sh fastlio
docker exec lio_bench /lio_ws/run_fix_all.sh

# 评测与绘图（smartcar-slam-bench 容器）
docker exec smartcar-slam-bench /ws/tools/slam_bench/env.sh \
  python3 /ws/tools/slam_bench/eval_lio.py
docker exec smartcar-slam-bench /ws/tools/slam_bench/env.sh \
  python3 /ws/tools/slam_bench/plot_lio_report.py
```
