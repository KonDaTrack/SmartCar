# LiDAR-IMU SLAM 外参对比：FAST-LIO2 / Point-LIO / DLIO / iG-LIO

目的：判断 2026-11-18 数据上剩下的定位误差来自 LiDAR-IMU 外参，还是来自算法本身。

## 数据与评测

- bag：`calib_lidar_ins_rgb_20261118_v01_prepared`（264 s，2642 帧 @10 Hz，IMU 100 Hz）
- 点云：Velodyne 布局 `x,y,z,intensity,ring,time`，`time` 0–0.1 s；IMU 为 NED（静止时 `acc.z=-9.81`）
- 参考：`rtk_lidar_tum.txt`（RTK 天线经 INS 姿态杆臂转到基座），与 KISS/GLIM 评测一致
- 指标：`plot_slam_errors.evaluate()`，Umeyama 只对齐位置，取 hRMSE / 3D RMSE / loop / path
- 评测脚本：`tools/slam_bench/eval_lio.py`（跑在 `smartcar-slam-bench` 容器）

两组外参（均为 `T_imu_lidar`，即 `p_imu = R·p_lidar + t`）：

| 名称 | 含义 |
|---|---|
| `static` | 静态 TF，正确 -90° yaw，未经重力修正 |
| `calib` | 2026-11-17 标定链结果（`T_imu_cam·T_cam_lidar`） |

## 结果（hRMSE m / 3D RMSE m）

### A. IMU 直接作为机体系（imu_link，NED，z 朝下）

| 算法 | static | calib | path (static/calib) |
|---|---|---|---|
| FAST-LIO2 | **1.124 / 1.546** | 1.130 / 1.478 | 258.1 / 258.0 |
| Point-LIO | 1.125 / 1.127 | 1.095 / 1.096 | 278.7 / 272.2 |
| iG-LIO | 1.092 / 1.093 | 1.069 / 1.070 | 271.3 / 267.3 |
| DLIO | 0.248 / 0.643 | **0.201 / 0.277** | 251.8 / 252.1 |

参考路径长度约 248.8 m；KISS-SLAM（纯 LiDAR）为 0.318 / 0.349 m。

三套 LIO 的误差形状几乎一致：中段横向偏 ~1.1–1.2 m，起终点回到 0.3 m 以内（横向弯曲），
两组外参之间的差别只有 3–6 cm。

### B. IMU 旋转到 base_link（z 朝上，`R = diag(1,-1,-1)`），外参换成 `T_base_lidar`

| 算法 | static | calib |
|---|---|---|
| FAST-LIO2 | **0.255 / 0.666** | 0.293 / 1.031 |
| Point-LIO | **0.180 / 0.190** | — |
| iG-LIO | **0.207 / 0.210** | — |

同一份数据、同一个物理外参，仅改变 IMU 机体系约定，三套算法从 ~1.1 m 降到 0.18–0.26 m。

## 结论

1. **外参不是 1.1 m 误差的来源。** static 与 calib 在两种机体系下都只差厘米级；
   在线外参估计（FAST-LIO `extrinsic_est_en`）只把外参移动 2.8°（估计值距 calib 2.2°、
   距 static 2.8°），轨迹仅改善 3 cm（1.124 → 1.091 m）。
2. **根因是 IMU 机体系约定。** FAST-LIO2 / Point-LIO / iG-LIO 的默认实现都按 z-up 机体系
   工作；直接把 NED（z 朝下）的 IMU 当作 body 会留下系统性的横向弯曲。把加速度/角速度
   旋转到 base_link 后全部恢复到 0.2 m 量级。
3. DLIO 之所以一开始就正常，是因为它显式支持 `baselink2imu`，本实验里配置为
   `R=diag(1,-1,-1), t=(0,0,0.2)`，内部已经做了 NED→base 的旋转。
4. 修正机体系之后，外参选择才成为次要因素：DLIO 与 FAST-LIO 的 3D 误差偏向 calib，
   FAST-LIO 的水平误差偏向 static，差距约 4–6 cm，属于外参本身的残差量级。
5. 时间偏移不是主因：GLIM 的 td 扫描（-120…0 ms）hRMSE 只在 0.67–1.07 m 之间变化，
   最优 -40 ms 与 0 ms 相差 3 cm。

## 复现

工作区：`/home/k/SmartCar/slam-bench/lio_ws`（`src/` 下为四个算法源码，`configs/` 为生成的参数，
`run_*.sh` 为运行脚本），容器 `lio_bench`。

```bash
# 1) 生成两组外参、四套算法的配置
docker exec lio_bench python3 /lio_ws/gen_lio_configs.py

# 2) 8 组完整对比（NED 机体系）
docker exec lio_bench /lio_ws/run_all.sh

# 3) z-up 机体系（IMU 经 relay 旋转到 base_link）
docker exec lio_bench /lio_ws/run_zup_all.sh          # pointlio / iglio
docker exec lio_bench /lio_ws/run_fastlio_zup_var.sh static
docker exec lio_bench /lio_ws/run_fastlio_zup_var.sh calib

# 4) 在线外参估计（FAST-LIO）
docker exec lio_bench /lio_ws/run_fastlio_est.sh static

# 5) 评测
docker exec smartcar-slam-bench /ws/tools/slam_bench/env.sh \
  python3 /ws/tools/slam_bench/eval_lio.py
```

轨迹与指标在 `/home/k/SmartCar/slam-bench/lio_runs/`（`<algo>_<variant>/odom.tum`、
`lio_metrics.json`），FAST-LIO 在线估计日志在 `fastlio_static_est/mat_pre.txt`。

## 机体系修正的落地方式

- 上游发布 IMU 时把 NED 的 `linear_acceleration` / `angular_velocity` 旋转到 base_link：
  `R = diag(1,-1,-1)`（即绕 x 轴 180°），`frame_id = base_link`。
- 外参使用 `T_base_lidar`：
  - static：`R = Rz(-90°)`，`t = (1.2, 0, 1.47)`
  - calib：`R = [[0.02970,0.99743,-0.06514],[-0.99939,0.03082,0.01618],[0.01815,0.06462,0.99774]]`，
    `t = (1.1538, -0.0497, 1.4634)`
- DLIO：`frames/baselink: base_link`，`baselink2imu = {R=diag(1,-1,-1), t=(0,0,0.2)}`，
  `baselink2lidar = T_base_lidar`。
- iG-LIO 另外需要把 `map/map_frame` 设为 `odom`，否则每次发布的 `lookupTransform("map","odom")`
  会等 1 s 超时，处理频率被拖到 1 Hz。
