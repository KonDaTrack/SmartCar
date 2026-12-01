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

完整矩阵（hRMSE / 3D RMSE，米；DLIO 的 baselink 就是 base_link，两种外参均已正确建模）：

| 算法 | static | calib | path static / calib |
|---|---|---|---|
| FAST-LIO2 | 0.255 / 0.666 | 0.293 / 1.031 | 250.2 / 249.3 |
| Point-LIO | 0.180 / 0.190 | **0.176 / 0.185** | 264.0 / 261.9 |
| iG-LIO | **0.207 / 0.210** | 0.238 / 0.240 | 259.7 / 259.3 |
| DLIO | 0.248 / 0.643 | **0.201 / 0.277** | 251.8 / 252.1 |

参考：KISS-SLAM（纯 LiDAR）0.318 / 0.349；RTK 参考路径 248.8 m。
GLIM 与机体系无关，作为参考：static 0.624 / 1.083，calib 0.692 / 1.465；
若对 calib 做重力修正则为 0.619 / 0.762。

几点观察：

1. 四套都到 0.18–0.30 m，比 NED 直接输入（1.07–1.13 m）降低了约 4–6 倍。
2. static 与 calib 的差别：hRMSE 0.4–4.7 cm，3D 0.5–36 cm，方向不一致
   （FAST-LIO、iG-LIO 偏 static，DLIO 偏 calib，Point-LIO 基本无差）。
   FAST-LIO 的 static 重复跑（带日志）为 0.256，说明单次结果可复现到毫米级；
   但外参选择带来的差异仍远小于机体系问题（~0.9 m）。
3. 水平最好的是 Point-LIO（0.176–0.180 m），其次是 DLIO calib（0.201 m）和
   iG-LIO static（0.207 m）；FAST-LIO 为 0.255–0.293 m。
4. z-up 方案把 IMU 当作安装在 base_link 上，0.2 m 的 IMU 安装偏置没有建模
   （FAST-LIO/Point-LIO/iG-LIO 没有 IMU→body 外参；DLIO 通过 `baselink2imu` 建模了），
   残差里约 0.1–0.2 m 属于这部分。

## 结论

1. **外参不是 1.1 m 误差的来源。** static 与 calib 在两种机体系下都只差厘米级；
   在线外参估计（FAST-LIO `extrinsic_est_en`）只把外参移动 2.8°（估计值距 calib 2.2°、
   距 static 2.8°），轨迹仅改善 3 cm（1.124 → 1.091 m）。
2. **根因是 IMU 机体系约定。** FAST-LIO2 / Point-LIO / iG-LIO 的默认实现都按 z-up 机体系
   工作；直接把 NED（z 朝下）的 IMU 当作 body 会留下系统性的横向弯曲。把加速度/角速度
   旋转到 base_link 后全部恢复到 0.2 m 量级。
3. DLIO 之所以一开始就正常，是因为它显式支持 `baselink2imu`，本实验里配置为
   `R=diag(1,-1,-1), t=(0,0,0.2)`，内部已经做了 NED→base 的旋转。
4. 修正机体系之后，外参选择成为次要因素：hRMSE 只差 0.4–4.7 cm，且方向不一致
   （FAST-LIO 的 h 和 3D 都偏 static，DLIO 偏 calib，Point-LIO 基本无差，iG-LIO 偏 static）；
   3D 的差异大一些（0.5–36 cm），但同样取决于算法，而不是某一组外参系统性更好。
5. 时间偏移不是主因：GLIM 的 td 扫描（-120…0 ms）hRMSE 只在 0.67–1.07 m 之间变化，
   最优 -40 ms 与 0 ms 相差 3 cm。

## GLIM 是否有同样的问题？

把 prepared bag 里的 IMU 离线旋转到 base_link（`R=diag(1,-1,-1)`），
`T_lidar_imu` 换成静态的 `T_lidar_base`（`R=Rz(90°)`，`t=(0,-1.2,-1.47)`），
其余 GLIM 配置不动，重跑：

| GLIM（静态外参） | hRMSE | 3D RMSE | path |
|---|---|---|---|
| NED 机体系（原配置） | 0.624 | 1.083 | 244.4 |
| z-up 机体系 | 0.630 | 1.209 | 244.4 |

两版轨迹经刚体对齐后的差异：**0.18 m RMSE（中位 0.15 m）**；作为对照，
FAST-LIO / Point-LIO / iG-LIO 的 NED 与 z-up 两版轨迹分别差 **1.10 / 1.05 / 1.01 m**。

结论：**GLIM 对 IMU 机体系不敏感，没有这个问题。** 它的 ~0.6 m 残差属于另一类原因
（global mapping / 16 线数据下的融合质量），与机体系无关。

## 为什么不是“RTK 没换到 IMU 系”的坐标系问题

FAST-LIO 发布的是 `state_point.pos/rot`，即 IMU 位姿；评测时已按 IMU→base 的
0.2 m 杆臂转换到 base。对同一条 NED 轨迹换不同杆臂评测：

| 杆臂（在 IMU 机体系） | hRMSE | 3D |
|---|---|---|
| 0（直接用 IMU 位姿） | 1.121 | 1.544 |
| (0, 0, 0.2)（IMU→base，现用） | 1.124 | 1.546 |
| (0, 0, -0.2) | 1.117 | 1.541 |
| LiDAR 原点 (1.2, 0, -1.27) | 1.530 | 1.865 |
| (−1.2, 0, 1.47) | 1.027 | 1.473 |
| t_LI 平移 (0, −1.2, −1.27) | 0.877 | 1.360 |

杆臂/坐标系假设最多只造成几厘米到几十分米的差异，无法解释 1.1 m；而且误差是
“中段横向弯、起终点回零”的形状，常量杆臂只能产生常量偏移。RTK 参考与估计的
世界系差异由 Umeyama 对齐吸收；真正影响指标的是 IMU-base 的 0.2 m 杆臂，
它已经处理。z-up 版本用同一套参考和评测得到 0.18–0.26 m，也从反面排除了评测帧问题。

## 约定具体在哪里

- FAST-LIO2：`IMU_Processing::IMU_init()` 把初始姿态保持为单位阵
  （`// state_inout.rot = ...` 那行重力对齐是注释掉的），世界系 = 初始 IMU 机体系，
  只把 `grav = S2(-mean_acc/|a|·G)` 作为 2-DoF 状态。**没有任何 IMU→base 的外参**：
  IMU 即 body。
- Point-LIO / iG-LIO 同样把 IMU 当 body（point_lio 用配置的重力方向对齐初始姿态，
  iG-LIO 用 mean_acc 构造初始姿态），但在 NED 下同样退化。
- DLIO 是唯一显式区分 `baselink` 与 `imu` 的实现（`baselink2imu`），所以天然规避。
- FAST-LIO 日志证据（同一静态外参、同一 bag）：

  | | 结束时刻 `ba` (m/s²) | 重力方向偏移 |
  |---|---|---|
  | NED | (0.27, 0.68, -0.01) | ~2.2° |
  | z-up | (0.00, -0.34, 0.00) | ~1.5° |

  两个版本都存在“重力/零偏缓慢漂移”（驱动是外参的滚转/俯仰残差：static 0.66°、
  calib 3.4°），但 NED 下约为 z-up 的 2 倍，轨迹因此被拉出 ~1.1 m 的横向弯。
  同一物理外参、同一数据，仅差 180° 机体系翻转，说明这些实现在该翻转下的
  ESKF 重力-零偏可观测性/数值上是不对称的；GLIM 没有这个不对称。

## 复现

工作区：`/home/k/SmartCar/slam-bench/lio_ws`（`src/` 下为四个算法源码，`configs/` 为生成的参数，
`run_*.sh` 为运行脚本），容器 `lio_bench`。

```bash
# 1) 生成两组外参、四套算法的配置
docker exec lio_bench python3 /lio_ws/gen_lio_configs.py

# 2) 8 组完整对比（NED 机体系）
docker exec lio_bench /lio_ws/run_all.sh

# 3) z-up 机体系（IMU 经 relay 旋转到 base_link）
docker exec lio_bench /lio_ws/run_zup_all.sh          # pointlio / iglio static
docker exec lio_bench /lio_ws/run_zup_calib_all.sh    # pointlio / iglio calib
docker exec lio_bench /lio_ws/run_fastlio_zup_var.sh static
docker exec lio_bench /lio_ws/run_fastlio_zup_var.sh calib

# 4) 在线外参估计（FAST-LIO）
docker exec lio_bench /lio_ws/run_fastlio_est.sh static

# 5) 评测
docker exec smartcar-slam-bench /ws/tools/slam_bench/env.sh \
  python3 /ws/tools/slam_bench/eval_lio.py

# 6) GLIM 机体系对比（在 smartcar-slam-bench 容器里跑，需 rosbags）
#    这些脚本放在 /home/k/SmartCar/slam-bench/，容器内路径为 /results/
docker exec smartcar-slam-bench /ws/tools/slam_bench/env.sh \
  python3 /results/convert_imu_zup_bag.py      # 生成 z-up bag
docker exec smartcar-slam-bench /ws/tools/slam_bench/env.sh \
  python3 /results/make_glim_zup_cfg.py        # 生成 T_lidar_base 配置
bash /home/k/SmartCar/slam-bench/run_glim_zup.sh
docker exec smartcar-slam-bench /ws/tools/slam_bench/env.sh \
  python3 /results/eval_glim_one.py glim_zup_static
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
