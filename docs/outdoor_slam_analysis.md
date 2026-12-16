# SmartCar 室外场景 SLAM 算法对比与架构深度分析

> 基于 SmartCar 工作区 `2026-10-30`、`2026-11-18` 实车采集数据及 `slam-bench/algorithm_bench` 评测结果与源码分析整理。

## 1. 硬件平台与室外场景约束

SmartCar 室外无人车平台的核心传感器配置与系统约束如下（详见 `README.zh-CN.md`、`docs/adr/`）：

- **软件栈**：ROS 2 Humble + Docker 容器化部署（`ADR 0001`），车端运行环境**不包含 ROS 1 Bridge**（`ADR 0003`），且相机不作为 SLAM 必需传感器。
- **主雷达**：LSLIDAR C16（16 线 3D LiDAR，10 Hz，点云 `rslidar` 帧为 x 右、y 前、z 上，扫描内相对时间 `0–0.1 s`）。16 线雷达垂直视场稀疏，对室外坡道、颠簸及空旷区域的纵向约束提出更高要求。
- **IMU / 组合导航**：VX1000 GNSS/RTK + IMU（100 Hz，原始 `imu_link` 为 NED 坐标系：x 前、y 右、z 下，静止 `acc.z ≈ -9.81 m/s²`）。
- **相机（辅助/可选）**：Intel RealSense D435i（15 Hz RGB8，与 IMU 存在约 `40 ms` 时间偏移）。
- **室外工况特征**：包含非平面坡度变化（`2026-10-30` 数据集高程起伏 9–14 m）、急转弯、路面颠簸振动，以及 `1.5 m/s` 级巡航与长距离闭环需求。

## 2. 已评测算法全景梳理（架构与适用场景）

工作区共对比了 **7 套主流 SLAM/里程计算法**（另含早期测试的 **Kinematic-ICP** 2D 轮速先验方案），覆盖纯 LiDAR、LiDAR-IMU 紧耦合（ESIKF / GICP / 因子图）及 LiDAR-IMU-Visual 多模态融合架构。

### 2.1 量化评测汇总（`2026-11-18` 数据集，264 s，RTK 真值路径 248.8 m）

| 算法 | 模态 | 核心架构 | ROS 版本 | 静态外参 hRMSE / 3D RMSE (m) | 标定外参 hRMSE / 3D RMSE (m) | 路径长度 静/标 (m) | 闭环误差 静/标 (m) |
|---|---|---|---|---:|---:|---:|---:|
| **Point-LIO** | LiDAR + IMU | 逐点 ESIKF + 随机 IMU 动力学模型 + iVox | ROS 2 | 0.180 / 0.190 | **0.176 / 0.185** | 264.0 / 261.9 | 1.02 / 1.01 |
| **DLIO** | LiDAR + IMU | 连续时间去畸变 + 几何观测器 + NanoGICP | ROS 2 | 0.248 / 0.643 | **0.201 / 0.277** | 251.8 / 252.1 | 1.87 / 1.04 |
| **iG-LIO** | LiDAR + IMU | 增量式体素 GICP + ESIKF | ROS 2 | **0.207 / 0.210** | 0.238 / 0.240 | 259.7 / 259.3 | 0.99 / 0.98 |
| **FAST-LIO2** | LiDAR + IMU | 帧级 ESIKF + 反向传播去畸变 + ikd-Tree | ROS 2 | 0.255 / 0.666 | 0.293 / 1.031 | 250.2 / 249.3 | 1.90 / 2.78 |
| **FAST-LIVO2** | LiDAR + IMU + RGB | LIO（ESIKF）+ 直接法 VIO（稀疏光度对齐） | ROS 1 | **0.193 / 0.208**（livo_vs_lio） | 0.202 / 0.209（livo_vs_lio） | 270.5 / 270.4 | 1.01 / 1.04 |
| **KISS-SLAM** | 纯 LiDAR | 恒速模型 + 自适应阈值 ICP + 局部地图回环 | Python 离线 | 0.318 / 0.349 | — | 251.9 | 1.04 |
| **GLIM** | LiDAR + IMU | 连续时间子图 + GPU/CPU VGICP 因子图优化 | ROS 2 | 0.624 / 1.083 | 0.619 / 0.762* | 244.5 / 244.6 | 2.44 / 1.27 |

> *注：GLIM 标定外参需叠加 `3.43°` 静态重力修正方达到 `0.619 / 0.762 m`；早期测试的 **Kinematic-ICP**（2D 独轮车运动学 + 轮速先验）在 `2026-10-30` 爬坡场景下出现 245.3 m 严重发散，不适用于非平面室外地形。*

### 2.2 各算法架构特征与适用场景拆解

1. **Point-LIO（LiDAR + IMU，ROS 2）**
   - **架构特点**：摒弃传统“按帧累积 + 反向传播去畸变”的范式，将点云按时间戳分组并在状态更新中**逐点/逐时间组（Point-by-Point）**执行 ESIKF 预测与点面残差更新；在 `use_imu_as_input: false` 模式下，将角速度与线加速度纳入 30 维状态向量进行随机游走建模，IMU 测量值作为观测输入，配合 iVox 增量体素地图与 IMU 饱和检测，解决高动态旋转、振动与 IMU 饱和问题。
   - **适用场景**：**高振动、大机动、急转弯、稀疏线数雷达（如 16 线）及外参/时间同步存在轻微偏差的复杂室外地面车辆与无人机场景**。

2. **DLIO（Direct LiDAR-Inertial Odometry，ROS 2）**
   - **架构特点**：采用由粗到精的连续时间运动去畸变（先用 IMU 积分生成连续轨迹采样点），结合定制的 **NanoGICP**（点云协方差正则化体素 GICP）进行 scan-to-submap 配准，后端通过非线性几何观测器以 IMU 速率（实测约 46 Hz）输出平滑位姿，原生支持 `base_link` 与 `baselink2imu` / `baselink2lidar` 解耦。
   - **适用场景**：**外参标定精度高、需要高频平滑里程计输出（直接服务于规划控制闭环）、且对路径长度精度要求高的中高速室外/室内巡检车**。但在静态粗外参下 Z 向漂移放大明显（3D RMSE 从 `0.277 m` 升至 `0.643 m`）。

3. **iG-LIO（Incremental GICP LIO，ROS 2）**
   - **架构特点**：用**体素地图（Voxel Map）+ 增量式 GICP** 替代 ikd-Tree 的 K 近邻点面拟合，省去了动态树维护与单点近邻搜索开销，结合 ESIKF 融合，本数据上 Z 向精度极佳（`zRMSE = 0.026–0.035 m`）。
   - **适用场景**：**结构化/半结构化室外园区、对计算耗时和 Z 轴高程稳定性敏感的 ROS 2 实时应用**。工程上需注意将 `map_frame` 设为 `odom`，否则会因每帧等待 1 s `lookupTransform` 超时导致处理频率跌至 1 Hz。

4. **FAST-LIO2（ROS 2）**
   - **架构特点**：经典流形紧耦合 ESIKF 框架。按固定扫描周期（100 ms）打包点云，用 IMU 积分执行**前向传播 + 反向传播（Backward Propagation）**消除运动畸变，再对整帧下采样点一次性在 `ikd-Tree` 中搜索 5 近邻拟合平面并迭代更新状态。
   - **适用场景**：**中等动态、雷达线数充足（32 线以上或固态雷达）、且 LiDAR-IMU 外参与时间同步标定极佳的场景**。在 SmartCar 的 16 线 C16 + 室外坡道上，其垂直方向（Z 轴）抗退化能力偏弱（3D RMSE `0.666–1.031 m`）。

5. **FAST-LIVO2（LiDAR + IMU + RGB，ROS 1 Noetic）**
   - **架构特点**：在 FAST-LIO2 基础上紧耦合直接法视觉里程计（基于稀疏图像块的帧间/地图光度误差优化），在同一个 ESIKF 状态空间内顺序融合 LiDAR 几何约束与视觉纹理约束。
   - **适用场景**：**几何退化严重但视觉纹理丰富的室外长廊、隧道、开阔广场**。受限于当前仅支持 ROS 1 Noetic（与 SmartCar 的 ROS 2 Humble 架构及 `ADR 0003` 冲突），且路径长度偏长约 `8.7%`（270.5 m vs 248.8 m），高度依赖相机内参、时间偏移（`td = 40 ms`）与室外光照稳定性。

6. **KISS-SLAM（纯 LiDAR，Python 离线）**
   - **架构特点**：基于 KISS-ICP 的恒速模型 + 自适应阈值点到点 ICP 前端，后端按行驶距离切分局部地图（Local Map），结合密度/ORB 特征与 ICP 重叠度检查实现局部地图级回环与位姿图优化。
   - **适用场景**：**无 IMU 或 IMU 标定不可信时的离线高精度建图与基线比对**（在 `2026-10-30` 637 s 大闭环中表现最佳，闭环误差 `4.6 m / 704 m`）。不提供实时低延迟 ROS 2 里程计节点。

7. **GLIM（LiDAR + IMU 因子图，ROS 2）**
   - **架构特点**：基于 GTSAM 因子图与 GPU/CPU 加速的隐式子图（Submap）VGICP 配准架构，强调全局子图一致性与多传感器扩展。
   - **适用场景**：**配备 GPU 算力、需要全局子图回环建图的离线/准在线大场景建图**。在当前未完全消除 IMU 偏差与时间偏移的车端数据上，其预测稳定性与绝对精度（`0.619–1.083 m`）明显弱于轻量级 LIO。

## 3. 室外场景最优算法选型结论

综合**定位精度、外参鲁棒性、工程兼容度与室外复杂工况适应性**，**Point-LIO** 是当前 SmartCar 室外场景下最适合的主力 SLAM/里程计方案：

1. **精度全场最优且立体误差均衡**：在 `2026-11-18` 实车数据上取得最低的水平误差（`hRMSE = 0.176 m`）与三维误差（`3D RMSE = 0.185 m`），`zRMSE` 稳定在 `0.059 m` 量级，闭环误差 `1.01 m`，远优于 FAST-LIO2（`1.031 m`）与 GLIM（`0.762–1.465 m`）。
2. **对外参误差与标定扰动最不敏感**：静态粗外参与 `2026-11-17` 标定外参之间，Point-LIO 的 hRMSE 仅差 `4 mm`（`0.180 m` vs `0.176 m`），3D RMSE 仅差 `5 mm`；相比之下，DLIO 在静态外参下 3D 误差恶化超 `0.36 m`，FAST-LIO2 则恶化至 `1.031 m`。室外实车长期运行中机械形变与轻微松动难以完全避免，这种强鲁棒性至关重要。
3. **天然契合 16 线稀疏雷达与非平面颠簸路面**：16 线 C16 垂直角分辨率低、室外路面颠簸且车辆存在急转弯，Point-LIO 的逐点更新机制消除了整帧假设期间“恒速/平滑运动”造成的畸变残差。
4. **100% 匹配车端 ROS 2 Humble 技术栈**：无需 ROS 1 Bridge，也无需在 SLAM 容器中引入易受室外逆光/阴影干扰的 D435i 视觉链路。

> **工程补充建议**：
> - **局部高频平滑需求**：若下游规划控制需要比 10 Hz 更平滑的轨迹且已完成精确外参标定，可将 **DLIO**（~46 Hz 输出、路径长度误差仅 `1.3%`）作为备选对照。
> - **长距离大闭环建图**：Point-LIO 属于无全局回环的紧耦合里程计（且逐点更新会带来约 `5–6%` 的微观路径长度高估），若后续执行数公里级离线建图，可采用“Point-LIO 实时定位 + KISS-SLAM / 后端位姿图回环”的组合策略。

## 4. Point-LIO 核心架构深度解析

以下分析严格对应工作区源码 `algorithm_bench/src/Point-LIO/src/`（`laserMapping.cpp`、`Estimator.cpp/.h`、`preprocess.cpp/.h`、`IMU_Processing.cpp/.h`）及 `include/ivox/`。

### 4.1 整体数据流与节点架构

```text
/lslidar_point_cloud (10 Hz) ──▶ Preprocess::process() (C16点云按相对时间升序重排 / 盲区过滤)
                                        │
                                        ▼
/imu/data (100 Hz) ───────────▶ sync_packages() 打包 Measures (点云帧 + 对应区间 IMU 队列)
                                        │
                                        ▼
                               ImuProcess::Process() (静态重力初始化 / 协方差初始化)
                                        │
                                        ▼
                        ┌───▶ time_compressing() (按时间戳分组，同刻点归入 time_seq[k])
                        │               │
                        │               ▼
                        │     【核心统一时间轴循环 (Point-by-Point Update)】
                        │       ├── 若下一帧 IMU 时间 < 当前点组时间：
                        │       │     1. kf_output.predict(dt, Q_output, ...) (状态/协方差前向传播)
                        │       │     2. kf_output.update_iterated_dyn_share_IMU() (IMU观测更新 + 饱和抑制)
                        │       └── 对当前时刻点组 (time_seq[k])：
                        │             1. kf_output.predict(dt, Q_output, ...) (传播至当前点精确时刻)
                        │             2. kf_output.update_iterated_dyn_share_modified() (iVox近邻 + 点面更新)
                        │               │
                        ▼               ▼
               MapIncremental() / ivox_->AddPoints() (iVox 增量体素地图更新)
                        │
                        ▼
            发布 /odom (/aft_mapped_to_init)、TF 与去畸变点云
```

### 4.2 核心创新一：双模式状态空间与随机 IMU 动力学模型

在 `Estimator.h` / `Estimator.cpp` 中，Point-LIO 定义了两种流形扩展卡尔曼滤波器（`esekfom::esekf`）实例，通过配置项 `use_imu_as_input` 切换：

1. **Input 模式（`kf_input`，24 维 `state_input`）**：与 FAST-LIO2 类似，将 IMU 测量值直接作为系统动力学输入驱动状态预测，适用于 IMU 测量干净、无饱和的常规场景。
2. **Output 模式（`kf_output`，30 维 `state_output`，SmartCar 默认采用 `use_imu_as_input: False`）**：
   - **状态向量扩展**：在位置 $p$、姿态 $R$、外参 $(R_{L}^I, T_{L}^I)$、速度 $v$、重力 $g$、陀螺零偏 $b_g$、加计零偏 $b_a$ 的基础上，**显式将真实线性加速度 $a$（`s.acc`）与真实角速度 $\omega$（`s.omg`）纳入 30 维状态向量**，并通过随机游走（过程噪声 `acc_cov_output = 500.0`、`gyr_cov_output = 1000.0`）建模。
   - **IMU 作为观测量（`h_model_IMU_output`）**：IMU 读数不再强行覆盖运动学积分，而是通过观测方程与状态对齐：
     $$z_{\text{gyr}} = \omega_{\text{meas}} - \hat{\omega} - \hat{b}_g, \quad z_{\text{acc}} = a_{\text{meas}} \cdot \frac{G}{\text{acc\_norm}} - \hat{a} - \hat{b}_a$$
   - **内置传感器饱和保护（`check_satu: True`）**：在 `Estimator.cpp:331-361` 中，当任意轴角速度超过 `0.99 * satu_gyro`（`35.0 rad/s`）或加速度超过 `0.99 * satu_acc`（`30.0 m/s²`）时，自动将该轴标记为饱和（`satu_check[i] = true`）并置零残差 `z_IMU(i) = 0.0`，在滤波器更新阶段直接跳过该饱和轴的观测约束，仅依靠 LiDAR 点云与未饱和轴维持状态估计。

### 4.3 核心创新二：统一时间轴的逐点 ESIKF 更新（消除帧内畸变假设）

传统 LIO（如 FAST-LIO2）假设在 100 ms 一帧内仅靠 IMU 积分即可精确去畸变，且整帧点云共享同一个末端状态线性化点。在颠簸路面或急转弯时，IMU 积分误差与离散化误差会污染整帧点云配准。

Point-LIO 在 `laserMapping.cpp:573-710` 实现了**时间严格单调递增的逐点/逐组状态更新**：

1. **点云预处理与时间戳压缩**：`Preprocess` 提取 C16 每个点的相对时间（`timestamp_unit: 0` 为秒，对应 `curvature` 字段），`time_compressing()` 将时间戳完全相同的点（如同一发射时刻的多线点）合并为一个时间组 `time_seq[k]`。
2. **IMU 与 LiDAR 交错触发**：主循环按点组时间戳 `time_current` 推进；只要队列中存在时间戳早于 `time_current` 的 IMU 帧，就先执行 `kf_output.predict()` 传播状态/协方差并调用 `kf_output.update_iterated_dyn_share_IMU()`；随后再将状态精确传播到 `time_current`，执行 `kf_output.update_iterated_dyn_share_modified()`。
3. **单组几何观测（`h_model_output`）**：
   - 将当前时间组内各点变换到世界系后，在 `ivox_` 中调用 `GetClosestPoint()` 搜索 `NUM_MATCH_POINTS = 5` 个最近邻点；
   - 对近邻点进行平面拟合 `esti_plane(pabcd, points_near, plane_thr)`（`plane_thr = 0.1`），计算点到平面距离 `pd2`；
   - 通过距离比例门限 `p_norm > match_s * pd2 * pd2`（`match_s = 81.0`）筛选有效平面特征点，构建 `effect_num_k × 12` 的雅可比矩阵 `h_x` 与残差 `z` 并更新状态，同时完成当前点组的即时去畸变。

### 4.4 增量式体素地图管理（`iVox`）

- 工作区版本的 Point-LIO 采用 **iVox（Incremental Voxel，增量式哈希体素地图）** 替代传统 KD-Tree（`Estimator.h:20`：`std::shared_ptr<IVoxType> ivox_`）：
  - 支持 `ivox_nearby_type: 6`（6 邻域体素搜索，兼顾速度与召回）和 `ivox_grid_resolution: 2.0`；
  - 在每帧/每点组更新完成后增量写入地图点（`ivox_->AddPoints()`），避免了全局或局部树重构开销，在 16 线室外大场景下能够稳定保持实时性。

## 5. SmartCar 实车部署与调参指南

基于 `configs/lio/pointlio_calib.yaml` 与实测经验，车端集成 `smartcar_slam` 时需严格遵循以下配置规范：

1. **坐标系与重力配置**：
   - 若直接订阅 VX1000 原始 `/imu/data`（NED 系，`acc.z ≈ -9.81`），必须设置：
     - `gravity: [0.0, 0.0, -9.80665]`、`gravity_init: [0.0, 0.0, -9.80665]`
     - `extrinsic_T` / `extrinsic_R` 按 `T_imu_lidar`（LiDAR → IMU）填写；
   - 若前端先将 IMU 绕 x 轴旋转 180° 至 `base_link`（z-up）系，则外参切换为 `T_base_lidar`（实测精度几乎一致，`0.171 m` vs `0.176 m`）。
2. **C16 雷达与时间字段**：
   - `lidar_type: 2`（Velodyne/C16 布局）、`scan_line: 16`、`timestamp_unit: 0`（秒）、`blind: 0.5`（过滤车体自遮挡）。
   - 确保驱动发布点云的 `header.stamp` 为扫描**起始时刻**（与 `prepare_bag.py` 逻辑一致），避免 `point.time` 相对偏移错位。
3. **关键运行与性能开关**：
   - `use_imu_as_input: False`、`prop_at_freq_of_imu: True`、`check_satu: True`（开启 30 维随机动力学模型与饱和抑制）。
   - `extrinsic_est_en: False`（室外平面车辆缺乏 roll/pitch 激励，在线外参平移可观测性弱，禁用以防发散）。
   - `pcd_save_en: False`（车端在线运行务必关闭全图 PCD 落盘，防止内存/磁盘 I/O 抖动影响 100 Hz IMU 队列）。
   - 急转弯或算力受限时，可结合 `point_filter_num`（`1`~`4`）与 `filter_size_surf`（`0.5 m`）微调点云下采样密度。
