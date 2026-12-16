# direct_visual_lidar_calibration 试跑

源码：

```text
/home/k/dvlc_ws/src/direct_visual_lidar_calibration
```

Noetic Docker：

```text
koide3/direct_visual_lidar_calibration:noetic
```

## 已准备的输入

从 `calib_cam_lidar_20261117_v03.bag` 裁出的前 8 秒无标定板片段：

```text
/home/k/SmartCar/calibration/dvlc_input/calib_cam_lidar_bg.bag
```

内容：

```text
/camera/camera/infra1/image_rect_raw
/camera/camera/infra1/camera_info
/lslidar_point_cloud
/tf_static
```

约 99 MB，8.07 s，81 帧 C16，121 帧 infra1。

## 启动容器

```bash
cd /home/k/SmartCar/calibration
./run_dvlc.sh
```

或者手动：

```bash
docker run --rm -it --net host \
  --user 1000:1000 \
  -e HOME=/tmp \
  -e DISPLAY=:1 \
  -e LIBGL_ALWAYS_SOFTWARE=1 \
  -e QT_QPA_PLATFORM=xcb \
  -v /tmp/.X11-unix:/tmp/.X11-unix \
  -v /home/k/SmartCar/calibration/dvlc_input:/tmp/input_bags \
  -v /home/k/SmartCar/calibration/dvlc_preprocessed:/tmp/preprocessed \
  koide3/direct_visual_lidar_calibration:noetic bash
```

## 容器里的流程

### 1. 预处理

```bash
rosrun direct_visual_lidar_calibration preprocess \
  -a -d -v \
  /tmp/input_bags \
  /tmp/preprocessed
```

如果 `-v` 打不开窗口，先去掉 `-v` 跑：

```bash
rosrun direct_visual_lidar_calibration preprocess \
  -a -d \
  /tmp/input_bags \
  /tmp/preprocessed
```

### 2. 手动初始值

```bash
rosrun direct_visual_lidar_calibration initial_guess_manual /tmp/preprocessed
```

操作：

1. 点云上右键选 3D 点；
2. 图像上右键选对应 2D 点；
3. 点 `Add picked points`；
4. 重复至少 3 对，建议 10 对以上；
5. 点 `Estimate`；
6. 用 `blend_weight` 检查投影；
7. 点 `Save`。

### 3. 精细配准

```bash
rosrun direct_visual_lidar_calibration calibrate /tmp/preprocessed
```

### 4. 查看结果

```bash
rosrun direct_visual_lidar_calibration viewer /tmp/preprocessed
```

结果：

```text
/tmp/preprocessed/calib.json
```

字段：

```text
T_lidar_camera = [x, y, z, qx, qy, qz, qw]
p_lidar = T_lidar_camera * p_camera
```

你需要 `T_cam_lidar`，取逆。

## 注意

- 这个包是 targetless 方法，不需要棋盘格、ROI、背景帧；
- 但需要手动点 3D-2D 对应点做初始值，或用 SuperGlue 自动初始值；
- C16 只有 16 线，精度会明显低于高线束雷达；
- 当前输入是 infra1 近红外灰度图；如果有彩色 + 雷达的 bag，用彩色图通常更容易；
- 先确认投影边缘贴合，再看数值。
