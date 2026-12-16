# 固定轨迹"某处停车"复现采集工具

面向车上**原生部署的 ROS 1（Melodic）导航系统**，不使用 Docker。目标是把
`SmartCar导航使用说明 V1.4.1` 里所有会导致停车的链路同时记录下来，回来后
能直接判断是 NDT 点云误匹配、障碍物误检、规划失败还是底盘/CAN 问题。

手册中与"停车"有关的链路：

| 链路 | 触发条件 | 需要的数据 |
|---|---|---|
| `current_pose_monitor` | 相邻两帧位姿距离 > `dist_threshold`（默认 **0.5 m**）→ 发布 `/UserCmd data=0` 并打印 `Dist of current pose to pre pose ...` | `/ndt/current_pose`、`/UserCmd`、`/rosout` |
| `state_machine` | 激光聚类或超声波检测到障碍 → 5 m 减速、< 1 m 停车；障碍消失 5 s 后恢复 | 障碍物 topic、`/ultrasonic_detection`、`/UserCmd`、`/rosout` |
| `global_planning` | 起点/终点离预定义轨迹 > **1.5 m** → 生成不了轨迹 | 位姿、预定义轨迹、规划日志 |
| `waypoint_follower` | 距终点停止线 < **1.0 m**（`stop_distance`）→ 停车 | `/pure_pursuit/ecu`、位姿、`/vehicle_status` |
| 底盘 / UI / CAN | 暂停任务、手动驾驶、CAN 故障、未切自动驾驶 | `/pure_pursuit/ecu`、`/vehicle_status`、`/battery` |

## 工具组成

| 文件 | 作用 |
|---|---|
| `preflight.sh` | 开始前快照：节点/topic/类型/频率、`current_pose_monitor` 是否启用及阈值、NDT 参数与 launch 配置、`/home/data/lidar_mode/pathes`、TF、进程 CPU、主机负载和温度、网卡丢包 |
| `record_nav.sh` | 一键启动 preflight + `rosbag record` + 实时位姿监控 + 系统负载监控；回车/Ctrl-C 后自动收尾并生成摘要 |
| `monitor.py` | 实时写 `pose.csv` / `events.csv` / `watch.csv` / `status.csv`；出现 `POSE_JUMP`、`POSE_GAP`、`USER_CMD_PAUSE` 立即打印 |
| `list_topics.sh` | 按 ROS 1 topic 实际存在情况生成录制列表；`LIGHT=1` 低开销，`FULL=1` 连滤波/聚类点云一起录 |
| `system_monitor.sh` | 每 2 s 记录 load、内存、IO wait、温度、占用 CPU 最高的进程；每 60 s 记录网卡计数 |
| `analyze_pose_csv.py` | 离线统计帧间跳变、位姿断流、`/UserCmd=0` 与跳变的时间关系 |
| `mark.sh` | 复现过程中在另一个终端打时间标记（如"到常见停车点了"） |
| `extract_logs.sh` | 从 bag 导出 `/rosout`，按定位/障碍/错误分类 |

## 拷到车上

```bash
# 开发机（连到车 switch 时）
scp -r scripts/nav_repro yunle@192.168.100.10:~/nav_repro_tools
ssh yunle@192.168.100.10 'chmod +x ~/nav_repro_tools/*.sh ~/nav_repro_tools/*.py'
```

车上 IPC：`yunle@192.168.100.10`，Ubuntu 18.04 + ROS Melodic。导航系统用
`startup` 启动，日志窗口本身也是排查依据；本工具通过录制 `/rosout` 把节点
日志一起带回来。

## 复现流程

建议用 `tmux`（一个窗口跑录制，一个窗口打标记）：

```bash
ssh yunle@192.168.100.10
tmux new -s navrepro

# 如果 ~/.bashrc 没有 source，先 source：
source /opt/ros/melodic/setup.bash
# 若导航工作空间不在默认路径：
# export EXTRA_SETUP=~/catkin_ws/devel/setup.bash
# 若 ROS_MASTER_URI 不是默认值，按导航终端里的环境设置：
# env | grep ROS

# 1. 先按平时流程启动导航 UI、设置场景、加载地图、给定初始位姿
# 2. 确认定位正常（前后推车，rviz 中车位置随动）
# 3. 开始录制
~/nav_repro_tools/record_nav.sh
```

看到 `Recording with PID ...` 后回到 UI：

1. 点击"开始任务"，让车沿固定轨迹跑到**常见停车点**。
2. 车停下时，在另一个 tmux pane 执行：
   ```bash
   tmux new-window -t navrepro
   ~/nav_repro_tools/mark.sh "stopped at usual place"
   ```
3. 按手册恢复定位后继续跑完；**同一路线至少重复 3 次**。
4. 额外做一次"只定位不循迹"的对照：遥控或手动驾驶通过该点，观察
   `monitor.py` 是否仍然打印 `POSE_JUMP`。能区分定位问题和循迹/控制问题。
5. 回到录制窗口按 Enter，等待 bag 收尾和摘要输出。

低开销模式（怀疑录制本身影响实时性时用）：

```bash
LIGHT=1 ~/nav_repro_tools/record_nav.sh   # 不录原始雷达/点云
FULL=1  ~/nav_repro_tools/record_nav.sh   # 连滤波后点云、聚类点云一起录
```

默认不压缩，优先保证时间信息真实；一次 10 min 的完整录制可能 3–6 GB，
`record_nav.sh` 会检查至少 8 GB 空闲空间。需要压缩可自行在 `rosbag record`
命令上加 `--lz4`，但会增加 IPC 的 CPU 负担，可能影响 NDT。

## 回来先看什么

```bash
cat ~/nav_repro/run_*/logs/summary.txt
cat ~/nav_repro/run_*/logs/nav_rosout.txt
cat ~/nav_repro/run_*/logs/recorded_topics.txt
cat ~/nav_repro/run_*/logs/system.log
```

判定顺序：

1. **`events.csv` 中 `USER_CMD_PAUSE` 前 2 s 内有 `POSE_JUMP`**
   → NDT 在该处误匹配/瞬移，`current_pose_monitor` 触发停车。
   到 `nav_rosout.txt` 找 `[current_pose_monitor] Dist of current pose to pre
   pose is ... > ...` 确认。
2. **有 `USER_CMD_PAUSE` 但没有 `POSE_JUMP`**
   → 看 `watch.csv` / bag 里的障碍物 topic 和 `/ultrasonic_detection`，
   判断是否 `state_machine` 误检；也看 UI/网关是否自己发了暂停。
3. **没有任何 `USER_CMD=0`，但车停了**
   → 看 bag 中 `/pure_pursuit/ecu`、CAN 下发和 `/vehicle_status`，
   区分规划/循迹输出停车还是底盘自己刹车。
4. **`POSE_GAP` 与停车时间吻合**
   → 看 `system.log`：CPU/IO 卡顿、温度降频、网卡丢包或雷达掉线。
5. **位姿慢慢漂出黄色轨迹（而不是跳变）**
   → 长时间 NDT 累积漂移，重点看该处几何退化（长走廊、空旷、玻璃、
   对称结构）和地图与现场的变化。

`Pose jumps` 的方向也有用：

- 跳变沿轨迹向前 → 可能让 `waypoint_follower` 的最近点跳到终点/下一段，
  `stop_distance=1.0 m` 触发停车。
- 横向跳变 → 位姿偏离预定义轨迹 > 1.5 m，`global_planning` 接不上轨迹，
  紫色循迹线消失。

## 停车后的恢复（手册第 33 页）

确认定位问题后：

```bash
# 在 rviz 用 2D Pose Estimate 重新给定车辆位姿，确认定位恢复后：
rostopic pub -1 /TriggerMonitor current_pose_monitor/TriggerMonitor "data: 0"
```

## 把数据带回来

```bash
# 开发机
mkdir -p bags/nav_repro
rsync -av --progress \
  yunle@192.168.100.10:'~/nav_repro/run_*' \
  bags/nav_repro/
```

`bags/` 已在 `.gitignore` 中，不会进仓库。若现场网络慢，只带回：

- `csv/`（很小，足够做初步归因）
- `logs/nav_rosout.txt`、`logs/summary.txt`、`logs/system.log`
- 停车前后各 60 s 的 bag（可用 `rosbag filter` 裁剪）

## 备注

- 脚本按 ROS 1 Melodic 写；如果车上实际是其它 ROS 发行版，只需改
  `source /opt/ros/<distro>/setup.bash`。
- `monitor.py` 保持 Python 2.7/3 兼容，Melodic 下用 `python` 即可。
- `current_pose_monitor` 是可选模块，`preflight/summary.txt` 会显示它是否
  在运行以及 `dist_threshold`。如果它没开，位姿跳变仍会导致规划和循迹
  异常，只是不会直接发 `/UserCmd=0`。
- 不要为了"不停车"直接把 `dist_threshold` 调大；那会掩盖错误位姿，循迹
  仍会跟着偏。调大只适合作为定位修复前的临时验证手段。
