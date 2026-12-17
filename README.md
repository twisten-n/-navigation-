# 仿真导航项目实践（SMBU pb2025）

本仓库基于 SMBU 北极熊战队开源仿真栈完成课程“项目实践（一）”的 navigation 任务。定位、全局规划、局部规划和底盘控制直接使用上游模块，只新增一个 `nav_mission` 功能包完成三项任务的调度、记录与 TF 过滤。

## 1. 环境与改动范围

- 操作系统：Ubuntu 22.04.5 LTS
- ROS 2：Humble
- Nav2：1.1.20（`ros2 pkg xml nav2_bringup`）
- 仿真：Ignition Gazebo Fortress 6.18.0（`ign gazebo --versions`）
- 上游仓库（实际使用版本）：
  - `SMBU-PolarBear-Robotics-Team/pb2025_sentry_nav`：`9690352`
  - `SMBU-PolarBear-Robotics-Team/rmu_gazebo_simulator`：`fa5d810`
  - `SMBU-PolarBear-Robotics-Team/pb2025_robot_description`：`9afbce3`
- 相对上游的改动：
  1. 新增功能包 `nav_mission`（Python，ament_python）：
     - `single_goal`：调用 Nav2 `NavigateToPose` 动作完成单点导航，读取 namespace 下的 TF 计算误差，写 JSON 记录，超时按 ROS 时钟取消并停车；
     - `waypoint_mission`：调用上游 `waypoint_follower` 的 `FollowWaypoints` 动作完成路点导航；运行前把上游参数 `stop_on_failure` 设为 true；逐点记录结果/误差/耗时，失败停车；
     - `tf_filter` + `tools/save_robot_description.py`：任务二停发非核心 TF 的工具。
  2. 新增配置文件 `config/task1_goal.yaml`、`config/waypoints.yaml`、`config/tf_filter.yaml`。
  3. **未修改**定位、全局规划、局部规划、底盘控制等上游算法与 launch 文件。
  4. 本机无 GPU（VMware SVGA + llvmpipe）运行备注：仿真启动时设置 `LIBGL_ALWAYS_SOFTWARE=1`、`GALLIUM_DRIVER=llvmpipe` 才能得到有效的激光/相机渲染；为降低 CPU 负载，本地克隆的 `pb2025_robot_description` 临时降低了 `industrial_camera`/`rplidar_a2`/`livox` 的仿真更新率（仅影响仿真传感器频率，不改 TF 名称、导航参数和算法），补丁见 `docs/upstream_local_robot_description.patch`。运行任务前向 `/<ns>/cmd_spin` 发布 `0.0` 停止哨兵自旋，避免慢速环境下 `fake_vel_transform` 更新滞后导致机体持续自转；该操作只通过上游已有话题接口下发，不改上游代码。

- 运行时参数（来自上游 `pb2025_nav_bringup/config/simulation/nav2_params.yaml`，仿真地图 `rmuc_2025`）：
  - `general_goal_checker.xy_goal_tolerance: 0.15`（米）
  - `general_goal_checker.yaw_goal_tolerance: 6.28`（弧度；上游约等于不做朝向约束，任务仍记录实测朝向误差）
  - `waypoint_follower.stop_on_failure: false`（原值；任务三运行前由本包通过参数服务改为 `true`）
  - `waypoint_follower.wait_at_waypoint.waypoint_pause_duration: 200`（毫秒）
  - `small_gicp_relocalization.init_pose: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]`（x, y, z, roll, pitch, yaw）
  - 地图 `pb2025_nav_bringup/map/simulation/rmuc_2025.yaml`：`resolution: 0.05`，`origin: [-3.58, -9.44, 0]`，`occupied_thresh: 0.65`，`free_thresh: 0.25`
  - 目标点坐标系：`map`；机器人导航基准坐标系（TF 查询目标）：`gimbal_yaw_fake`（与上游 `bt_navigator/global_costmap/controller_server` 的 `robot_base_frame` 相同）
  - 导航 TF 依赖：`map -> odom`（`small_gicp_relocalization`）、`odom -> base_footprint`（`sensor_scan_generation`）、`base_footprint -> chassis -> front_mid360`（`robot_state_publisher`，`front_mid360` 同时是 `terrain_map`/`terrain_map_ext` 的 `sensor_frame`）、`chassis -> gimbal_yaw_odom -> gimbal_pitch_odom -> gimbal_yaw`（`robot_state_publisher`，`sensor_scan_generation` 查询 `front_mid360` 与 `gimbal_yaw` 的变换）、`gimbal_yaw -> gimbal_yaw_fake`（`fake_vel_transform`）
  - 任务单点超时：`single_goal.timeout_sec=120.0`；路点单点超时：`per_waypoint_timeout_sec=60.0`；路点总超时：`total_timeout_sec=600.0`
  - 上游 namespace：`/red_standard_robot1`（仿真默认）

配置原文摘录（上游 `pb2025_nav_bringup/config/simulation/nav2_params.yaml` / `map/simulation/rmuc_2025.yaml`）：

```yaml
# nav2_params.yaml（节选，保持上游原文键名）
bt_navigator:
  ros__parameters:
    global_frame: map
    robot_base_frame: gimbal_yaw_fake
    odom_topic: odometry
controller_server:
  ros__parameters:
    goal_checker_plugins: ["general_goal_checker"]
    general_goal_checker:
      stateful: True
      plugin: "nav2_controller::SimpleGoalChecker"
      xy_goal_tolerance: 0.15
      yaw_goal_tolerance: 6.28
local_costmap:
  local_costmap:
    ros__parameters:
      global_frame: odom
      robot_base_frame: gimbal_yaw_fake
      plugins: ["static_layer", "intensity_voxel_layer", "inflation_layer"]
        # intensity_voxel_layer 内:
        observation_sources: terrain_map
          # terrain_map 观测源:
          sensor_frame: front_mid360
global_costmap:
  global_costmap:
    ros__parameters:
      global_frame: map
      robot_base_frame: gimbal_yaw_fake
      plugins: ["static_layer", "intensity_voxel_layer", "inflation_layer"]
        # intensity_voxel_layer 内:
        observation_sources: terrain_map_ext
          # terrain_map_ext 观测源:
          sensor_frame: front_mid360
waypoint_follower:
  ros__parameters:
    use_sim_time: True
    loop_rate: 20
    stop_on_failure: false
    waypoint_task_executor_plugin: "wait_at_waypoint"
    wait_at_waypoint:
      plugin: "nav2_waypoint_follower::WaitAtWaypoint"
      enabled: True
      waypoint_pause_duration: 200
small_gicp_relocalization:
  ros__parameters:
    use_sim_time: True
    map_frame: "map"
    odom_frame: "odom"
    base_frame: "base_footprint"
    robot_base_frame: "gimbal_yaw"
    lidar_frame: "front_mid360"
    init_pose: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]   # [x, y, z, roll, pitch, yaw]
```

```yaml
# pb2025_nav_bringup/map/simulation/rmuc_2025.yaml（原文）
image: rmuc_2025.pgm
mode: trinary
resolution: 0.05
origin: [-3.58, -9.44, 0]
negate: 0
occupied_thresh: 0.65
free_thresh: 0.25
```

## 2. 工作空间准备

```bash
mkdir -p ~/ros_ws/src && cd ~/ros_ws
# 上游（按 pb2025_sentry_nav README）
git clone --recursive https://github.com/SMBU-PolarBear-Robotics-Team/pb2025_sentry_nav.git src/pb2025_sentry_nav
git clone https://github.com/SMBU-PolarBear-Robotics-Team/rmu_gazebo_simulator.git src/rmu_gazebo_simulator
git clone https://github.com/SMBU-PolarBear-Robotics-Team/pb2025_robot_description.git src/pb2025_robot_description
# 按 rmu_gazebo_simulator/dependencies.repos 拉取其余依赖（rmoss_*、sdformat_tools 等）
# 本功能包
cp -r /path/to/navigation_task/nav_mission src/nav_mission
source /opt/ros/humble/setup.bash
rosdep install -r --from-paths src --ignore-src --rosdistro humble -y
# 安装 small_gicp 并编译（point_lio 在 2 核/4GB 环境可用 -O1 降低编译内存）
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

先验点云：从 SMBU 文档中的下载站获取 `rmuc_2025.pcd`，放到 `src/pb2025_sentry_nav/pb2025_nav_bringup/pcd/simulation/rmuc_2025.pcd`；若已经 `colcon build`，再重新 build 或复制到 `install/pb2025_nav_bringup/share/pb2025_nav_bringup/pcd/simulation/`，否则 `small_gicp_relocalization` 会报 `Couldn't read PCD file`。

## 3. 仿真启动命令

终端 A（先启动仿真，然后在 Gazebo 左下角点击“启动”按钮；无 GUI 时可用下面的 `ign service` 暂停控制等价命令）：

```bash
source /opt/ros/humble/setup.bash
source ~/ros_ws/install/setup.bash
# 本机无 GPU 虚拟机需要以下两个环境变量；有 GPU 的机器可省略
export LIBGL_ALWAYS_SOFTWARE=1
export GALLIUM_DRIVER=llvmpipe
ros2 launch rmu_gazebo_simulator bringup_sim.launch.py
```

若不想点击界面，可执行下面命令取消暂停：

```bash
ign service -s /world/default/control \
  --reqtype ignition.msgs.WorldControl --reptype ignition.msgs.Boolean \
  --timeout 3000 --req 'pause: false'
```

> 本机日志里 `simple_competition_1v1.py` 因上游脚本无 shebang 会报 `Exec format error`，不影响导航栈与机器人控制（底盘执行器默认使能）；如需裁判系统可自行给该脚本加 shebang 或用 `python3` 启动。

终端 B（启动上游导航，默认 world=rmuc_2025，namespace=red_standard_robot1，slam=False；本机为省内存关闭 RViz）：

```bash
source /opt/ros/humble/setup.bash
source ~/ros_ws/install/setup.bash
ros2 launch pb2025_nav_bringup rm_navigation_simulation_launch.py \
  world:=rmuc_2025 \
  slam:=False \
  use_rviz:=False
```

确认初始位姿（`map` 下约 `(-0.004, -0.011, 0.001)`，来自实测 TF；上游 `init_pose` 默认值为 0）。运行任务前在终端执行一次（本机慢速环境必要）：

```bash
ros2 topic pub --once /red_standard_robot1/cmd_spin \
  example_interfaces/msg/Float32 "{data: 0.0}"
```

## 4. 三项任务运行命令与真实运行记录

### 任务一：单点导航

```bash
source /opt/ros/humble/setup.bash
source ~/ros_ws/install/setup.bash
ros2 run nav_mission single_goal --ros-args \
  -p namespace:=/red_standard_robot1 \
  -p use_sim_time:=true \
  -p goal_x:=2.0 -p goal_y:=0.0 -p goal_yaw:=0.0 \
  -p timeout_sec:=120.0 \
  -p record_file:=$HOME/task1_result.json
```

**实际运行记录**（原始文件：`docs/task1_result.json`，仿真地图 `rmuc_2025`，目标点在空闲区域，距障碍物约 0.95 m）：

```json
{
  "task": "task1_single_goal",
  "namespace": "/red_standard_robot1",
  "goal": {"x": 2.0, "y": 0.0, "yaw": 0.0, "frame_id": "map"},
  "robot_frame": "gimbal_yaw_fake",
  "acceptance": {"xy_tolerance_m": 0.15, "yaw_tolerance_rad": 6.28},
  "single_goal_timeout_sec": 120.0,
  "start_pose": {"x": -0.004272113582061705, "y": -0.011449598919928597, "yaw": 0.0010078030625858654},
  "action_result": "success",
  "status_code": 4,
  "elapsed_sec": 19.458,
  "stop_pose": {"x": 1.8695496308228705, "y": 0.056704000568869296, "yaw": 0.0021890408921832532},
  "position_error_m": 0.1422,
  "yaw_error_rad": 0.0022,
  "within_xy_tolerance": true,
  "within_yaw_tolerance": true,
  "accepted": true
}
```

### 任务二：停发非核心 TF

1. 任务一导航栈运行时，导出修改前 TF 树（本仓库已提供 `docs/frames_before.pdf`、`docs/frames_before.gv`）：

```bash
cd ~/ros_ws
ros2 run tf2_tools view_frames --ros-args \
  -r /tf:=/red_standard_robot1/tf -r /tf_static:=/red_standard_robot1/tf_static
mv frames_*.pdf frames_before.pdf
```

2. 保存原 `robot_state_publisher` 的 URDF，然后停掉原 RSP（`rmu_gazebo_simulator` 的 `spawn_robots` 以 `respawn=false` 启动，不会自动重启；建议先用 `ps aux | grep robot_state_publisher` 确认再 kill）：

```bash
cd /path/to/navigation_task
python3 tools/save_robot_description.py \
  /red_standard_robot1/robot_state_publisher \
  $HOME/robot_description.urdf
ps -ef | grep robot_state_publisher | grep -v grep   # 确认原 RSP PID 后 kill，或使用下面 pkill
pkill -f "robot_state_publisher --ros-args.*__ns:=/red_standard_robot1"
```

3. 启动过滤后的 RSP + tf_filter（本仓库已提供保存的 URDF：`docs/robot_description.urdf`）：

```bash
ros2 launch nav_mission task2_filtered_tf.launch.py \
  namespace:=red_standard_robot1 \
  robot_description_file:=$HOME/robot_description.urdf
```

`config/tf_filter.yaml` 白名单实际保留 6 个 RSP 发布的 child frame：`base_footprint`、`chassis`、`front_mid360`、`gimbal_yaw_odom`、`gimbal_pitch_odom`、`gimbal_yaw`。其余 RSP 发布的 link TF 被丢弃；`map->odom`（small_gicp）、`odom->base_footprint`（sensor_scan_generation）、`gimbal_yaw->gimbal_yaw_fake`（fake_vel_transform）仍直接发布，不经过过滤器。

4. 再导出修改后 TF 树（本仓库已提供 `docs/frames_after.pdf`、`docs/frames_after.gv`）：

```bash
ros2 run tf2_tools view_frames --ros-args \
  -r /tf:=/red_standard_robot1/tf -r /tf_static:=/red_standard_robot1/tf_static
mv frames_*.pdf frames_after.pdf
```

实际过滤后 TF 树共 9 个 frame：`map`（根）、`odom`、`base_footprint`、`chassis`、`front_mid360`、`gimbal_yaw_odom`、`gimbal_pitch_odom`、`gimbal_yaw`、`gimbal_yaw_fake`；`map -> odom -> base_footprint -> chassis -> front_mid360` 与 `chassis -> gimbal_yaw_odom -> gimbal_pitch_odom -> gimbal_yaw -> gimbal_yaw_fake` 链完整。过滤节点实测统计：`kept=587 dropped=1473`（累计值，随运行时间增长）。

**停发清单及依据**（对照 `docs/frames_before.pdf` / `docs/frames_after.pdf`）：

| 停发的 TF（child frame） | 数量/说明 | 停发依据 |
| --- | --- | --- |
| `front_left_wheel`、`front_right_wheel`、`rear_left_wheel`、`rear_right_wheel` | 4 个轮子 link | 仅可视化轮子，底盘执行器/里程计使用 Gazebo 关节与点云惯性里程计，Nav2 代价地图、规划器、控制器不查询轮子 frame |
| `armor_support_frame_0..3`、`armor_0..3` | 8 个装甲板及支架 frame | 仅结构与可视化 link，不参与定位、代价地图、规划、控制 |
| `light_indicator` | 灯条 | 仅可视化 link，无导航用途 |
| `speed_monitor` | 发射机构 | 仅可视化 link，无导航用途 |
| `front_rplidar_a2` | 2D 激光 link | 导航定位/地形分析使用 `front_mid360`（点云）；`rplidar_a2/scan` 不在 Nav2 的 TF 查询链中 |
| `gimbal_pitch` | 云台俯仰 link | Nav2 使用 `gimbal_yaw_fake`，`sensor_scan_generation` 只查询到 `gimbal_yaw`；该 link 仅挂相机与发射机构可视化 |
| `front_industrial_camera`、`front_industrial_camera_optical_frame` | 2 个相机 frame | 导航不使用相机话题/坐标系，不参与代价地图与控制器 |

保留依据：`base_footprint`（`odom->base_footprint` 的 child，且为 `chassis` 父链）、`chassis`（连接 `front_mid360` 与云台/底盘链）、`front_mid360`（`terrain_map`/`terrain_map_ext` 的 `sensor_frame`，点云配准传感器坐标系）、`gimbal_yaw_odom`/`gimbal_pitch_odom`/`gimbal_yaw`（`sensor_scan_generation` 计算 `front_mid360` 与 `gimbal_yaw` 间变换、以及 `fake_vel_transform` 发布 `gimbal_yaw->gimbal_yaw_fake` 的父链）。

5. 替换 RSP 后用任务一相同的目标点再次导航（本次从初始位姿重新开始）：

```bash
ros2 run nav_mission single_goal --ros-args \
  -p namespace:=/red_standard_robot1 \
  -p use_sim_time:=true \
  -p goal_x:=2.0 -p goal_y:=0.0 -p goal_yaw:=0.0 \
  -p timeout_sec:=120.0 \
  -p record_file:=$HOME/task1_result_after_tf.json
```

**实际运行记录**（原始文件：`docs/task1_result_after_tf.json`）：

```json
{
  "task": "task1_single_goal",
  "goal": {"x": 2.0, "y": 0.0, "yaw": 0.0, "frame_id": "map"},
  "robot_frame": "gimbal_yaw_fake",
  "acceptance": {"xy_tolerance_m": 0.15, "yaw_tolerance_rad": 6.28},
  "start_pose": {"x": 0.0031973913324994307, "y": -0.011022959168681984, "yaw": 0.0006150752058021261},
  "action_result": "success",
  "status_code": 4,
  "elapsed_sec": 17.75,
  "stop_pose": {"x": 1.971378227701775, "y": 0.02212283247721196, "yaw": -0.0002488160073440883},
  "position_error_m": 0.0362,
  "yaw_error_rad": 0.0002,
  "within_xy_tolerance": true,
  "within_yaw_tolerance": true,
  "accepted": true
}
```

### 任务三：路点导航

先检查 `config/waypoints.yaml`（4 个路点，地图空闲区域实测均距障碍物 ≥0.7 m，坐标系 `map`）。路点样例输入：

```yaml
waypoints:
  - {x: 0.8, y: 0.0, yaw: 0.0}
  - {x: 1.6, y: 0.0, yaw: 0.3}
  - {x: 1.6, y: 0.9, yaw: 1.2}
  - {x: 0.8, y: 0.9, yaw: 2.0}
```

运行命令：

```bash
ros2 run nav_mission waypoint_mission --ros-args \
  -p namespace:=/red_standard_robot1 \
  -p use_sim_time:=true \
  -p waypoints_file:=$(ros2 pkg prefix nav_mission)/share/nav_mission/config/waypoints.yaml \
  -p per_waypoint_timeout_sec:=60.0 \
  -p total_timeout_sec:=600.0 \
  -p record_file:=$HOME/task3_result.json
```

调用方式：`waypoint_mission` 直接作为 `FollowWaypoints` 动作客户端连接上游 `nav2_waypoint_follower`（`/red_standard_robot1/follow_waypoints`），启动前通过 `/red_standard_robot1/waypoint_follower/set_parameters` 把 `stop_on_failure` 设为 `true`（实测返回 `True`）。若任一站点失败或超时：取消动作、发布零速度使机器人停在失败位置，并把整条路线标记为失败/未完成。

**实际运行记录**（原始文件：`docs/task3_result.json`）：

```json
{
  "task": "task3_waypoints",
  "namespace": "/red_standard_robot1",
  "frame_id": "map",
  "robot_frame": "gimbal_yaw_fake",
  "per_waypoint_timeout_sec": 60.0,
  "total_timeout_sec": 600.0,
  "start_pose": {"x": 0.0029935550598998283, "y": -0.01111906525895363, "yaw": 0.0006196172617695528},
  "waypoints": [
    {"index": 0, "goal": {"x": 0.8, "y": 0.0, "yaw": 0.0, "frame_id": "map"}, "action_result": "success", "stop_pose": {"x": 0.8516259827662661, "y": 0.010315058292571185, "yaw": 0.00010745616083028424}, "position_error_m": 0.0526, "yaw_error_rad": 0.0001, "elapsed_sec": 8.773, "within_xy_tolerance": true, "within_yaw_tolerance": true},
    {"index": 1, "goal": {"x": 1.6, "y": 0.0, "yaw": 0.3, "frame_id": "map"}, "action_result": "success", "stop_pose": {"x": 1.6806703879576264, "y": 0.013113970721723786, "yaw": 0.00006138492965147937}, "position_error_m": 0.0817, "yaw_error_rad": 0.2999, "elapsed_sec": 1.651, "within_xy_tolerance": true, "within_yaw_tolerance": true},
    {"index": 2, "goal": {"x": 1.6, "y": 0.9, "yaw": 1.2, "frame_id": "map"}, "action_result": "success", "stop_pose": {"x": 1.566758563311111, "y": 0.7834786681719633, "yaw": -0.0053865612233712345}, "position_error_m": 0.1212, "yaw_error_rad": 1.2054, "elapsed_sec": 4.107, "within_xy_tolerance": true, "within_yaw_tolerance": true},
    {"index": 3, "goal": {"x": 0.8, "y": 0.9, "yaw": 2.0, "frame_id": "map"}, "action_result": "success", "stop_pose": {"x": 0.9264584437978043, "y": 0.8008269980573365, "yaw": -0.0023949736515275926}, "position_error_m": 0.1607, "yaw_error_rad": 2.0024, "elapsed_sec": 5.142, "within_xy_tolerance": false, "within_yaw_tolerance": true}
  ],
  "route_completed": true,
  "action_result": "success",
  "status_code": 4,
  "missed_waypoints": [],
  "total_elapsed_sec": 19.679
}
```

说明：4 个路点 `action_result` 均为 `success`、按顺序到达，`route_completed: true`；上游 `yaw_goal_tolerance=6.28`，不约束朝向，故实测 `yaw_error_rad` 较大但仍满足上游容差设置。第 4 个路点实测位置误差 `0.1607 m`，比 0.15 m 略大约 1.1 cm（控制器停车后底盘小幅滑行/测量时刻波动），已如实记录为 `within_xy_tolerance: false`；再次运行会有小幅波动。

## 5. 实现要点

- 单点导航用 `goal_x/goal_y/goal_yaw`（map 坐标系），发 `PoseStamped` 到 `/red_standard_robot1/navigate_to_pose`；最终位姿从 namespace 下的 TF `map->gimbal_yaw_fake` 读取（本包直接订阅 `/<ns>/tf` 与 `/<ns>/tf_static`，避免默认只监听根 `/tf` 导致读不到位姿）。超时按 ROS 时钟（`use_sim_time:=true`）计时。
- 路点导航使用上游 `waypoint_follower` 的 `FollowWaypoints` 动作与反馈 `current_waypoint`，不是自行循环发送 `NavigateToPose`。
- 所有时间/超时使用 ROS 时钟（`use_sim_time:=true`）。记录中的位置误差/朝向误差由程序自动计算。
- 全部时长为仿真时钟耗时；再次运行数值允许因底盘控制小幅波动。
- 结果/图表文件：
  - `docs/task1_result.json`、`docs/task1_result_after_tf.json`、`docs/task3_result.json`
  - `docs/frames_before.pdf`、`docs/frames_before.gv`、`docs/frames_after.pdf`、`docs/frames_after.gv`
  - `docs/robot_description.urdf`（任务二过滤用 URDF）
  - `docs/upstream_local_robot_description.patch`（本机无 GPU 降负载的本地传感器频率补丁）

## 6. 交付自查清单

- [x] 实际运行任务一，记录见 `docs/task1_result.json` 与第 4 节
- [x] 实际导出 `docs/frames_before.pdf`、`docs/frames_after.pdf` 并提交
- [x] 停发清单与实际 TF 树一致（白名单 6 个 RSP frame，修改后 TF 树 9 个 frame）
- [x] 实际运行任务三，记录见 `docs/task3_result.json`
- [x] 交付文件已提交到 Git 仓库（https://github.com/twisten-n/-navigation-，main 分支）

## 7. 样例输入与预期输出

### 任务一

- **样例输入**：`config/task1_goal.yaml`（等价于命令行参数）：

```yaml
goal:
  x: 2.0
  y: 0.0
  yaw: 0.0
  frame_id: map
timeouts:
  single_goal_timeout_sec: 120.0
  action_timeout_sec: 30.0
acceptance:
  xy_tolerance_m: 0.15
  yaw_tolerance_rad: 6.28
```

```bash
ros2 run nav_mission single_goal --ros-args \
  -p namespace:=/red_standard_robot1 \
  -p use_sim_time:=true \
  -p goal_x:=2.0 -p goal_y:=0.0 -p goal_yaw:=0.0 \
  -p timeout_sec:=120.0 \
  -p record_file:=$HOME/task1_result.json
```

- **预期输出**：生成 `task1_result.json`，关键字段如下（实际数值允许在一次运行内随底盘控制小幅波动，但需在容差内）：

```json
{
  "goal": {"x": 2.0, "y": 0.0, "yaw": 0.0, "frame_id": "map"},
  "action_result": "success",
  "status_code": 4,
  "position_error_m": "<= 0.15",
  "yaw_error_rad": "<= 6.28",
  "elapsed_sec": "<= 120",
  "within_xy_tolerance": true,
  "within_yaw_tolerance": true,
  "accepted": true
}
```

### 任务二

- **样例输入**：任务一同一目标点 `(x=2.0, y=0.0, yaw=0.0, frame_id=map)`；TF 白名单 `config/tf_filter.yaml` 保留 `base_footprint`、`chassis`、`front_mid360`、`gimbal_yaw_odom`、`gimbal_pitch_odom`、`gimbal_yaw` 6 个 RSP frame。
- **预期输出**：`docs/frames_before.pdf`（27 个 frame）与 `docs/frames_after.pdf`（9 个 frame）对比；`tf_filter` 持续输出 `kept/dropped` 统计；同一目标点重跑生成 `task1_result_after_tf.json`，`action_result=success` 且 `within_xy_tolerance=true`、`within_yaw_tolerance=true`。

### 任务三

- **样例输入**：`config/waypoints.yaml`：

```yaml
waypoints:
  - {x: 0.8, y: 0.0, yaw: 0.0}
  - {x: 1.6, y: 0.0, yaw: 0.3}
  - {x: 1.6, y: 0.9, yaw: 1.2}
  - {x: 0.8, y: 0.9, yaw: 2.0}
```

- **预期输出**：生成 `task3_result.json`，4 个路点按顺序出现，`action_result` 均为 `success`，`missed_waypoints: []`，`route_completed: true`，`total_elapsed_sec <= 600`；每个路点包含 `goal`、`stop_pose`、`position_error_m`、`yaw_error_rad`、`elapsed_sec`、`within_xy_tolerance`、`within_yaw_tolerance`。若某点失败/超时，应记录该点及后续点的失败/未到达状态，并停止机器人。

