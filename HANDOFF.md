# 工作交接说明（给 Ubuntu 环境中的 AI / 开发者）

## 0. 2026-12-16 更新（已完成）

本交接说明中的“尚未完成”事项已在 Ubuntu 22.04 + ROS 2 Humble + Nav2 1.1.20 + Ignition Fortress 6.18.0 环境中实际完成：
- 已成功编译 `nav_mission` 及全部上游功能包；
- 已实际启动仿真与导航并完成三项任务，真实记录见 `docs/` 与 `README.md` 第 4 节；
- 已导出 `docs/frames_before.pdf`、`docs/frames_after.pdf`，停发清单见 `README.md`；
- 已修复任务一/三读取 namespace 下 `/tf`、`/tf_static` 的问题，并验证 `single_goal`、`waypoint_mission` 实际运行成功。
保留以下原始交接内容仅作历史参考。


交接日期：2026-12-16
交接人：Windows 端 DSH 助手
任务：项目实践（一）中的 **navigation** 任务（SMBU 仿真导航，三小项：单点导航 / 停发非核心 TF / 路点导航）

## 1. 当前完成到哪一步

**已完成（代码和文档）**：
- 仓库：[https://github.com/git-alphabet/tasks](https://github.com/git-alphabet/tasks)，`navigation/navigation.md` 的要求已读。
- 已通过镜像通道阅读 SMBU 上游关键仓库/文件：
  - `SMBU-PolarBear-Robotics-Team/pb2025_sentry_nav`（main，commit `969035292970e75259cb7e8b9b4973fcb0031fab`）
  - `SMBU-PolarBear-Robotics-Team/rmu_gazebo_simulator`（main，读取时 tree `fa5d8100d6d11b9829b22d57612a62f63996b65e`，commit 会变动，请以实际 clone 为准）
  - `SMBU-PolarBear-Robotics-Team/pb2025_robot_description`（读取时 tree `9afbce352e01c567f2454ee4f92bee38d5f015d1`）
  - `pb_nav2_plugins`、`pb2025_sentry_behavior`
- 已新增功能包 `nav_mission`（ament_python），源码在 `navigation_task/nav_mission/`。
- 已写 `navigation_task/README.md`（含运行命令、上游配置摘录、任务说明），并打包 `贲梁泽_navigation任务.zip`。

**尚未完成（必须在 Ubuntu 上真实执行）**：
- 在 Ubuntu 22.04 + ROS 2 Humble + Ignition Fortress 中 `colcon build` 编译（目前只做过 `python3 -m py_compile` 语法检查）。
- 启动仿真与导航，实际运行三项任务，记录真实结果。
- 导出修改前后 TF 树（`frames_before.pdf` / `frames_after.pdf`），补充停发清单。
- 把真实运行记录填进 `README.md`（当前是占位“待填”）。
- 录屏、建 Git 仓库、push、答辩。

> 重要：**不要向用户声称任务已完成验收**。当前交付是“代码骨架 + 运行手册 + 待验证”；所有运行记录和 TF 树必须在本机真实跑出来。

## 2. 文件清单

工作区根目录（Windows）：`C:\Users\贲梁泽\Documents\deepseek-harness\default-workspace`
Ubuntu 中请把 `navigation_task/` 整个目录拷入你的 ROS 工作空间（例如 `~/ros_ws/src/`）。

```
navigation_task/
├── README.md                                  # 运行手册、上游配置摘录、占位记录
├── HANDOFF.md                                 # 本文件（给 Ubuntu 端 AI 看）
├── nav_mission/
│   ├── package.xml                            # ament_python 依赖声明
│   ├── setup.py / setup.cfg
│   ├── resource/nav_mission
│   ├── config/
│   │   ├── task1_goal.yaml                    # 任务一目标（map 坐标）
│   │   ├── waypoints.yaml                     # 任务三 4 个路点（map 坐标）
│   │   └── tf_filter.yaml                     # 任务二保留的 TF 白名单
│   ├── launch/
│   │   └── task2_filtered_tf.launch.py        # 任务二：RSP 输出重映射 + tf_filter
│   └── nav_mission/
│       ├── single_goal.py                     # 任务一：NavigateToPose 客户端 + 记录
│       ├── waypoint_mission.py                # 任务三：FollowWaypoints 客户端 + 记录
│       └── tf_filter.py                       # 任务二：TF 白名单过滤节点
└── tools/
    └── save_robot_description.py              # 保存原 RSP 的 URDF（任务二用）
```

注意：README 里的命令已补 `-p use_sim_time:=true`（仿真时钟）。

## 3. 已知上游配置事实（来自 pb2025_sentry_nav main）

- 环境：Ubuntu 22.04、ROS 2 Humble、Ignition Fortress；上游 Docker 镜像 `ghcr.io/smbu-polarbear-robotics-team/pb2025_sentry_nav:1.3.2`（示例）
- 仿真启动：
  ```bash
  ros2 launch rmu_gazebo_simulator bringup_sim.launch.py
  # 在 Gazebo 左下角点击“启动”
  ```
- 导航启动：
  ```bash
  ros2 launch pb2025_nav_bringup rm_navigation_simulation_launch.py world:=rmuc_2025 slam:=False
  ```
- 默认 namespace：`/red_standard_robot1`
- 地图：`pb2025_nav_bringup/map/simulation/rmuc_2025.yaml`（resolution 0.05，origin `[-3.58, -9.44, 0]`，free 0.25，occupied 0.65）
- 初始位姿参数：`small_gicp_relocalization.init_pose: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]`（x,y,z,roll,pitch,yaw）
- 关键 TF：
  - `map → odom`：`small_gicp_relocalization` 发布
  - `odom → base_footprint`：`sensor_scan_generation` 发布
  - `gimbal_yaw → gimbal_yaw_fake`：`fake_vel_transform` 发布
  - Robot link TF（`base_footprint → chassis → gimbal_yaw → front_mid360` 等）：`robot_state_publisher` 发布
  - 导航使用的 `robot_base_frame`：`gimbal_yaw_fake`（bt_navigator / costmaps / controller_server）
  - 传感器 frame：`front_mid360`（terrain_map 的 sensor_frame）
- 上游容差（`config/simulation/nav2_params.yaml`）：
  - `general_goal_checker.xy_goal_tolerance: 0.15`（m）
  - `general_goal_checker.yaw_goal_tolerance: 6.28`（rad，约 2π，等于不约束朝向；程序仍记录朝向误差）
- Waypoint follower 原值：
  - `waypoint_follower.stop_on_failure: false`（本包在任务三运行前通过参数服务改为 true）
  - `waypoint_follower.wait_at_waypoint.waypoint_pause_duration: 200` ms
  - 动作名：`/<namespace>/follow_waypoints`（`nav2_msgs/action/FollowWaypoints`），节点 `/<namespace>/waypoint_follower`
- 本包自定超时：任务一 `timeout_sec=120.0`；任务三 `per_waypoint_timeout_sec=60.0`、`total_timeout_sec=600.0`
- 本包 TF 查询机器人位姿：`map → gimbal_yaw_fake`

## 4. 本包代码逻辑与注意点

### 4.1 single_goal.py（任务一）
- 参数：`namespace`、`goal_x`、`goal_y`、`goal_yaw`、`frame_id`（默认 map）、`robot_frame`（默认 gimbal_yaw_fake）、`timeout_sec`、`action_timeout_sec`、`acceptance_xy_tolerance`、`acceptance_yaw_tolerance`、`record_file`
- 流程：TF 读起点 → `NavigateToPose`（`/<ns>/navigate_to_pose`）→ 等待结果 → 超时取消并连续发零 Twist 到 `/<ns>/cmd_vel` → TF 读停止位姿 → 写 JSON。
- JSON 字段：`goal`、`start_pose`、`stop_pose`、`position_error_m`、`yaw_error_rad`、`elapsed_sec`、`action_result`（success/failure/canceled/timeout_canceled）、容差判定。
- 待验证：默认目标 `(2.0, 0.0, yaw 0)` 是否在空旷区域；`frame_id=map`、TF `map→gimbal_yaw_fake` 是否真实存在；`use_sim_time:=true` 必加。

### 4.2 waypoint_mission.py（任务三）
- 直接调用上游 `nav2_waypoint_follower` 的 `FollowWaypoints` 动作（不是循环 NavigateToPose），满足“使用仓库自带路点导航”。
- 启动前通过参数服务 `/<ns>/waypoint_follower/set_parameters` 将 `stop_on_failure` 设为 `true`。
- 反馈 `current_waypoint` 变化时记录上一路点完成；超时（单点/总时长）取消动作并停车；结果 `missed_waypoints` 标记失败点，后面标记未到达。
- 记录字段：每个路点的 `goal / action_result / stop_pose / position_error_m / yaw_error_rad / elapsed_sec / within_*_tolerance`，以及 `route_completed`、`total_elapsed_sec`、`missed_waypoints`、`failure_reason`。
- 默认 `config/waypoints.yaml` 有 4 个点（起点附近），**坐标必须在地图上确认空旷**，否则改文件。
- 待验证：动作名/节点名/参数服务名是否带 namespace；Humble 下 `FollowWaypoints` 反馈字段名（`current_waypoint`）与 `missed_waypoints` 是否正确；`stop_on_failure` 与 `waypoint_task_executor_plugin=WaitAtWaypoint` 是否正常。

### 4.3 tf_filter.py + task2_filtered_tf.launch.py + save_robot_description.py（任务二）
- 思路：不修改上游 launch。任务一运行后保存原 RSP 的 URDF；停掉原 RSP；用我们的 launch 启动 `robot_state_publisher_filtered`（输出 remap 到 `tf_raw` / `tf_static_raw`）和 `tf_filter`（白名单过滤后发布到 `tf` / `tf_static`）。small_gicp、sensor_scan_generation、fake_vel_transform 直接发布核心 TF，不经过过滤器。
- 白名单默认：`base_footprint, chassis, gimbal_yaw, front_mid360`（`config/tf_filter.yaml`）。**必须先用 `view_frames` 看实际 link 名**，若名字不同（例如 lidar link 名、base 链不同）改白名单再跑。
- 已知风险/需核对：
  1. `pkill -f "robot_state_publisher --ros-args.*__ns:=/red_standard_robot1"` 可能匹配不到实际进程名/参数，建议先 `ps aux | grep robot_state_publisher` 手动 kill 正确的 PID；原 launch 的 `spawn_robots.launch.py` 里 RSP 是 `respawn` 默认 false，不会自动重启（但请确认）。
  2. remap 方向：RSP 发布绝对 `/tf`，launch 中映射 `("/tf","tf_raw")`，node namespace 下应为 `/red_standard_robot1/tf_raw`；`tf_filter` 用相对 `tf_raw` 订阅、`tf` 发布，需用 `ros2 topic list | grep tf` 验证实际话题名。
  3. `view_frames` 命令带 namespace/remap（README 已有）可能版本差异，若生成的 PDF 不完整，直接 `ros2 topic echo /red_standard_robot1/tf_static` 和 `/tf` 核对。
  4. 过滤后必须确认 `map→odom→base_footprint→...→gimbal_yaw_fake` 链仍完整，再重跑任务一。
  5. 任务二的停发清单需要按实际修改前后 TF 树逐条写依据（判断标准：定位/代价地图/规划/控制器用到哪些 frame），不要只写“其他全删”。

## 5. Ubuntu 端执行步骤（按顺序）

1. **准备环境**（Ubuntu 22.04 + ROS 2 Humble + Ignition Fortress）。如已有上游环境可直接用。
2. 建工作空间并克隆上游（版本可参考 README；如需可 pin 到上面提到的 commit）：
   ```bash
   mkdir -p ~/ros_ws/src && cd ~/ros_ws
   git clone --recursive https://github.com/SMBU-PolarBear-Robotics-Team/pb2025_sentry_nav.git src/pb2025_sentry_nav
   git clone https://github.com/SMBU-PolarBear-Robotics-Team/rmu_gazebo_simulator.git src/rmu_gazebo_simulator
   git clone https://github.com/SMBU-PolarBear-Robotics-Team/pb2025_robot_description.git src/pb2025_robot_description
   vcs import src < src/rmu_gazebo_simulator/dependencies.repos
   cp -r /path/to/navigation_task/nav_mission src/nav_mission
   source /opt/ros/humble/setup.bash
   rosdep install -r --from-paths src --ignore-src --rosdistro humble -y
   colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
   source install/setup.bash
   ```
   > 注意上游 `pb2025_sentry_nav` 需要 small_gicp 等外部依赖，README 里有 `git clone https://github.com/koide3/small_gicp.git` 和 `sudo make install`；missing 依赖请补齐或优先使用上游 Docker 镜像。
3. **启动仿真**（终端 A）：`ros2 launch rmu_gazebo_simulator bringup_sim.launch.py`，Gazebo 左下角点“启动”。
4. **启动导航**（终端 B）：`ros2 launch pb2025_nav_bringup rm_navigation_simulation_launch.py world:=rmuc_2025 slam:=False`。
5. **先诊断再跑任务**：
   ```bash
   ros2 node list | grep red_standard_robot1
   ros2 topic list | grep -E "tf|navigate|follow_waypoints|cmd_vel"
   ros2 run tf2_tools view_frames --ros-args -r /tf:=tf -r /tf_static:=tf_static -r __ns:=/red_standard_robot1
   ```
   在 RViz 确认地图、机器人初始位姿、TF 树和空闲区域；必要时调整 `config/task1_goal.yaml`、`config/waypoints.yaml` 与 README 中的坐标。
6. **任务一**（终端 C，命令见 README 第 4 节，含 `-p use_sim_time:=true`）：生成 `~/task1_result.json`。要求 success 且误差在容差内；若动作成功但误差超限，检查 TF/时钟/参数。
7. **任务二**：导出 `frames_before.pdf` → 保存 URDF → 停原 RSP → `ros2 launch nav_mission task2_filtered_tf.launch.py robot_description_file:=$HOME/robot_description.urdf` → 导出 `frames_after.pdf` → 核对白名单/链完整 → 用同一个目标点重跑任务一（`task1_result_after_tf.json`）。把两份 PDF 保存在仓库（如 `docs/`）并补 README 停发清单。
8. **任务三**：运行 `waypoint_mission`（命令见 README，含 `-p use_sim_time:=true`），得到 `task3_result.json`；若失败先看 `failure_reason`、`missed_waypoints`、RViz 轨迹和 `ros2 topic echo`。路点失败时不要伪造成功记录。
9. **收尾**：
   - 把 `task1_result.json`、`task1_result_after_tf.json`、`task3_result.json`、`frames_before.pdf`、`frames_after.pdf` 放进仓库；
   - 用真实值替换 README 中“待填”内容，并更新“预期输出”；
   - 录屏（单点、停 TF 后重跑、路点）；
   - `git init` / `git add` / `git commit` / 推送到自己的仓库提交；答辩说明改动范围仅 `nav_mission`，定位/规划/控制用上游。

## 6. 给 Ubuntu AI 的工作边界与提醒

- 不要虚构运行结果、TF 树或录屏；当前仓库只是代码骨架，README 中标记“待填”的内容必须由真实运行产生。
- 优先保证：能编译 → 能启动 → 任务一成功 → 任务二同一目标成功 → 任务三成功；遇到问题先贴完整命令和报错。
- 可以修改 `nav_mission`、`config`、`README`，尽量不修改上游算法和 launch；若必须改上游，在 README “相对上游的改动范围”里如实记录。
- 本文件由 Windows 端生成，上游仓库版本可能已更新；以 `git log -1` 的实际 commit 为准，并把版本号写进 README 第 1 节。
- Windows 端工作区里还有其它课程文件（`camera_calib/`、`ros2_ws/` 等），与 navigation 任务无关，不要一起打包进提交仓库。
