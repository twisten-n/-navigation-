# 任务转接说明（给 Windows 端 AI）

交接日期：2026-12-17
交接来源：Ubuntu 端 AI
项目：项目实践（一）`navigation` 任务（SMBU pb2025 仿真导航三项任务）

---

## 1. 当前总体状态

**代码开发、编译、仿真运行、结果记录、TF 树导出、文档、答辩 PPT、Git 推送均已完成。**

- 远程仓库：https://github.com/twisten-n/-navigation-
- 分支：`main`
- 最新提交：`6c3fba5 Add offline defense slides`（之前依次为 `cb7da01`、`8ee5498`、`906a4ee`、`7645b3d`）
- 工作目录（Ubuntu）：`/home/aoe/文档/默认项目/navigation_task/`
- 最新压缩包：`/home/aoe/下载/贲梁泽_navigation任务_已完成.zip`
- Ubuntu 端 ROS 工作空间（仅本机使用，不在交付仓库里）：`/home/aoe/nav_ws`

**重要：三项任务的真实运行均已成功完成，不要修改或伪造 `docs/` 中的结果 JSON、TF 树和 README 中的实测数字。**

---

## 2. 三项任务完成情况与核心数据

### 任务一：单点导航

- 程序：`nav_mission/nav_mission/single_goal.py`
- 目标点：`map` 坐标系 `(2.0, 0.0, yaw 0.0)`
- 结果文件：`docs/task1_result.json`
- 结果：
  - `action_result: success`
  - 起点：`(-0.0043, -0.0114, yaw 0.0010)`
  - 终点：`(1.8695, 0.0567, yaw 0.0022)`
  - 位置误差：`0.1422 m`（容差 0.15 m，通过）
  - 朝向误差：`0.0022 rad`（容差 6.28 rad，通过）
  - 耗时：`19.458 s`
  - `accepted: true`

### 任务二：停发非核心 TF

- 程序/工具：
  - `nav_mission/nav_mission/tf_filter.py`
  - `nav_mission/launch/task2_filtered_tf.launch.py`
  - `nav_mission/config/tf_filter.yaml`
  - `tools/save_robot_description.py`
- 结果文件：
  - `docs/frames_before.pdf` / `docs/frames_before.gv`
  - `docs/frames_after.pdf` / `docs/frames_after.gv`
  - `docs/robot_description.urdf`
  - `docs/task1_result_after_tf.json`
- 结果：
  - 修改前 TF 树：27 个 frame
  - 修改后 TF 树：9 个 frame（`map` 根 + 8 个子 frame）
  - 停发 RSP frame：18 个（4 组）
  - 保留白名单 6 个 RSP frame：
    - `base_footprint`
    - `chassis`
    - `front_mid360`
    - `gimbal_yaw_odom`
    - `gimbal_pitch_odom`
    - `gimbal_yaw`
  - 停发 18 个：
    - 轮子：`front_left_wheel`、`front_right_wheel`、`rear_left_wheel`、`rear_right_wheel`
    - 装甲/支架：`armor_support_frame_0..3`、`armor_0..3`
    - 可视化/机构：`light_indicator`、`speed_monitor`、`gimbal_pitch`、`front_rplidar_a2`
    - 相机：`front_industrial_camera`、`front_industrial_camera_optical_frame`
  - 过滤统计：`kept=587 dropped=1473`（累计值）
  - 同一目标点重跑任务一：`success`，位置误差 `0.0362 m`，朝向误差 `0.0002 rad`，耗时 `17.75 s`

### 任务三：路点导航

- 程序：`nav_mission/nav_mission/waypoint_mission.py`
- 配置：`nav_mission/config/waypoints.yaml`
- 结果文件：`docs/task3_result.json`
- 调用方式：直接调用上游 `nav2_waypoint_follower` 的 `FollowWaypoints` 动作（`/red_standard_robot1/follow_waypoints`），启动前通过参数服务将 `stop_on_failure` 设为 `true`（实测返回 `True`）。
- 路点与结果：

| 序号 | 目标 (x, y, yaw) | 结果 | 位置误差/m | 朝向误差/rad | 耗时/s |
| --- | --- | --- | --- | --- | --- |
| 0 | (0.8, 0.0, 0.0) | success | 0.0526 | 0.0001 | 8.773 |
| 1 | (1.6, 0.0, 0.3) | success | 0.0817 | 0.2999 | 1.651 |
| 2 | (1.6, 0.9, 1.2) | success | 0.1212 | 1.2054 | 4.107 |
| 3 | (0.8, 0.9, 2.0) | success | 0.1607 | 2.0024 | 5.142 |

- `route_completed: true`
- `action_result: success`
- `missed_waypoints: []`
- `total_elapsed_sec: 19.679`
- 说明：
  - 4 个路点均按顺序到达；
  - 上游 `yaw_goal_tolerance=6.28`，约等于不限制朝向，所以 yaw_error 较大但 `within_yaw_tolerance` 均为 true；
  - 第 4 点位置误差 `0.1607 m` 略大于 0.15 m 约 1.1 cm（停车/测量波动），已如实记录为 `within_xy_tolerance: false`，不要改成 true 或篡改数字。

---

## 3. 交付仓库文件清单

```text
navigation_task/
├── README.md                              # 环境、配置原文、运行命令、真实记录、停发清单
├── HANDOFF.md                             # 原始交接说明（顶部已补完成说明）
├── HANDOFF_TO_WINDOWS_AI.md               # 本文件
├── PROGRESS.md                            # 工作进度
├── .gitignore
├── nav_mission/
│   ├── package.xml / setup.py / setup.cfg
│   ├── resource/nav_mission
│   ├── config/
│   │   ├── task1_goal.yaml
│   │   ├── waypoints.yaml
│   │   └── tf_filter.yaml
│   ├── launch/task2_filtered_tf.launch.py
│   └── nav_mission/
│       ├── single_goal.py
│       ├── waypoint_mission.py
│       └── tf_filter.py
├── tools/save_robot_description.py
└── docs/
    ├── task1_result.json
    ├── task1_result_after_tf.json
    ├── task3_result.json
    ├── frames_before.pdf
    ├── frames_before.gv
    ├── frames_after.pdf
    ├── frames_after.gv
    ├── robot_description.urdf
    ├── upstream_local_robot_description.patch
    ├── 线下答辩_导航项目实践.pptx
    └── 线下答辩_导航项目实践.pdf
```

Windows 端如需拉取最新代码：

```bash
git clone https://github.com/twisten-n/-navigation-.git
# 或已有本地目录先 git pull origin main
```

注意：GitHub 直连如有网络问题，可继续通过镜像/代理；仓库当前最新 commit 应为 `6c3fba5`。

---

## 4. 已做的关键修复与本地环境说明

这些内容已写入 `README.md` 和 `docs/upstream_local_robot_description.patch`：

1. **TF 命名空间修复**：`single_goal.py` / `waypoint_mission.py` 显式订阅 `/<ns>/tf`、`/<ns>/tf_static`，不再只监听根 `/tf`。
2. **仿真时钟超时**：任务一超时按 ROS 时钟计算；任务三已有按 ROS 时钟的单点/总超时；超时或失败发布零速度到 `cmd_vel` 与 `cmd_vel_nav2_result`。
3. **任务二 launch 修复**：ROS 2 Humble launch 不接受空的列表参数，`drop_child_frames` 为空时省略参数，使用默认值。
4. **无 GPU 虚拟机渲染**：Ubuntu 本机需要 `LIBGL_ALWAYS_SOFTWARE=1`、`GALLIUM_DRIVER=llvmpipe` 才能得到有效激光/相机渲染。
5. **传感器降频补丁**：仅在本地上游 `pb2025_robot_description` 降低了 `rplidar_a2`（10→2Hz）、`livox`（20→10Hz）、`industrial_camera`（30Hz/1920×1080→0.2Hz/64×48），不改 TF 名称/导航算法；补丁见 `docs/upstream_local_robot_description.patch`。
6. **哨兵自旋关闭**：运行任务前发布：
   ```bash
   ros2 topic pub --once /red_standard_robot1/cmd_spin \
     example_interfaces/msg/Float32 "{data: 0.0}"
   ```
   这是本机慢速环境下保证定位稳定的必要步骤，已在 README 写清。
7. **先验点云**：`rmuc_2025.pcd` 需要放在 `pb2025_nav_bringup/pcd/simulation/`（并确保 install 目录下可读）。

如果 Windows 端不需要重新跑仿真，以上只需了解，不要改动已保存的真实结果。

---

## 5. 答辩 PPT

- PPTX：`docs/线下答辩_导航项目实践.pptx`
- PDF 预览：`docs/线下答辩_导航项目实践.pdf`
- 共 12 页，已带**演讲者备注**（在 PowerPoint 切换到“备注”视图可见）。
- 内容：封面、任务总览、系统架构、启动与数据流、TF 依赖、nav_mission 与关键修复、任务一/二/三方案与结果、调试经验、总结交付物。
- 封面已包含仓库链接，数据均来自真实运行记录。

---

## 6. 剩余待办（交给 Windows 端 AI / 用户）

### 6.1 录屏（尚未完成）

当前**没有录屏视频文件**。如课程要求录屏，可按 README 在 Ubuntu 仿真环境中分别录制：

1. 单点导航：任务一 `single_goal`
2. 停发 TF 后重跑：任务二切换 `robot_state_publisher_filtered + tf_filter` 后 `single_goal`
3. 路点导航：任务三 `waypoint_mission`

录屏注意：
- 不要伪造运行结果；可在实际运行时录制终端/Gazebo/RViz，结果会与 `docs/` 记录有小幅波动；
- 如果使用本机 Ubuntu 环境，记得设置 `LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe` 并发布 `cmd_spin=0.0`；
- 录屏文件可放在本地或追加到仓库，但不要覆盖已有 JSON/PDF 结果。

### 6.2 答辩准备

- 使用 `docs/线下答辩_导航项目实践.pptx` 练习，备注栏有每页讲稿提示。
- 重点准备：
  - 为什么新增 `nav_mission` 而不用上游 launch 直接改？
  - 任务二哪些 TF 可以停、为什么这 6 个必须保留？
  - 任务三为什么用 `FollowWaypoints` 而不是循环 `NavigateToPose`？
  - 第 4 个路点位置误差 0.1607 m 略超容差的原因（如实解释停车波动）。
  - 无 GPU 环境下的软件渲染和 `cmd_spin=0` 只是本机运行措施，不是修改上游导航算法。

### 6.3 平台提交 / 最终检查

- 如课程平台要求提交压缩包，使用 `/home/aoe/下载/贲梁泽_navigation任务_已完成.zip` 或从仓库重新打包；
- 检查仓库最新提交是否为 `6c3fba5`（或 Windows 端后续新增 commit），并确认 `README.md`、`docs/` 可正常打开；
- Windows 端如需修改 PPT/README，修改后记得 `git add && git commit && git push origin main`。

---

## 7. 一句话交接

> 三项导航任务已在 Ubuntu 仿真环境中真实完成并记录，代码、README、结果 JSON、前后 TF 树、URDF、PPT 均已提交并推送到 https://github.com/twisten-n/-navigation-（main，最新 `6c3fba5`）；Windows 端 AI 继续负责录屏、答辩准备、必要的文档润色和课程平台提交，**不要伪造或篡改已有真实运行数据**。
