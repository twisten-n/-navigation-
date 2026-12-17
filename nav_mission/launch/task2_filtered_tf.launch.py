# -*- coding: utf-8 -*-
"""任务二：替换 robot_state_publisher 的 TF 输出，只保留导航需要的 link。

步骤见 README 的任务二部分：
  1. 保存原 robot_state_publisher 的 robot_description 到文件
  2. 停掉原 robot_state_publisher（原 launch 不会 respawn 它）
  3. 运行本 launch：原 URDF 的 robot_state_publisher 输出重映射到 tf_raw/tf_static_raw，
     tf_filter 过滤后发布到 tf/tf_static；其他节点发布的核心 TF 不受影响
"""

import os

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def launch_setup(context, *args, **kwargs):
    urdf_path = os.path.expanduser(LaunchConfiguration("robot_description_file").perform(context))
    cfg_path = os.path.expanduser(LaunchConfiguration("config_file").perform(context))
    with open(urdf_path, "r", encoding="utf-8") as f:
        robot_description = f.read()
    with open(cfg_path, "r", encoding="utf-8") as f:
        cfg = yaml.safe_load(f)
    keep = cfg.get("keep_child_frames", [])
    drop = cfg.get("drop_child_frames", [])

    rsp = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher_filtered",
        namespace=LaunchConfiguration("namespace"),
        parameters=[{
            "use_sim_time": LaunchConfiguration("use_sim_time"),
            "robot_description": robot_description,
        }],
        remappings=[("/tf", "tf_raw"), ("/tf_static", "tf_static_raw")],
        output="screen",
    )
    filter_params = {"use_sim_time": LaunchConfiguration("use_sim_time")}
    # launch_ros (Humble) 不接受空的列表参数值，空列表时省略，使用节点默认值 []
    if keep:
        filter_params["keep_child_frames"] = keep
    if drop:
        filter_params["drop_child_frames"] = drop
    tf_filter = Node(
        package="nav_mission",
        executable="tf_filter",
        name="tf_filter",
        namespace=LaunchConfiguration("namespace"),
        parameters=[filter_params],
        output="screen",
    )
    return [rsp, tf_filter]


def generate_launch_description():
    args = [
        DeclareLaunchArgument("namespace", default_value="red_standard_robot1"),
        DeclareLaunchArgument("robot_description_file", description="保存下来的 URDF 文件路径"),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("config_file", default_value=os.path.join(
            get_package_share_directory("nav_mission"), "config", "tf_filter.yaml")),
    ]
    return LaunchDescription(args + [OpaqueFunction(function=launch_setup)])
